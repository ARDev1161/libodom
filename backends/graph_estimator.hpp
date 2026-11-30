#pragma once
#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
namespace odom {
namespace graph_adapter {
inline bool positive(double v){return std::isfinite(v)&&v>0.;}
inline double seconds(Stamp hi,Stamp lo){return static_cast<double>((static_cast<long double>(hi)-lo)*1e-9L);}
inline PlanarCovariance initial_cov(const PlanarOptions& o){
    PlanarCovariance p=PlanarCovariance::Zero();
    p.template topLeftCorner<3,3>().diagonal().setConstant(o.initial_pose_variance);
    p.template bottomRightCorner<3,3>().diagonal().setConstant(o.initial_velocity_variance);return p;
}
inline PlanarModelRegistry graph_models(){
    auto all=default_planar_models();PlanarModelRegistry models;
    for(const auto* id:{"wheel_linear_speed","wheel_twist","wheel_planar_twist","gyro_z","gyro_xyz","flow_xy",
        "floor_flow_xy","metric_twist_se2","camera_twist_se2","vio_twist_se2","lidar_twist_se2","dynamic_twist_se2",
        "nonholonomic_lateral","ahrs_yaw","absolute_position_xy"})models.emplace(id,all.at(id));
    return models;
}
struct Information {
    std::uint64_t generation{};
    Stamp stamp{};
    PlanarCovariance info;
    bool pseudo{};
    double timeout{};
};
using Recent=std::map<SourceId,Information>;
template<class Window, class WindowOptions>
struct Data {
    Window window;
    PlanarState x{PlanarState::Zero()};
    PlanarCovariance p;
    std::optional<Stamp> stamp,last_update;
    Recent recent;
    bool held{},gap{};
    Data(WindowOptions w,const PlanarOptions& o):
        window(w,make_constant_body_velocity_model(o.linear_accel_noise,o.angular_accel_noise)),p(initial_cov(o)){}
};
inline unsigned rank_axes(const PlanarCovariance& a,double threshold,std::array<bool,6>& axes){
    Eigen::SelfAdjointEigenSolver<PlanarCovariance> eig(a);
    if(eig.info()!=Eigen::Success||!eig.eigenvalues().allFinite())return 0;
    const double cut=std::max(1e-12,eig.eigenvalues().maxCoeff()*threshold);
    PlanarCovariance projection=PlanarCovariance::Zero();unsigned rank=0;
    for(int i=0;i<6;++i)if(eig.eigenvalues()(i)>cut){projection.noalias()+=eig.eigenvectors().col(i)*eig.eigenvectors().col(i).transpose();++rank;}
    for(int i=0;i<6;++i)axes[i]=projection(i,i)>1.-1e-6;return rank;
}
template<class Window, class WindowOptions>
class Estimator final:public IEstimatorBackend {
    using Data = graph_adapter::Data<Window,WindowOptions>;
public:
    Estimator(WindowOptions w,PlanarOptions o):window_options_(w),options_(std::move(o)),data_(w,options_),models_(graph_models()){
        if(options_.reference_frame.empty()||!positive(options_.initial_velocity_variance)||!positive(options_.initial_pose_variance)||
           !positive(options_.validity_timeout)||!positive(options_.max_time_gap)||options_.max_time_gap>60.||
           !positive(options_.coast_timeout)||std::min(options_.coast_timeout,options_.max_time_gap)>double(w.max_advance_ns)*1e-9||
           !positive(options_.observability_relative_threshold)||options_.observability_relative_threshold>=1.||
           options_.initial_pose_variance>=1.6)throw std::invalid_argument("invalid graph options");
    }
    FrameId local_reference_frame()const override{return options_.reference_frame;}
    bool supports_adaptive_noise()const noexcept override{return true;}
    TemporalCapabilities temporal_capabilities()const noexcept override{return {false,true,true};}
    bool supports(const SourceConfig& c)const override{
        if(c.model==relative_pose_model)return c.target==Target::local&&c.reference_frame==options_.reference_frame&&
            !c.fixed_anchor&&!c.report_innovation&&!c.innovation_gate_nis&&valid_adaptive_noise(c)&&
            (!c.adaptive_noise||!c.adaptive_noise->baseline_nis);
        const auto it=models_.find(c.model);
        return c.target==Target::local&&c.reference_frame==options_.reference_frame&&it!=models_.end()&&
            valid_planar_model(it->second)&&c.rigid_mount!=it->second.descriptor.requires_mount_twist&&
            !c.fixed_anchor&&!c.report_innovation&&!c.innovation_gate_nis&&valid_adaptive_noise(c)&&
            (!c.adaptive_noise||!c.adaptive_noise->baseline_nis);
    }
    std::optional<MeasurementDescriptor> descriptor(const SourceConfig& c)const override{
        if(!supports(c))return {};if(c.model==relative_pose_model)return relative_pose_descriptor();return models_.at(c.model).descriptor;
    }
    std::optional<BackendCapabilities> capabilities()const override{
        BackendCapabilities c;c.state_layout=planar_state_layout;c.adaptive_noise=true;c.temporal=temporal_capabilities();
        c.outputs={BackendOutput::local_pose,BackendOutput::body_twist,BackendOutput::pose_covariance,
            BackendOutput::twist_covariance,BackendOutput::planar_observability};
        for(const auto& item:models_)c.measurement_models.push_back(item.first);
        c.measurement_models.push_back(relative_pose_model);
        // Exact retained-key native historical and joint endpoint updates, no rewind.
        return c;
    }
    Status update(const ResolvedMeasurement& m)override{return update_report(m).status;}
    UpdateReport update_report(const ResolvedMeasurement& m)override{return apply(m,false);}
    UpdateReport update_late_report(const ResolvedMeasurement& m)override{return apply(m,true);}
    UpdateReport apply(const ResolvedMeasurement& m,bool late){
        if(!supports(m.config))return {Status::unsupported,{}};
        if(m.config.model==relative_pose_model)return relative(m,late);
        if(m.measurement.start_stamp)return {Status::unsupported,{}};
        if(late&&(!data_.stamp||m.measurement.stamp>=*data_.stamp||data_.held||
                  !data_.window.node_count()))return {Status::history_unavailable,{}};
        const auto& model=models_.at(m.config.model);
        const auto n=model.descriptor.residual_dimension;
        const double max_scale=std::max(m.config.adaptive_noise?m.config.adaptive_noise->max_scale:1.,
            m.config.cross_validation?1./m.config.cross_validation->minimum_trust:1.);
        if(!matches_descriptor(m.measurement,model.descriptor)||!positive(m.config.noise_scale)||
           !std::isfinite(m.adaptive_noise_scale)||m.adaptive_noise_scale<1.||!std::isfinite(max_scale)||
           m.adaptive_noise_scale>max_scale)return {Status::invalid_measurement,{}};
        using Row=Eigen::Matrix<double,Eigen::Dynamic,Eigen::Dynamic,Eigen::RowMajor>;
        Eigen::MatrixXd native=Eigen::Map<const Row>(m.measurement.covariance.data(),n,n);
        if(!native.allFinite()||!native.isApprox(native.transpose(),1e-10)||
           Eigen::LLT<Eigen::MatrixXd>(native).info()!=Eigen::Success)return {Status::invalid_measurement,{}};
        std::optional<std::vector<double>> context;
        if(m.config.uncertainty){
            context=m.config.uncertainty->observation_covariance(m);
            if(!context||context->size()!=n*n)return {Status::invalid_measurement,{}};
        }
        Eigen::MatrixXd r=context?Eigen::MatrixXd(Eigen::Map<const Row>(context->data(),n,n)):native;
        r*=m.config.noise_scale*m.adaptive_noise_scale;
        if(!r.allFinite()||!r.isApprox(r.transpose(),1e-10))return {Status::invalid_measurement,{}};
        Eigen::LLT<Eigen::MatrixXd> root(r);
        if(root.info()!=Eigen::Success)return {Status::invalid_measurement,{}};
        std::optional<ObservationNoise> report;
        if(m.config.report_uncertainty){
            report=ObservationNoise{n,m.measurement.covariance,context?*context:m.measurement.covariance,{}};
            for(std::size_t i=0;i<n;++i)for(std::size_t j=0;j<n;++j)report->effective_covariance.push_back(r(i,j));
        }
        auto reject=[&](Status s){return UpdateReport{s,{},{},report};};
        auto next=data_;const auto t=m.measurement.stamp;
        Status status=Status::ok;
        PlanarState linearization=next.x;
        if(late){
            auto q=next.window.at(t);if(q.status!=Status::ok||!q.state)return reject(q.status);
            linearization=q.state->x;
        }else{
            status=propagate(next,t);if(status!=Status::ok)return reject(status);
            if(next.window.node_count()==0){
                status=next.window.initialize(t,next.x,next.p);if(status!=Status::ok)return reject(status);
            }
            linearization=next.x;
        }
        const Stamp live=late?*next.stamp:t;
        // Freeze normalized observation and exact acquisition-time transform.
        // The retained callback is independent of this estimator lifetime.
        ObservationFunction fn=[model,m](const PlanarState& x){return linearize_observation(model,m,x);};
        auto prior=fn(linearization);
        if(!prior)return reject(Status::unsupported);
        const Eigen::MatrixXd white=root.matrixL().solve(prior->jacobian);
        const PlanarCovariance info=white.transpose()*white;
        if(!info.allFinite())return reject(Status::numerical_failure);
        if(next.gap&&prior->jacobian.leftCols(3).norm()>1e-12)return reject(Status::history_unavailable);
        for(auto it=next.recent.begin();it!=next.recent.end();)
            if(seconds(live,it->second.stamp)>it->second.timeout)it=next.recent.erase(it);else ++it;
        if(!next.recent.count(m.config.id)&&next.recent.size()>=256)return reject(Status::queue_overflow);
        status=next.window.observe(t,std::move(fn),r);if(status!=Status::ok)return reject(status);
        auto q=next.window.latest();if(q.status!=Status::ok||!q.state)return reject(Status::numerical_failure);
        next.x=q.state->x;next.p=q.state->p;next.stamp=live;
        const double timeout=m.config.freshness_timeout_ns?std::min(options_.validity_timeout,double(*m.config.freshness_timeout_ns)*1e-9):options_.validity_timeout;
        const auto old=next.recent.find(m.config.id);
        if(seconds(live,t)<=timeout&&(old==next.recent.end()||old->second.stamp<=t))
            next.recent[m.config.id]={m.measurement.source.generation,t,info,model.descriptor.pseudo_observation,timeout};
        if(!model.descriptor.pseudo_observation&&info.norm()>1e-12){
            if(!next.last_update||t>*next.last_update)next.last_update=t;
            if(!late)next.held=false;
        }
        data_=std::move(next);return reject(Status::ok);
    }
    Status advance(Stamp t)override{
        auto next=data_;auto s=propagate(next,t);if(s==Status::ok){next.stamp=t;data_=std::move(next);}return s;
    }
    Estimate snapshot()const override{
        const auto& d=data_;const auto& x=d.x;const auto& p=d.p;
        Estimate e;e.stamp=d.stamp.value_or(0);e.timeline_epoch=epoch_;
        e.odom_from_base.translation={x(0),x(1),0.};
        e.odom_from_base.rotation_xyzw={0.,0.,std::sin(x(2)/2.),std::cos(x(2)/2.)};
        e.body_twist={x(3),x(4),0.,0.,0.,x(5)};
        std::array<double,36> pose{},twist{};
        for(int i:{2,3,4}){pose[i*6+i]=1e6;twist[i*6+i]=1e6;}
        const int axes[]={0,1,5};
        for(int i=0;i<3;++i)for(int j=0;j<3;++j){
            pose[axes[i]*6+axes[j]]=p(i,j);twist[axes[i]*6+axes[j]]=p(i+3,j+3);
        }
        if(!d.gap)e.pose_covariance=pose;e.twist_covariance=twist;
        e.prediction_held=d.held;e.trajectory_gap=d.gap;
        PlanarObservability obs;
        for(int i=0;i<6;++i)obs.standard_deviation[i]=std::sqrt(std::max(0.,p(i,i)));
        if(d.gap)for(int i=0;i<3;++i)obs.standard_deviation[i]=std::numeric_limits<double>::infinity();
        PlanarCovariance physical=PlanarCovariance::Zero(),combined=PlanarCovariance::Zero();
        if(d.stamp&&!d.held)for(const auto& item:d.recent){
            const auto& v=item.second;
            if(v.stamp>*d.stamp||seconds(*d.stamp,v.stamp)>v.timeout)continue;
            combined+=v.info;if(!v.pseudo)physical+=v.info;
        }
        obs.physical_rank=rank_axes(physical,options_.observability_relative_threshold,obs.physical_axes);
        obs.supported_rank=rank_axes(combined,options_.observability_relative_threshold,obs.supported_axes);
        obs.motion_valid=obs.physical_rank>0&&obs.supported_axes[3]&&obs.supported_axes[4]&&obs.supported_axes[5];
        e.planar_observability=obs;e.local_valid=!d.gap&&obs.motion_valid&&d.stamp&&d.last_update&&seconds(*d.stamp,*d.last_update)<=options_.validity_timeout;
        return e;
    }
    Status reset(ResetMode mode)override{
        if((mode!=ResetMode::preserve_local_pose&&mode!=ResetMode::reset_local_origin)||epoch_==std::numeric_limits<std::uint64_t>::max())
            return Status::invalid_configuration;
        Data next(window_options_,options_);
        if(mode==ResetMode::preserve_local_pose){
            next.x.template head<3>()=data_.x.template head<3>();next.p.template topLeftCorner<3,3>()=data_.p.template topLeftCorner<3,3>();next.gap=data_.gap;
        }
        data_=std::move(next);++epoch_;return Status::ok;
    }
    void forget_source(const SourceHandle& h)noexcept override{
        auto i=data_.recent.find(h.id);if(i!=data_.recent.end()&&i->second.generation==h.generation)data_.recent.erase(i);
    }
private:
    UpdateReport relative(const ResolvedMeasurement& m,bool late){
        const auto& z=m.measurement;
        if(!matches_descriptor(z,relative_pose_descriptor()))return {Status::invalid_measurement,{}};
        // Both native and context covariance are in producer start-sensor
        // additive coordinates. Scale there, then transform exactly once.
        const auto native=normalize_relative_pose(m);
        if(native.status!=Status::ok)return {native.status,{}};
        const double scale=std::max(m.config.adaptive_noise?m.config.adaptive_noise->max_scale:1.,
            m.config.cross_validation?1./m.config.cross_validation->minimum_trust:1.);
        if(!positive(m.config.noise_scale)||!std::isfinite(m.adaptive_noise_scale)||
           m.adaptive_noise_scale<1.||!std::isfinite(scale)||m.adaptive_noise_scale>scale)return {Status::invalid_measurement,{}};
        auto effective=m;
        std::optional<std::vector<double>> context;
        if(m.config.uncertainty){
            context=m.config.uncertainty->observation_covariance(m);
            if(!context||context->size()!=9)return {Status::invalid_measurement,{}};
            effective.measurement.covariance=*context;
        }
        for(auto& v:effective.measurement.covariance)v*=m.config.noise_scale*m.adaptive_noise_scale;
        auto normalized=normalize_relative_pose(effective);
        if(normalized.status!=Status::ok||!normalized.pose)return {normalized.status,{}};
        std::optional<ObservationNoise> report;
        if(m.config.report_uncertainty)report=ObservationNoise{3,z.covariance,context?*context:z.covariance,effective.measurement.covariance};
        auto result=[&](Status s){return UpdateReport{s,{},{},report};};
        const Stamp start=*z.start_stamp,end=z.stamp;
        const double interval=seconds(end,start);
        if(interval>double(window_options_.lag_ns)*1e-9||
           interval>std::min(options_.max_time_gap,options_.coast_timeout)||
           (m.config.max_interval_ns&&static_cast<long double>(end)-start>*m.config.max_interval_ns))
            return result(Status::time_gap);
        auto next=data_;
        if(next.gap)return result(Status::history_unavailable);
        if(late&&(!next.stamp||end>=*next.stamp||next.held))return result(Status::history_unavailable);
        if(!late&&next.stamp&&end<*next.stamp)return result(Status::out_of_order);
        if(!next.window.node_count()){
            // First relative observation may establish a start key, never an
            // arbitrary historical key after the timeline has advanced.
            if(late||(next.stamp&&*next.stamp!=start))return result(Status::history_unavailable);
            auto s=next.window.initialize(start,next.x,next.p);if(s!=Status::ok)return result(s);
            next.stamp=start;next.held=false;
        }
        const Stamp live=late?*next.stamp:end;
        if(!late&&end>*next.stamp){
            if(seconds(end,*next.stamp)>std::min(options_.max_time_gap,options_.coast_timeout)||
               (next.last_update&&seconds(end,*next.last_update)>std::min(options_.max_time_gap,options_.coast_timeout)))
                return result(Status::time_gap);
            // A disjoint live interval can start AFTER the last graph key.
            // Extend the same trajectory using motion factors to its exact
            // start, then its exact end. No new independent prior or fake
            // measurement in the gap. The candidate is transactional.
            if(start>*next.stamp){
                auto s=next.window.append(start);if(s!=Status::ok)return result(s);
            }
            // Past missing keys still reject: never interpolate a posterior
            // or insert an unsupported historical state.
            if(next.window.at(start).status!=Status::ok)return result(Status::history_unavailable);
            auto s=next.window.append(end);if(s!=Status::ok)return result(s);
        }else if(next.window.at(start).status!=Status::ok)return result(Status::history_unavailable);
        auto s=next.window.observe_relative(*normalized.pose);if(s!=Status::ok)return result(s);
        auto q=next.window.latest();if(q.status!=Status::ok||!q.state)return result(Status::numerical_failure);
        next.x=q.state->x;next.p=q.state->p;next.stamp=live;
        // An interval displacement constrains a joint trajectory; it is not an
        // independent instantaneous velocity sample. No rank contribution.
        if(!next.last_update||end>*next.last_update)next.last_update=end;
        if(!late)next.held=false;
        for(auto it=next.recent.begin();it!=next.recent.end();)
            if(seconds(live,it->second.stamp)>it->second.timeout)it=next.recent.erase(it);else ++it;
        data_=std::move(next);return result(Status::ok);
    }
    Status propagate(Data& d,Stamp t)const{
        if(!d.stamp)return Status::ok;
        if(t<*d.stamp)return Status::out_of_order;
        if(t==*d.stamp)return Status::ok;
        if(d.held||!d.last_update||seconds(t,*d.last_update)>std::min(options_.coast_timeout,options_.max_time_gap)||
           seconds(t,*d.stamp)>options_.max_time_gap){
            if(!d.held&&d.last_update)d.gap=true;
            d.window.clear();d.held=true;d.recent.clear();d.x.template tail<3>().setZero();d.p=initial_cov(options_);
            return Status::ok;
        }
        auto s=d.window.append(t);if(s!=Status::ok)return s;
        auto q=d.window.latest();if(q.status!=Status::ok||!q.state)return Status::numerical_failure;
        d.x=q.state->x;d.p=q.state->p;return Status::ok;
    }
    WindowOptions window_options_;
    PlanarOptions options_;
    Data data_;
    PlanarModelRegistry models_;
    std::uint64_t epoch_{};
};
}
}
