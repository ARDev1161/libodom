#include "odom/planar_estimator.hpp"
#include <Eigen/Cholesky>
#include <Eigen/Geometry>
#include <Eigen/Eigenvalues>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>
#include <limits>
namespace odom {
namespace {
double seconds(Stamp a,Stamp b){return static_cast<double>((static_cast<long double>(a)-b)*1e-9L);}
bool positive(double x){return std::isfinite(x)&&x>0.;}
bool finite(const PlanarState& x,const PlanarCovariance& p){return x.allFinite()&&p.allFinite()&&p.diagonal().minCoeff()>=-1e-10;}
class ReferenceMotion final:public IMotionModel{
public:
    ReferenceMotion(double linear,double angular):linear_(linear),angular_(angular){
        if(!positive(linear)||!positive(angular))throw std::invalid_argument("invalid reference motion noise");
    }
    const char* state_layout()const noexcept override{return reference_linear_state_layout;}
    MotionPrediction transition(const PlanarState& x,double dt)const override{
        PlanarCovariance F=PlanarCovariance::Identity();F.topRightCorner<3,3>()=Eigen::Matrix3d::Identity()*dt;
        return {F*x,F};
    }
    PlanarCovariance process_noise(const PlanarState&,double dt)const override{
        PlanarCovariance Q=PlanarCovariance::Zero();
        for(int i=0;i<3;++i){const double q=i==2?angular_:linear_;
            Q(i,i)=q*dt*dt*dt/3.;Q(i,i+3)=Q(i+3,i)=q*dt*dt/2.;Q(i+3,i+3)=q*dt;}
        return Q;
    }
private:double linear_,angular_;
};
PlanarModelRegistry reference_models(){
    PlanarModelRegistry r;using C=ObservationComponent;
    auto add=[&](const char* id,std::vector<C> components,std::vector<int> indices,std::vector<std::size_t> periodic={}){
        const auto n=indices.size();
        MeasurementDescriptor d{n,n,std::move(periodic),ObservationFrame::aligned_reference,ObservationTime::instantaneous,
            std::move(components),reference_linear_state_layout};
        // Producer already expresses measurement at base origin in reference axes.
        // Do not cross-compare these with sensor-coordinate payloads.
        r.emplace(id,PlanarModel{d,[indices](const ResolvedMeasurement& m,const PlanarState& x)->std::optional<ObservationPrediction>{
            const auto& t=m.base_from_sensor;
            Eigen::Vector3d offset(t.translation.data());
            Eigen::Quaterniond q(t.rotation_xyzw[3],t.rotation_xyzw[0],t.rotation_xyzw[1],t.rotation_xyzw[2]);
            if(!offset.allFinite()||offset.norm()>1e-9||!q.coeffs().allFinite()||std::abs(q.norm()-1.)>1e-9||q.vec().norm()>1e-9)return {};
            Eigen::MatrixXd H=Eigen::MatrixXd::Zero(indices.size(),6);
            for(std::size_t i=0;i<indices.size();++i)H(i,indices[i])=1.;
            return ObservationPrediction{H*x,H};
        },{}});
    };
    add("reference_position_xy",{C::position_x,C::position_y},{0,1});
    add("reference_velocity_xy",{C::velocity_x,C::velocity_y},{3,4});
    add("reference_heading",{C::heading},{2},{0});
    add("reference_yaw_rate",{C::angular_z},{5});
    return r;
}
// Jacobian from reference-velocity state to public body-velocity chart.
PlanarCovariance body_jacobian(const PlanarState& x){
    PlanarCovariance J=PlanarCovariance::Identity();
    const Eigen::Matrix2d R=Eigen::Rotation2Dd(-x(2)).toRotationMatrix();
    const Eigen::Vector2d v=R*x.segment<2>(3);
    J.block<2,2>(3,3)=R;J(3,2)=v.y();J(4,2)=-v.x();return J;
}
}
PlanarEstimator::PlanarEstimator(std::unique_ptr<const IPlanarFilter> filter,PlanarOptions o,PlanarModelRegistry m,std::unique_ptr<const IMotionModel> motion,std::optional<FrameId> reference_linear_base):filter_(std::move(filter)),options_(std::move(o)),motion_(std::move(motion)),models_(std::move(m)),reference_linear_base_(std::move(reference_linear_base)){
    if(!filter_ || options_.reference_frame.empty() || !positive(options_.initial_velocity_variance)||
       !positive(options_.initial_pose_variance)||!positive(options_.validity_timeout)||!positive(options_.max_time_gap)||options_.max_time_gap>60.||options_.forecast_horizon_ns<=0||options_.forecast_horizon_ns>5000000000LL||!positive(options_.coast_timeout)||!positive(options_.observability_relative_threshold)||options_.observability_relative_threshold>=1.)
        throw std::invalid_argument("invalid planar options");
    if(!filter_->state_layout())throw std::invalid_argument("missing filter layout");
    layout_=filter_->state_layout();
    if(filter_->supports_mode_bank()&&(motion_||reference_linear_base_||layout_!=planar_state_layout))
        throw std::invalid_argument("mode bank requires body layout and owns motion models");
    if(reference_linear_base_){
        if(reference_linear_base_->empty()||layout_!=reference_linear_state_layout||motion_||!models_.empty())
            throw std::invalid_argument("reference linear profile requires fixed stock motion and observations");
        motion_=std::make_unique<ReferenceMotion>(options_.linear_accel_noise,options_.angular_accel_noise);
        models_=reference_models();
    }else{
        if(layout_!=planar_state_layout)throw std::invalid_argument("incompatible filter layout");
        if(!motion_)motion_=make_constant_body_velocity_model(options_.linear_accel_noise,options_.angular_accel_noise);
    }
    if(!motion_->state_layout()||std::string(motion_->state_layout())!=layout_)
        throw std::invalid_argument("incompatible motion state layout");
    p_.topLeftCorner<3,3>().diagonal().setConstant(options_.initial_pose_variance);
    p_.bottomRightCorner<3,3>().diagonal().setConstant(options_.initial_velocity_variance);
}
std::optional<BackendCapabilities> PlanarEstimator::capabilities()const{
    BackendCapabilities c;c.state_layout=layout_;c.temporal=temporal_capabilities();
    c.adaptive_noise=supports_adaptive_noise();c.innovation_statistics=filter_->supports_innovation();
    c.outputs={BackendOutput::local_pose,BackendOutput::body_twist,BackendOutput::pose_covariance,
        BackendOutput::twist_covariance,BackendOutput::planar_observability,BackendOutput::forecast};
    if(filter_->supports_mode_bank())c.outputs.push_back(BackendOutput::motion_modes);
    for(const auto& item:models_)if(valid_planar_model(item.second,layout_)&&item.second.descriptor.time==ObservationTime::instantaneous&&
        filter_->supports_dimension(item.second.descriptor.residual_dimension))c.measurement_models.push_back(item.first);
    return c;
}
bool PlanarEstimator::supports(const SourceConfig& c)const{
    if(reference_linear_base_&&(c.sensor_frame!=*reference_linear_base_||c.fixed_anchor||c.cross_validation))return false;
    auto i=models_.find(c.model);
    const bool anchored=c.model=="landmark_pose_se2"||c.model=="anchor_range"||c.model=="anchor_bearing";
    if(anchored&&(!c.fixed_anchor||c.fixed_anchor->id.empty()||c.fixed_anchor->id.size()>128||
        !std::isfinite(c.fixed_anchor->yaw)||!std::all_of(c.fixed_anchor->position.begin(),c.fixed_anchor->position.end(),[](double v){return std::isfinite(v);})))return false;
    return c.target==Target::local&&c.reference_frame==options_.reference_frame&&i!=models_.end()&&valid_planar_model(i->second,layout_)&&
        c.rigid_mount!=i->second.descriptor.requires_mount_twist&&
        i->second.descriptor.time==ObservationTime::instantaneous&&filter_->supports_dimension(i->second.descriptor.residual_dimension)&&
        (!c.innovation_gate_nis||(positive(*c.innovation_gate_nis)&&filter_->supports_innovation()))&&
        valid_adaptive_noise(c)&&(!c.adaptive_noise||!c.adaptive_noise->baseline_nis||filter_->supports_innovation());
}
std::optional<MeasurementDescriptor> PlanarEstimator::descriptor(const SourceConfig& c)const{
    if(!supports(c))return std::nullopt;
    return models_.at(c.model).descriptor;
}
bool PlanarEstimator::valid_bank(const PlanarFilterState& previous,const PlanarFilterState& next,bool measurement_updated)const{
    if(!filter_->supports_mode_bank())return !next;
    if(!next)return false;
    auto distribution=filter_->motion_modes(next);
    if(!distribution||distribution->measurement_updated!=measurement_updated||distribution->modes.size()<2||distribution->modes.size()>8)return false;
    double sum=0.;
    for(std::size_t i=0;i<distribution->modes.size();++i){
        const auto& m=distribution->modes[i];
        if(m.id.empty()||m.id.size()>128||!std::isfinite(m.probability)||m.probability<0.||m.probability>1.)return false;
        for(std::size_t j=0;j<i;++j)if(distribution->modes[j].id==m.id)return false;
        sum+=m.probability;
    }
    if(std::abs(sum-1.)>1e-9)return false;
    if(previous){
        auto old=filter_->motion_modes(previous);
        if(!old||old->modes.size()!=distribution->modes.size())return false;
        for(std::size_t i=0;i<old->modes.size();++i)if(old->modes[i].id!=distribution->modes[i].id)return false;
    }
    return true;
}
Status PlanarEstimator::propagate(std::optional<Stamp> from,Stamp target,PlanarState& x,PlanarCovariance& p,PlanarFilterState& bank,bool& held,bool& gap)const{
    if(!from)return Status::ok;
    if(target<*from)return Status::out_of_order;
    if(target==*from)return Status::ok;
    const double limit=std::min(options_.max_time_gap,options_.coast_timeout);
    // Never integrate an unbounded unknown interval. At the first step beyond
    // the coast budget retain the last committed pose and restart a conditional
    // local chart. The accumulated pose uncertainty becomes explicitly unknown,
    // not a deceptively small covariance or a zero-motion observation.
    if(held||!last_update_||seconds(target,*last_update_)>limit||seconds(target,*from)>options_.max_time_gap){
        if(!held&&last_update_){
            gap=true;
            p.setZero();p.topLeftCorner<3,3>().diagonal().setConstant(options_.initial_pose_variance);
            p.bottomRightCorner<3,3>().diagonal().setConstant(options_.initial_velocity_variance);
            x.tail<3>().setZero();
        }
        bank.reset();held=true;return Status::ok;
    }
    return predict_between(from,target,x,p,bank);
}
Status PlanarEstimator::predict_between(std::optional<Stamp> from,Stamp target,PlanarState& x,PlanarCovariance& p,PlanarFilterState& bank)const{
    if(!from)return Status::ok;
    if(target<*from)return Status::out_of_order;
    double elapsed=seconds(target,*from);
    if(elapsed==0.)return Status::ok;
    if(elapsed>options_.max_time_gap)return Status::time_gap;
    int n=std::max(1,int(std::ceil(elapsed/.05)));
    double dt=elapsed/n;
    for(int i=0;i<n;++i){
        MotionFunction motion=[this,dt](const PlanarState& state){
            return motion_->transition(state,dt);
        };
        const PlanarCovariance q=motion_->process_noise(x,dt);
        if(!q.allFinite()||!q.isApprox(q.transpose(),1e-10))return Status::numerical_failure;
        Eigen::LDLT<PlanarCovariance> decomposition(q);
        if(decomposition.info()!=Eigen::Success||!decomposition.isPositive())return Status::numerical_failure;
        auto previous=bank;
        auto result=filter_->predict_with_state(x,p,motion,q,dt,bank);
        if(result!=Status::ok)return result;
        if(!valid_bank(previous,bank,false))return Status::numerical_failure;
        if(!reference_linear_base_&&!filter_->supports_mode_bank())x(2)=std::remainder(x(2),2.*std::acos(-1.));
        if(!finite(x,p))return Status::numerical_failure;
    }
    return Status::ok;
}
InnovationQuery make_innovation_statistics(const Eigen::VectorXd& residual,const Eigen::MatrixXd& s,InnovationKind kind){
    if(!residual.size()||s.rows()!=residual.size()||s.cols()!=residual.size()||!residual.allFinite()||!s.allFinite()||!s.isApprox(s.transpose(),1e-10))return {Status::numerical_failure,{}};
    Eigen::LLT<Eigen::MatrixXd> llt(s);if(llt.info()!=Eigen::Success)return {Status::numerical_failure,{}};
    const double nis=residual.dot(llt.solve(residual));
    if(!std::isfinite(nis)||nis<0.)return {Status::numerical_failure,{}};
    InnovationStatistics out;out.kind=kind;out.dimension=static_cast<std::size_t>(residual.size());out.nis=nis;
    out.residual.assign(residual.data(),residual.data()+residual.size());
    out.covariance.reserve(out.dimension*out.dimension);
    for(Eigen::Index i=0;i<s.rows();++i)for(Eigen::Index j=0;j<s.cols();++j)out.covariance.push_back(s(i,j));
    return {Status::ok,std::move(out)};
}
Status PlanarEstimator::update(const ResolvedMeasurement& m){return update_report(m).status;}
UpdateReport PlanarEstimator::update_report(const ResolvedMeasurement& m){
    if(!supports(m.config)||m.measurement.start_stamp)return {Status::unsupported,{}};
    const auto& model=models_.at(m.config.model);
    const auto n=model.descriptor.residual_dimension;
    const double max_scale=std::max(m.config.adaptive_noise?m.config.adaptive_noise->max_scale:1.,m.config.cross_validation?1./m.config.cross_validation->minimum_trust:1.);
    if(!matches_descriptor(m.measurement,model.descriptor)||!positive(m.config.noise_scale)||!std::isfinite(m.adaptive_noise_scale)||m.adaptive_noise_scale<1.||!std::isfinite(max_scale)||m.adaptive_noise_scale>max_scale)return {Status::invalid_measurement,{}};
    if(!filter_->supports_dimension(n))return {Status::unsupported,{}};
    PlanarState x=x_;PlanarCovariance p=p_;auto bank=bank_;
    bool held=held_,gap=gap_;
    auto status=propagate(stamp_,m.measurement.stamp,x,p,bank,held,gap);if(status!=Status::ok)return {status,{}};
    auto o=linearize_observation(model,m,x,layout_);
    if(!o||o->residual.size()!=Eigen::Index(n)||o->jacobian.rows()!=Eigen::Index(n)||o->jacobian.cols()!=6)return {Status::unsupported,{}};
    // A local conditional chart after an unresolved gap cannot assimilate an
    // absolute pose/heading without a separate alignment/reanchor operation.
    if(gap&&o->jacobian.leftCols(3).norm()>1e-12)return {Status::history_unavailable,{}};
    using RowMatrix=Eigen::Matrix<double,Eigen::Dynamic,Eigen::Dynamic,Eigen::RowMajor>;
    Eigen::MatrixXd native=Eigen::Map<const RowMatrix>(m.measurement.covariance.data(),n,n);
    if(!native.allFinite()||!native.isApprox(native.transpose(),1e-10)||Eigen::LLT<Eigen::MatrixXd>(native).info()!=Eigen::Success)return {Status::invalid_measurement,{}};
    std::optional<std::vector<double>> effective;
    if(m.config.uncertainty){
        effective=m.config.uncertainty->observation_covariance(m);
        if(!effective||effective->size()!=n*n)return {Status::invalid_measurement,{}};
    }
    Eigen::MatrixXd r=effective?Eigen::MatrixXd(Eigen::Map<const RowMatrix>(effective->data(),n,n)):native;
    std::optional<ObservationNoise> observation_noise;
    if(m.config.report_uncertainty)observation_noise=ObservationNoise{n,m.measurement.covariance,effective?*effective:m.measurement.covariance,{}};
    r*=m.config.noise_scale;
    if(!r.allFinite()||!r.isApprox(r.transpose(),1e-10)||!o->residual.allFinite()||!o->jacobian.allFinite())return {Status::invalid_measurement,{}};
    Eigen::LLT<Eigen::MatrixXd> noise(r);if(noise.info()!=Eigen::Success)return {Status::invalid_measurement,{}};
    ObservationFunction observe=[&](const PlanarState& candidate){return linearize_observation(model,m,candidate,layout_);};
    InnovationQuery stats,baseline;
    // Admission must not be relaxed by a penalty derived from bad evidence.
    // Compute the gate against configured/context R, before either adaptive
    // noise or cross-validation trust inflation. Keep effective NIS separately
    // for diagnostics and use effective R only for the numerical correction.
    const bool needs_baseline=m.config.innovation_gate_nis.has_value()||
        (m.config.adaptive_noise&&m.config.adaptive_noise->baseline_nis);
    if(needs_baseline){
        baseline=filter_->innovation_with_state(x,p,observe,r,bank);
        if(baseline.status!=Status::ok)return {baseline.status,{},std::move(baseline)};
    }
    r*=m.adaptive_noise_scale;
    if(!r.allFinite())return {Status::invalid_measurement,{},std::move(baseline)};
    if(observation_noise){
        observation_noise->effective_covariance.resize(n*n);
        for(std::size_t i=0;i<n;++i)for(std::size_t j=0;j<n;++j)observation_noise->effective_covariance[i*n+j]=r(i,j);
    }
    if(m.config.report_innovation||m.config.innovation_gate_nis||needs_baseline){
        stats=needs_baseline&&m.adaptive_noise_scale==1.?baseline:filter_->innovation_with_state(x,p,observe,r,bank);
        if(stats.status!=Status::ok&&stats.status!=Status::unsupported)return {stats.status,std::move(stats),std::move(baseline),std::move(observation_noise)};
        if(m.config.innovation_gate_nis){
            if(!baseline.statistics)return {Status::unsupported,std::move(stats),std::move(baseline),std::move(observation_noise)};
            if(baseline.statistics->nis>*m.config.innovation_gate_nis)return {Status::outlier,std::move(stats),std::move(baseline),std::move(observation_noise)};
        }
    }
    Eigen::LLT<Eigen::MatrixXd> effective_noise(r);
    if(effective_noise.info()!=Eigen::Success)return {Status::invalid_measurement,std::move(stats),std::move(baseline),std::move(observation_noise)};
    const Eigen::MatrixXd whitened=effective_noise.matrixL().solve(o->jacobian);
    const PlanarCovariance info=whitened.transpose()*whitened;
    if(!info.allFinite())return {Status::numerical_failure,std::move(stats),std::move(baseline),std::move(observation_noise)};
    auto existing=recent_.find(m.config.id);
    if(!held&&existing==recent_.end()&&recent_.size()>=256){
        bool expired=false;
        for(const auto& item:recent_)if(seconds(m.measurement.stamp,item.second.stamp)>item.second.timeout){expired=true;break;}
        if(!expired)return {Status::queue_overflow,std::move(stats),std::move(baseline),std::move(observation_noise)};
    }
    auto previous_bank=bank;
    const Eigen::Matrix3d pose_before=p.topLeftCorner<3,3>();
    status=filter_->correct_with_state(x,p,observe,r,bank);if(status!=Status::ok)return {status,std::move(stats),std::move(baseline),std::move(observation_noise)};
    if(model.descriptor.pseudo_observation&&!options_.pseudo_observations_reduce_pose_uncertainty&&!reference_linear_base_){
        // Model constraints are not position evidence: keep the pre-update pose uncertainty.
        Eigen::Matrix3d added=pose_before-p.topLeftCorner<3,3>();
        added=.5*(added+added.transpose());
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(added);
        if(eig.info()!=Eigen::Success)return {Status::numerical_failure,std::move(stats),std::move(baseline),std::move(observation_noise)};
        const Eigen::Vector3d ev=eig.eigenvalues().cwiseMax(0.);
        p.topLeftCorner<3,3>()+=eig.eigenvectors()*ev.asDiagonal()*eig.eigenvectors().transpose();
    }
    if(!valid_bank(previous_bank,bank,true))return {Status::numerical_failure,std::move(stats),std::move(baseline),std::move(observation_noise)};
    if(!reference_linear_base_&&!filter_->supports_mode_bank())x(2)=std::remainder(x(2),2.*std::acos(-1.));
    if(!finite(x,p))return {Status::numerical_failure,std::move(stats),std::move(baseline),std::move(observation_noise)};
    if(held)recent_.clear();
    for(auto it=recent_.begin();it!=recent_.end();){
        if(seconds(m.measurement.stamp,it->second.stamp)>it->second.timeout)it=recent_.erase(it);else ++it;
    }
    const double timeout=m.config.freshness_timeout_ns?std::min(options_.validity_timeout,static_cast<double>(*m.config.freshness_timeout_ns)*1e-9):options_.validity_timeout;
    recent_[m.config.id]={m.measurement.source.generation,m.measurement.stamp,info,model.descriptor.pseudo_observation,timeout};
    x_=x;p_=p;bank_=std::move(bank);stamp_=m.measurement.stamp;gap_=gap;held_=held;
    if(!model.descriptor.pseudo_observation&&info.norm()>1e-12){last_update_=m.measurement.stamp;held_=false;}
    return {Status::ok,std::move(stats),std::move(baseline),std::move(observation_noise)};
}
Status PlanarEstimator::advance(Stamp t){
    PlanarState x=x_;PlanarCovariance p=p_;auto bank=bank_;bool held=held_,gap=gap_;
    auto s=propagate(stamp_,t,x,p,bank,held,gap);
    if(s==Status::ok){x_=x;p_=p;bank_=std::move(bank);stamp_=t;held_=held;gap_=gap;if(held)recent_.clear();}return s;
}
std::optional<GaussianPosterior> PlanarEstimator::gaussian_posterior()const{
    if(bank_||filter_->supports_mode_bank())return {};
    GaussianPosterior p{layout_,options_.reference_frame,stamp_,epoch_,x_,p_};
    if(filter_->accept_gaussian_posterior(p)!=Status::ok)return {};
    return p;
}
Status PlanarEstimator::switch_filter(std::unique_ptr<const IPlanarFilter> next){
    if(!next)return Status::invalid_configuration;
    if(!next->state_layout()||layout_!=next->state_layout()||next->supports_mode_bank()||
       next->supports_innovation()!=filter_->supports_innovation())return Status::unsupported;
    // Preserve the entire advertised capability set, including inactive models.
    for(const auto& item:models_){
        const auto n=item.second.descriptor.residual_dimension;
        if(filter_->supports_dimension(n)!=next->supports_dimension(n))return Status::unsupported;
    }
    auto posterior=gaussian_posterior();
    if(!posterior)return Status::unsupported;
    auto status=next->accept_gaussian_posterior(*posterior);
    if(status!=Status::ok)return status;
    auto owner=std::make_shared<const int>(0);
    filter_=std::move(next);
    checkpoint_owner_=std::move(owner);
    return Status::ok;
}
Status Fusion::switch_planar_filter(std::unique_ptr<const IPlanarFilter> next){
    auto* planar=dynamic_cast<PlanarEstimator*>(backend_.get());
    if(!planar)return Status::unsupported;
    if(temporal_.size())return Status::invalid_configuration;
    // Allocate the replay boundary before changing the filter, so failures
    // cannot leave a switched estimator with checkpoints from its predecessor.
    std::map<SourceId,std::optional<std::uint64_t>> floor;
    if(replay_enabled())for(const auto& entry:sources_)floor.emplace(entry.first,entry.second.last_sequence);
    auto status=planar->switch_filter(std::move(next));
    if(status!=Status::ok)return status;
    history_.clear();history_floor_=cursor_;history_floor_sequences_.swap(floor);
    return Status::ok;
}
struct PlanarEstimator::Checkpoint final:IBackendCheckpoint{
    std::shared_ptr<const int> owner;
    PlanarState x;
    PlanarCovariance p;
    std::optional<Stamp> stamp,last_update;
    RecentMap recent;PlanarFilterState bank;bool held,gap;
    Checkpoint(std::shared_ptr<const int> o,const PlanarState& s,const PlanarCovariance& c,
        std::optional<Stamp> t,std::optional<Stamp> u,const RecentMap& r,PlanarFilterState b,bool h,bool g):owner(std::move(o)),x(s),p(c),stamp(t),last_update(u),recent(r),bank(std::move(b)),held(h),gap(g){}
};
std::shared_ptr<const IBackendCheckpoint> PlanarEstimator::checkpoint()const{
    return std::make_shared<Checkpoint>(checkpoint_owner_,x_,p_,stamp_,last_update_,recent_,bank_,held_,gap_);
}
Status PlanarEstimator::add_position_variance(const std::array<double,4>& a){
    // Only for the planar6 chart (x, y in the reference frame); not for a held/gapped estimate,
    // whose pose uncertainty is already explicitly unknown.
    if(reference_linear_base_)return Status::unsupported;
    if(!stamp_||held_||gap_)return Status::uninitialized;
    Eigen::Matrix2d m;m<<a[0],a[1],a[2],a[3];
    if(!m.allFinite()||std::abs(m(0,1)-m(1,0))>1e-12)return Status::invalid_measurement;
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> eig(m);
    if(eig.info()!=Eigen::Success||eig.eigenvalues().minCoeff()<-1e-15)return Status::invalid_measurement;
    p_.topLeftCorner<2,2>()+=m;
    return Status::ok;
}
Status PlanarEstimator::adjust_position_covariance(const std::array<double,4>& a){
    if(reference_linear_base_)return Status::unsupported;
    if(!stamp_||held_||gap_)return Status::uninitialized;
    Eigen::Matrix2d d;d<<a[0],a[1],a[2],a[3];
    if(!d.allFinite()||std::abs(d(0,1)-d(1,0))>1e-12)return Status::invalid_measurement;
    PlanarCovariance next=p_;next.topLeftCorner<2,2>()+=d;
    next=.5*(next+next.transpose());
    Eigen::SelfAdjointEigenSolver<PlanarCovariance> eig(next);
    if(eig.info()!=Eigen::Success||eig.eigenvalues().minCoeff()<-1e-12)return Status::invalid_measurement;
    p_=next;return Status::ok;
}
Status PlanarEstimator::restore(const IBackendCheckpoint& c){
    const auto* saved=dynamic_cast<const Checkpoint*>(&c);
    if(!saved||saved->owner!=checkpoint_owner_)return Status::invalid_configuration;
    recent_=saved->recent;x_=saved->x;p_=saved->p;bank_=saved->bank;stamp_=saved->stamp;last_update_=saved->last_update;held_=saved->held;gap_=saved->gap;return Status::ok;
}
Status PlanarEstimator::reset(ResetMode mode){
    if((mode!=ResetMode::preserve_local_pose&&mode!=ResetMode::reset_local_origin)||
       epoch_==std::numeric_limits<std::uint64_t>::max())return Status::invalid_configuration;
    auto owner=std::make_shared<const int>(0);
    PlanarState x=PlanarState::Zero();PlanarCovariance p=PlanarCovariance::Zero();
    if(mode==ResetMode::preserve_local_pose){
        x.head<3>()=x_.head<3>();
        p.topLeftCorner<3,3>()=p_.topLeftCorner<3,3>();
    }else p.topLeftCorner<3,3>().diagonal().setConstant(options_.initial_pose_variance);
    // The old velocity is not evidence in a new clock epoch. Zero is merely the
    // initial prior with large configured uncertainty, not a measured standstill.
    p.bottomRightCorner<3,3>().diagonal().setConstant(options_.initial_velocity_variance);
    x_=x;p_=p;bank_.reset();stamp_.reset();last_update_.reset();recent_.clear();held_=false;
    if(mode==ResetMode::reset_local_origin)gap_=false;
    checkpoint_owner_=std::move(owner);++epoch_;
    return Status::ok;
}
void PlanarEstimator::forget_source(const SourceHandle& handle)noexcept{
    auto it=recent_.find(handle.id);
    if(it!=recent_.end()&&it->second.generation==handle.generation)recent_.erase(it);
}
PlanarObservability PlanarEstimator::observability(const PlanarState& x,const PlanarCovariance& p,std::optional<Stamp> stamp,bool held,bool gap)const{
    PlanarObservability out;
    const PlanarCovariance J=reference_linear_base_?body_jacobian(x):PlanarCovariance::Identity();
    const PlanarCovariance body_p=J*p*J.transpose();
    for(int i=0;i<6;++i)out.standard_deviation[i]=std::sqrt(std::max(0.,body_p(i,i)));
    // Conditional pose uncertainty after a gap is not the accumulated uncertainty.
    if(gap)for(int i=0;i<3;++i)out.standard_deviation[i]=std::numeric_limits<double>::infinity();
    if(!stamp||held)return out;
    PlanarCovariance physical=PlanarCovariance::Zero(),combined=PlanarCovariance::Zero();
    for(const auto& item:recent_){
        const auto& r=item.second;
        if(*stamp<r.stamp||seconds(*stamp,r.stamp)>r.timeout)continue;
        combined+=r.information;if(!r.pseudo)physical+=r.information;
    }
    auto rank_axes=[&](const PlanarCovariance& a,std::array<bool,6>& axes){
        Eigen::SelfAdjointEigenSolver<PlanarCovariance> eig(a);
        if(eig.info()!=Eigen::Success||!eig.eigenvalues().allFinite())return 0u;
        const double threshold=std::max(1e-12,eig.eigenvalues().maxCoeff()*options_.observability_relative_threshold);
        PlanarCovariance projection=PlanarCovariance::Zero();unsigned rank=0;
        for(int i=0;i<6;++i)if(eig.eigenvalues()(i)>threshold){
            projection.noalias()+=eig.eigenvectors().col(i)*eig.eigenvectors().col(i).transpose();++rank;
        }
        for(int i=0;i<6;++i)axes[i]=projection(i,i)>1.-1e-6;
        return rank;
    };
    if(reference_linear_base_){
        // Transform information into the same local body chart as the public axes.
        PlanarCovariance inv=PlanarCovariance::Identity();
        inv.block<2,2>(3,3)=J.block<2,2>(3,3).transpose();
        inv.block<2,1>(3,2)=-inv.block<2,2>(3,3)*J.block<2,1>(3,2);
        physical=(inv.transpose()*physical*inv).eval();combined=(inv.transpose()*combined*inv).eval();
    }
    out.physical_rank=rank_axes(physical,out.physical_axes);
    out.supported_rank=rank_axes(combined,out.supported_axes);
    // A pure pseudo-constraint cannot authorize full motion. This rank is
    // instantaneous and local, not a nonlinear history observability proof.
    out.motion_valid=out.physical_rank>0&&out.supported_axes[3]&&out.supported_axes[4]&&out.supported_axes[5]&&(!reference_linear_base_||out.supported_axes[2]);
    return out;
}
Estimate PlanarEstimator::snapshot()const{return make_estimate(x_,p_,stamp_,bank_,held_,gap_);}
EstimateQuery PlanarEstimator::predict_at(Stamp target)const{
    if(!stamp_)return {Status::uninitialized,{}};
    if(target<*stamp_)return {Status::out_of_order,{}};
    if(static_cast<long double>(target)-*stamp_>options_.forecast_horizon_ns)return {Status::time_gap,{}};
    auto x=x_;auto p=p_;auto bank=bank_;bool held=held_,gap=gap_;auto s=propagate(stamp_,target,x,p,bank,held,gap);
    if(s!=Status::ok)return {s,{}};
    return {Status::ok,make_estimate(x,p,target,bank,held,gap)};
}
TrajectoryQuery PlanarEstimator::predict_trajectory(Stamp horizon,Stamp step)const{
    if(!stamp_)return {Status::uninitialized,{}};
    if(horizon<=0||step<=0)return {Status::invalid_configuration,{}};
    if(horizon>options_.forecast_horizon_ns||horizon>static_cast<long double>(std::numeric_limits<Stamp>::max())-*stamp_)
        return {Status::time_gap,{}};
    const auto count=1+(horizon-1)/step;
    if(count>256)return {Status::invalid_configuration,{}};
    TrajectoryQuery out{Status::ok,{}};out.estimates.reserve(static_cast<std::size_t>(count));
    auto x=x_;auto p=p_;auto bank=bank_;bool held=held_,gap=gap_;Stamp from=*stamp_,offset=0;
    while(offset<horizon){
        offset+=std::min(step,horizon-offset);
        const Stamp target=*stamp_+offset;
        auto s=propagate(from,target,x,p,bank,held,gap);
        if(s!=Status::ok)return {s,{}};
        out.estimates.push_back(make_estimate(x,p,target,bank,held,gap));from=target;
    }
    return out;
}
Estimate PlanarEstimator::make_estimate(const PlanarState& x,const PlanarCovariance& p,std::optional<Stamp> stamp,const PlanarFilterState& bank,bool held,bool gap)const{
    Estimate e;e.stamp=stamp.value_or(0);e.timeline_epoch=epoch_;
    e.odom_from_base.translation={x(0),x(1),0.};
    e.odom_from_base.rotation_xyzw={0.,0.,std::sin(x(2)/2.),std::cos(x(2)/2.)};
    Eigen::Vector2d velocity=x.segment<2>(3);
    PlanarCovariance output_p=p;
    if(reference_linear_base_){velocity=Eigen::Rotation2Dd(-x(2))*velocity;const auto J=body_jacobian(x);output_p=J*p*J.transpose();}
    e.body_twist={velocity.x(),velocity.y(),0.,0.,0.,x(5)};
    std::array<double,36> pose{},twist{};
    for(int i:{2,3,4}){pose[i*6+i]=1e6;twist[i*6+i]=1e6;}
    const int axes[]={0,1,5};
    for(int i=0;i<3;++i)for(int j=0;j<3;++j){
        pose[axes[i]*6+axes[j]]=output_p(i,j);twist[axes[i]*6+axes[j]]=output_p(i+3,j+3);
    }
    if(!gap)e.pose_covariance=pose;
    e.twist_covariance=twist;e.prediction_held=held;e.trajectory_gap=gap;
    e.planar_observability=observability(x,p,stamp,held,gap);
    e.local_valid=!gap&&e.planar_observability->motion_valid&&stamp&&last_update_&&seconds(*stamp,*last_update_)<=options_.validity_timeout;
    if(bank&&!held)e.motion_modes=filter_->motion_modes(bank);
    return e;
}
}
