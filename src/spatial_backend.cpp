#include "odom/backends/spatial.hpp"
#include "odom/planar_estimator.hpp" // shared innovation statistics
#include <Eigen/Geometry>
#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>
#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <stdexcept>

namespace odom {
namespace {
using Mat6=Eigen::Matrix<double,6,6>;
using C=ObservationComponent;
bool positive(double x){return std::isfinite(x)&&x>0;}
bool valid_options(const SpatialEstimatorOptions& o){
    return !o.reference_frame.empty()&&positive(o.initial_pose_variance)&&positive(o.initial_twist_variance)&&
        o.motion_noise.acceleration_density.allFinite()&&(o.motion_noise.acceleration_density.array()>=0).all()&&
        o.freshness_ns>0&&o.coast_ns>=o.freshness_ns&&o.coast_ns<=5000000000LL&&
        positive(o.observability_relative_threshold)&&o.observability_relative_threshold<1&&
        positive(o.max_rotation_correction_rad)&&o.max_rotation_correction_rad<=1&&o.max_sources>0&&o.max_sources<=256;
}
long double elapsed(Stamp a,Stamp b){return static_cast<long double>(a)-b;}
struct Recent {std::uint64_t generation{};Stamp stamp{},timeout{};Mat6 info{Mat6::Zero()};};
struct Data {
    SpatialGaussianPosterior p;
    std::optional<Stamp> stamp,last_full;
    std::map<SourceId,Recent> recent;
    bool held{true},gap{};
};
SpatialGaussianPosterior prior(const SpatialEstimatorOptions& o){
    SpatialGaussianPosterior p;
    p.covariance.setZero();
    p.covariance.topLeftCorner<6,6>().diagonal().setConstant(o.initial_pose_variance);
    p.covariance.bottomRightCorner<6,6>().diagonal().setConstant(o.initial_twist_variance);
    return p;
}
class Backend final:public IEstimatorBackend{
public:
    explicit Backend(SpatialEstimatorOptions o):o_(std::move(o)){
        if(!valid_options(o_))throw std::invalid_argument("invalid spatial estimator options");
        d_.p=prior(o_);
    }
    FrameId local_reference_frame()const override{return o_.reference_frame;}
    bool supports(const SourceConfig& c)const override{
        return c.target==Target::local&&c.reference_frame==o_.reference_frame&&
            !c.uncertainty&&!c.adaptive_noise&&!c.cross_validation&&!c.report_uncertainty&&
            !c.belief_provider&&!c.fixed_anchor&&
            (c.model=="spatial_pose_se3"||c.model=="spatial_twist_se3"||c.model=="spatial_gyro_xyz");
    }
    std::optional<BackendCapabilities> capabilities()const override{
        BackendCapabilities c;c.state_layout=spatial_state_layout;
        c.measurement_models={"spatial_pose_se3","spatial_twist_se3","spatial_gyro_xyz"};
        c.outputs={BackendOutput::local_pose,BackendOutput::body_twist,BackendOutput::pose_covariance,
            BackendOutput::twist_covariance,BackendOutput::spatial_observability};
        c.innovation_statistics=true;return c;
    }
    std::optional<MeasurementDescriptor> descriptor(const SourceConfig& c)const override{
        if(!supports(c))return {};
        MeasurementDescriptor d;d.state_layout=spatial_state_layout;
        if(c.model=="spatial_pose_se3"){
            d.payload_dimension=7;d.residual_dimension=6;
            d.frame=ObservationFrame::aligned_reference;
            d.components={C::position_x,C::position_y,C::position_z,C::rotation_x,C::rotation_y,C::rotation_z};
        }else{
            const bool gyro=c.model=="spatial_gyro_xyz";
            d.payload_dimension=d.residual_dimension=gyro?3:6;
            d.components=gyro?std::vector<C>{C::angular_x,C::angular_y,C::angular_z}:
                std::vector<C>{C::velocity_x,C::velocity_y,C::velocity_z,C::angular_x,C::angular_y,C::angular_z};
            d.requires_mount_twist=!c.rigid_mount;
        }
        // No generic cross-source comparison or scalar periodic angle rows.
        return d;
    }
    Status advance(Stamp t)override{
        auto next=d_;auto s=propagate(next,t);
        if(s==Status::ok)d_=std::move(next);
        return s;
    }
    Status update(const ResolvedMeasurement& m)override{return update_report(m).status;}
    UpdateReport update_report(const ResolvedMeasurement& m)override{
        if(!supports(m.config)||m.adaptive_noise_scale!=1.)return {Status::unsupported};
        if(!positive(m.config.noise_scale)||!matches_descriptor(m.measurement,*descriptor(m.config)))
            return {Status::invalid_measurement};
        auto next=d_;
        auto status=propagate(next,m.measurement.stamp);
        if(status!=Status::ok)return {status};
        if(next.gap&&m.config.model=="spatial_pose_se3")return {Status::history_unavailable};
        auto z=linearize_spatial_observation(next.p.mean,o_.reference_frame,m);
        if(z.status!=Status::ok)return {z.status};
        auto& obs=*z.observation;obs.covariance*=m.config.noise_scale;
        auto stats=make_innovation_statistics(obs.residual,obs.jacobian*next.p.covariance*obs.jacobian.transpose()+obs.covariance,
                                             InnovationKind::linearized_gaussian);
        if(stats.status!=Status::ok)return {stats.status,std::move(stats)};
        auto corrected=correct_spatial_gaussian(next.p,obs,{m.config.innovation_gate_nis,o_.max_rotation_correction_rad});
        if(corrected.status!=Status::ok)return {corrected.status,std::move(stats)};
        if(m.config.model!="spatial_pose_se3"){
            const Eigen::LLT<Eigen::MatrixXd> llt(obs.covariance);
            if(llt.info()!=Eigen::Success)return {Status::numerical_failure,std::move(stats)};
            const Eigen::MatrixXd h=llt.matrixL().solve(obs.jacobian.rightCols<6>());
            const Mat6 info=h.transpose()*h;
            if(!info.allFinite())return {Status::numerical_failure,std::move(stats)};
            const auto& id=m.measurement.source.id;
            if(!next.recent.count(id)&&next.recent.size()>=o_.max_sources)return {Status::queue_overflow,std::move(stats)};
            next.recent[id]={m.measurement.source.generation,m.measurement.stamp,
                std::min(o_.freshness_ns,m.config.freshness_timeout_ns.value_or(o_.freshness_ns)),info};
        }
        next.p=*corrected.posterior;
        if(m.config.model=="spatial_twist_se3"&&observability(next).physical_twist_rank==6){
            next.last_full=m.measurement.stamp;next.held=false;
        }
        d_=std::move(next);
        return {Status::ok,std::move(stats)};
    }
    void forget_source(const SourceHandle& h)noexcept override{
        auto i=d_.recent.find(h.id);
        if(i!=d_.recent.end()&&i->second.generation==h.generation)d_.recent.erase(i);
    }
    Status reset(ResetMode mode)override{
        if(mode!=ResetMode::preserve_local_pose&&mode!=ResetMode::reset_local_origin)return Status::invalid_configuration;
        Data next;next.p=prior(o_);
        if(mode==ResetMode::preserve_local_pose){
            next.p.mean.reference_from_base=d_.p.mean.reference_from_base;
            next.p.covariance.topLeftCorner<6,6>()=d_.p.covariance.topLeftCorner<6,6>();
            next.gap=d_.gap;
        }
        d_=std::move(next);return Status::ok;
    }
    Estimate snapshot()const override{
        Estimate e;e.stamp=d_.stamp.value_or(0);e.odom_from_base=d_.p.mean.reference_from_base;
        for(int i=0;i<6;++i)e.body_twist[i]=d_.p.mean.body_twist[i];
        e.prediction_held=d_.held;e.trajectory_gap=d_.gap;
        auto o=observability(d_);
        o.motion_valid=o.physical_twist_rank==6&&!d_.held&&!d_.gap;
        e.spatial_observability=o;e.local_valid=d_.stamp.has_value()&&o.motion_valid;
        const auto& q=e.odom_from_base.rotation_xyzw;
        const Eigen::Matrix3d R=Eigen::Quaterniond(q[3],q[0],q[1],q[2]).toRotationMatrix();
        Mat6 J=Mat6::Zero();J.topLeftCorner<3,3>()=R;J.bottomRightCorner<3,3>()=R;
        const Mat6 pose=J*d_.p.covariance.topLeftCorner<6,6>()*J.transpose();
        std::array<double,36> pc{},tc{};
        for(int i=0;i<6;++i)for(int k=0;k<6;++k){
            pc[6*i+k]=pose(i,k);tc[6*i+k]=d_.p.covariance(6+i,6+k);
        }
        if(!d_.gap)e.pose_covariance=pc;
        e.twist_covariance=tc;return e;
    }
private:
    SpatialObservability observability(const Data& d)const{
        SpatialObservability out;
        for(int i=0;i<6;++i)out.twist_standard_deviation[i]=std::sqrt(d.p.covariance(6+i,6+i));
        Mat6 info=Mat6::Zero();
        for(const auto& item:d.recent){
            const auto& r=item.second;
            if(d.stamp&&*d.stamp>=r.stamp&&elapsed(*d.stamp,r.stamp)<=r.timeout)info+=r.info;
        }
        if(!info.allFinite())return out;
        Eigen::SelfAdjointEigenSolver<Mat6> eig(info);
        if(eig.info()!=Eigen::Success)return out;
        const double threshold=std::max(1e-12,eig.eigenvalues().maxCoeff()*o_.observability_relative_threshold);
        Mat6 projection=Mat6::Zero();
        for(int i=0;i<6;++i)if(eig.eigenvalues()[i]>threshold){
            ++out.physical_twist_rank;
            projection.noalias()+=eig.eigenvectors().col(i)*eig.eigenvectors().col(i).transpose();
        }
        for(int i=0;i<6;++i)out.physical_twist_axes[i]=projection(i,i)>1.-1e-6;
        return out;
    }
    Status propagate(Data& d,Stamp t)const{
        if(!d.stamp){d.stamp=t;return Status::ok;}
        if(t<*d.stamp)return Status::out_of_order;
        const auto dt=elapsed(t,*d.stamp);
        if(dt==0)return Status::ok;
        // Before the first full physical twist, no pose integration is justified.
        // After losing it, never silently integrate an unobserved interval.
        if(d.held||!d.last_full||elapsed(t,*d.last_full)>o_.coast_ns||dt>o_.coast_ns){
            if(!d.held&&d.last_full){
                d.gap=true;auto pose=d.p.mean.reference_from_base;d.p=prior(o_);
                d.p.mean.reference_from_base=pose;d.recent.clear();
            }
            d.held=true;d.stamp=t;return Status::ok;
        }
        const double sec=static_cast<double>(dt*1e-9L);
        const double angle=sec*d.p.mean.body_twist.tail<3>().norm();
        const double count=std::max(std::ceil(sec/.05),std::ceil(angle));
        if(!std::isfinite(count)||count>256)return Status::time_gap;
        const int steps=std::max(1,static_cast<int>(count));
        for(int i=0;i<steps;++i){
            auto q=predict_spatial_gaussian(d.p,sec/steps,o_.motion_noise);
            if(q.status!=Status::ok)return q.status;
            d.p=*q.posterior;
        }
        d.stamp=t;return Status::ok;
    }
    SpatialEstimatorOptions o_;Data d_;
};
}
std::unique_ptr<IEstimatorBackend> make_spatial_gaussian_backend(SpatialEstimatorOptions o){
    return std::make_unique<Backend>(std::move(o));
}
Status register_spatial_gaussian(BackendRegistry& registry,SpatialEstimatorOptions o){
    if(!valid_options(o))return Status::invalid_configuration;
    auto factory=[o]{return make_spatial_gaussian_backend(o);};
    return registry.add({"spatial.gaussian",BackendFamily::recursive_gaussian,spatial_state_layout,false,false,false,
        factory()->capabilities()},factory);
}
}
