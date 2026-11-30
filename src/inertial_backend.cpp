#include "odom/backends/inertial.hpp"
#include "odom/planar_estimator.hpp"
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
namespace odom {
namespace {
using C=ObservationComponent;
using Mat6=Eigen::Matrix<double,6,6>;
constexpr const char* imu_model="inertial_imu_interval";
std::optional<Eigen::Matrix3d> core_rotation(const Transform& t){
    const Eigen::Map<const Eigen::Vector3d> p(t.translation.data());
    const Eigen::Map<const Eigen::Vector4d> q(t.rotation_xyzw.data());
    if(!p.allFinite()||p.norm()>1e-9||!q.allFinite()||std::abs(q.squaredNorm()-1.)>1e-8)return {};
    return Eigen::Quaterniond(q[3],q[0],q[1],q[2]).normalized().toRotationMatrix();
}
class Backend final:public IEstimatorBackend{
public:
    explicit Backend(InertialBackendOptions o):o_(std::move(o)),session_(o_.session),now_(o_.initial.stamp){
        if(o_.reference_frame.empty()||session_.initialize(o_.initial,0)!=Status::ok)
            throw std::invalid_argument("invalid inertial prior");
    }
    FrameId local_reference_frame()const override{return o_.reference_frame;}
    TemporalCapabilities temporal_capabilities()const noexcept override{TemporalCapabilities t;t.process_intervals=true;return t;}
    std::optional<BackendCapabilities> capabilities()const override{
        BackendCapabilities c;c.state_layout=inertial_state_layout;
        c.measurement_models={imu_model,"inertial_position","inertial_velocity","inertial_attitude","inertial_pose"};
        c.required_model_groups={{imu_model}};c.outputs={BackendOutput::local_pose,BackendOutput::pose_covariance,BackendOutput::inertial_status};
        c.temporal=temporal_capabilities();c.innovation_statistics=true;return c;
    }
    bool supports(const SourceConfig& c)const override{
        if(c.target!=Target::local||c.reference_frame!=o_.reference_frame||!c.rigid_mount||
           c.uncertainty||c.adaptive_noise||c.cross_validation||c.report_uncertainty||c.belief_provider||c.fixed_anchor||
           !c.provenance||!c.provenance->complete||c.provenance->physical_sources.empty())return false;
        if(c.model==imu_model)return c.id==o_.session.core_imu_stream&&c.noise_scale==1.&&
            !c.innovation_gate_nis&&!c.report_innovation&&
            (!c.freshness_timeout_ns||*c.freshness_timeout_ns==o_.session.freshness_ns);
        return std::find(o_.session.independent_correction_streams.begin(),o_.session.independent_correction_streams.end(),c.id)!=o_.session.independent_correction_streams.end()&&
            (c.model=="inertial_position"||c.model=="inertial_velocity"||c.model=="inertial_attitude"||c.model=="inertial_pose");
    }
    std::optional<MeasurementDescriptor> descriptor(const SourceConfig& c)const override{
        if(!supports(c))return {};
        MeasurementDescriptor d;d.state_layout=inertial_state_layout;d.frame=ObservationFrame::aligned_reference;
        if(c.model==imu_model){
            d.payload_dimension=d.residual_dimension=6;d.time=ObservationTime::process_interval;d.frame=ObservationFrame::sensor;
            d.components={C::specific_force_x,C::specific_force_y,C::specific_force_z,C::angular_x,C::angular_y,C::angular_z};
        }else if(c.model=="inertial_pose"){
            d.payload_dimension=7;d.residual_dimension=6;d.components={C::rotation_x,C::rotation_y,C::rotation_z,C::position_x,C::position_y,C::position_z};
        }else if(c.model=="inertial_attitude"){
            d.payload_dimension=4;d.residual_dimension=3;d.components={C::rotation_x,C::rotation_y,C::rotation_z};
        }else{
            d.payload_dimension=d.residual_dimension=3;
            d.components=c.model=="inertial_position"?std::vector<C>{C::position_x,C::position_y,C::position_z}:std::vector<C>{C::velocity_x,C::velocity_y,C::velocity_z};
        }
        return d;
    }
    Status update(const ResolvedMeasurement& m)override{return update_report(m).status;}
    UpdateReport update_report(const ResolvedMeasurement& m)override{
        if(!supports(m.config)||m.adaptive_noise_scale!=1.)return {Status::unsupported};
        const auto& z=m.measurement;
        if(!m.config.enabled)return {Status::disabled};
        if(!matches_descriptor(z,*descriptor(m.config))||!std::isfinite(m.config.noise_scale)||m.config.noise_scale<=0)return {Status::invalid_measurement};
        if(z.source.id!=m.config.id)return {Status::invalid_configuration};
        auto primary=std::find_if(z.evidence_ids.begin(),z.evidence_ids.end(),[&](const auto& e){return e.stream==m.config.id;});
        if(primary==z.evidence_ids.end()||!valid_evidence_ids(z.evidence_ids))return {Status::invalid_measurement};
        if(m.config.model==imu_model){
            if(z.evidence_ids.size()!=1||!m.start_base_from_sensor)return {Status::unsupported};
            const auto r=core_rotation(m.base_from_sensor),start=core_rotation(*m.start_base_from_sensor);
            if(!r||!start||!r->isApprox(*start,1e-9)||(core_rotation_&&!r->isApprox(*core_rotation_,1e-9)))
                return {Status::unsupported};
            if(m.config.max_interval_ns&&static_cast<long double>(z.stamp)-*z.start_stamp>*m.config.max_interval_ns)return {Status::time_gap};
            Mat6 expected=Mat6::Zero();expected.topLeftCorner<3,3>()=o_.session.noise.accelerometer;expected.bottomRightCorner<3,3>()=o_.session.noise.gyro;
            const Eigen::Map<const Eigen::Matrix<double,6,6,Eigen::RowMajor>> density(z.covariance.data());
            Mat6 rotate=Mat6::Zero();rotate.topLeftCorner<3,3>()=*r;rotate.bottomRightCorner<3,3>()=*r;
            const Mat6 body_density=rotate*density*rotate.transpose();
            if(!body_density.isApprox(expected,1e-9))return {Status::invalid_measurement};
            const InertialInterval interval{*z.start_stamp,z.stamp,(*r)*Eigen::Map<const Eigen::Vector3d>(z.value.data()),(*r)*Eigen::Map<const Eigen::Vector3d>(z.value.data()+3)};
            const auto status=session_.predict(interval,epoch_,*primary);
            if(status==Status::ok){now_=z.stamp;core_rotation_=*r;}
            return {status};
        }
        auto snap=session_.snapshot(now_);
        if(!snap.posterior||snap.trajectory_gap)return {Status::history_unavailable};
        InertialObservation obs;obs.stamp=z.stamp;obs.value=z.value;obs.covariance=z.covariance;obs.base_from_sensor=m.base_from_sensor;
        obs.kind=m.config.model=="inertial_position"?InertialObservationKind::reference_position:
            m.config.model=="inertial_velocity"?InertialObservationKind::reference_velocity:
            m.config.model=="inertial_attitude"?InertialObservationKind::body_attitude:InertialObservationKind::reference_pose;
        for(auto& x:obs.covariance)x*=m.config.noise_scale;
        const auto linear=linearize_inertial_observation(*snap.posterior,obs);
        if(linear.status!=Status::ok)return {linear.status};
        const auto& l=*linear.observation;
        auto stats=make_innovation_statistics(l.residual,l.jacobian*snap.posterior->covariance*l.jacobian.transpose()+l.covariance,InnovationKind::linearized_gaussian);
        if(stats.status!=Status::ok)return {stats.status,std::move(stats)};
        auto upstream=z.evidence_ids;upstream.erase(upstream.begin()+std::distance(z.evidence_ids.begin(),primary));
        const auto q=session_.correct(obs,epoch_,*primary,upstream,{m.config.innovation_gate_nis,.5});
        return {q.status,std::move(stats)};
    }
    Status advance(Stamp t)override{
        if(t<now_)return Status::out_of_order;
        auto s=session_.snapshot(t);
        if(!s.posterior)return s.status;
        if(t==s.posterior->stamp)return Status::ok;
        if(s.trajectory_gap){now_=t;return Status::ok;}
        // A clock tick is not an IMU interval. Wait for a real interval;
        // beyond the configured deadline publish a sticky gap at last real pose.
        if(static_cast<long double>(t)-s.posterior->stamp<=o_.session.freshness_ns)return Status::pending_measurements;
        auto status=session_.declare_gap(t,epoch_);
        if(status==Status::ok)now_=t;return status;
    }
    void forget_source(const SourceHandle& h)noexcept override{if(h.id==o_.session.core_imu_stream)session_.invalidate_core_imu();}
    Status reset(ResetMode mode)override{
        if(mode!=ResetMode::reset_local_origin||epoch_==std::numeric_limits<std::uint64_t>::max())return Status::unsupported;
        const auto status=session_.reset(o_.initial,epoch_+1);
        if(status==Status::ok){++epoch_;now_=o_.initial.stamp;core_rotation_.reset();}return status;
    }
    Estimate snapshot()const override{
        Estimate e;auto s=session_.snapshot(now_);e.prediction_held=!s.imu_fresh;e.trajectory_gap=s.trajectory_gap;
        if(!s.posterior)return e;
        const auto& p=*s.posterior;const auto& x=p.mean;
        e.stamp=p.stamp;e.odom_from_base=x.reference_from_base;e.local_valid=s.imu_fresh&&!s.trajectory_gap;
        InertialStatus status;status.imu_fresh=s.imu_fresh;
        for(int i=0;i<3;++i){status.reference_velocity[i]=x.reference_velocity[i];status.accelerometer_bias[i]=x.accelerometer_bias[i];status.gyro_bias[i]=x.gyro_bias[i];}
        e.inertial_status=status;
        const auto& q=x.reference_from_base.rotation_xyzw;
        const Eigen::Matrix3d R=Eigen::Quaterniond(q[3],q[0],q[1],q[2]).normalized().toRotationMatrix();
        Mat6 J=Mat6::Zero();J.topRightCorner<3,3>()=R;J.bottomLeftCorner<3,3>()=R;
        const Mat6 P=J*p.covariance.topLeftCorner<6,6>()*J.transpose();
        if(!s.trajectory_gap){std::array<double,36> cov{};for(int i=0;i<6;++i)for(int j=0;j<6;++j)cov[i*6+j]=P(i,j);e.pose_covariance=cov;}
        // No instantaneous angular velocity or twist covariance in this state.
        return e;
    }
private:
    InertialBackendOptions o_;InertialSession session_;Stamp now_;std::uint64_t epoch_{};
    std::optional<Eigen::Matrix3d> core_rotation_;
};
}
std::unique_ptr<IEstimatorBackend> make_inertial_backend(InertialBackendOptions o){return std::make_unique<Backend>(std::move(o));}
Status register_inertial_backend(BackendRegistry& r,InertialBackendOptions o){
    try{auto f=[o]{return make_inertial_backend(o);};
        return r.add({"inertial.gtsam_combined",BackendFamily::recursive_gaussian,inertial_state_layout,true,false,false,f()->capabilities()},f);
    }catch(const std::invalid_argument&){return Status::invalid_configuration;}
}
}
