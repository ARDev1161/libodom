#include "odom/metric_motion.hpp"
#include "odom/provenance.hpp"
#include "odom/planar_motion_model.hpp"
#include <Eigen/Geometry>
#include <Eigen/Cholesky>
#include <cmath>
namespace odom {
namespace {
std::optional<double> yaw(const Transform& t){
    for(double v:t.translation)if(!std::isfinite(v))return {};
    Eigen::Quaterniond q(t.rotation_xyzw[3],t.rotation_xyzw[0],t.rotation_xyzw[1],t.rotation_xyzw[2]);
    if(!q.coeffs().allFinite()||std::abs(q.norm()-1.)>1e-6||std::abs(q.x())>1e-6||std::abs(q.y())>1e-6)return {};
    q.normalize();return std::atan2(2.*q.w()*q.z(),1.-2.*q.z()*q.z());
}
bool covariance_ok(const std::vector<double>& v,std::size_t n){
    if(v.size()!=n*n)return false;
    using Row=Eigen::Matrix<double,Eigen::Dynamic,Eigen::Dynamic,Eigen::RowMajor>;
    Eigen::MatrixXd p=Eigen::Map<const Row>(v.data(),n,n);
    return p.allFinite()&&p.isApprox(p.transpose(),1e-10)&&Eigen::LLT<Eigen::MatrixXd>(p).info()==Eigen::Success;
}
}
MeasurementDescriptor relative_pose_descriptor(){
    using C=ObservationComponent;
    return {3,3,{2},ObservationFrame::start_sensor,ObservationTime::interval,
        {C::relative_x,C::relative_y,C::relative_yaw},planar_state_layout,false,false};
}
RelativePoseQuery normalize_relative_pose(const ResolvedMeasurement& m){
    const auto& z=m.measurement;
    if(m.config.model!=relative_pose_model||m.config.target!=Target::local)return {Status::unsupported,{}};
    if(m.config.id!=z.source.id||!matches_descriptor(z,relative_pose_descriptor())||!covariance_ok(z.covariance,3))return {Status::invalid_measurement,{}};
    if(!m.start_base_from_sensor)return {Status::missing_transform,{}};
    auto a0=yaw(*m.start_base_from_sensor),a1=yaw(m.base_from_sensor);
    if(!a0||!a1)return {Status::unsupported,{}};
    const double theta=std::remainder(*a0+z.value[2]-*a1,2.*std::acos(-1.));
    const Eigen::Matrix2d r0=Eigen::Rotation2Dd(*a0).toRotationMatrix(),r=Eigen::Rotation2Dd(theta).toRotationMatrix();
    const Eigen::Vector2d t0(m.start_base_from_sensor->translation.data()),t1(m.base_from_sensor.translation.data());
    const Eigen::Vector2d d(z.value.data()),t=t0+r0*d-r*t1;
    Eigen::Matrix2d j;j<<0.,-1.,1.,0.;
    Eigen::Matrix3d jac=Eigen::Matrix3d::Identity();jac.topLeftCorner<2,2>()=r0;jac.topRightCorner<2,1>()=-j*r*t1;
    const Eigen::Matrix3d p=jac*Eigen::Map<const Eigen::Matrix<double,3,3,Eigen::RowMajor>>(z.covariance.data())*jac.transpose();
    if(!t.allFinite()||!p.allFinite()||Eigen::LLT<Eigen::Matrix3d>(p).info()!=Eigen::Success)return {Status::numerical_failure,{}};
    RelativeBasePose out;out.start=*z.start_stamp;out.end=z.stamp;out.source=z.source;
    out.start_base_from_end_base={{t.x(),t.y(),0.},{0.,0.,std::sin(theta/2),std::cos(theta/2)}};
    for(int i=0;i<3;++i)for(int k=0;k<3;++k)out.covariance[i*3+k]=p(i,k);
    return {Status::ok,std::move(out)};
}
MetricMotionQuery normalize_metric_motion(const MetricMotionSample& s,const SourceConfig& c){
    if(s.source.id!=c.id||!s.source.generation||s.sensor_frame.empty()||s.reference_frame.empty()||
       s.sensor_frame!=c.sensor_frame||s.reference_frame!=c.reference_frame||c.target!=Target::local)
        return {Status::invalid_configuration,{}};
    if(!c.enabled)return {Status::disabled,{}};
    if(!s.metric_scale_known||!valid_evidence_ids(s.evidence_ids))return {Status::invalid_measurement,{}};
    std::size_t n=0;
    switch(s.kind){
    case MetricMotionKind::planar_flow:
        if(c.model!="flow_xy"&&c.model!="floor_flow_xy")return {Status::unsupported,{}};
        n=2;break;
    case MetricMotionKind::complete_twist:
        if(c.model!="metric_twist_se2"&&c.model!="camera_twist_se2"&&c.model!="vio_twist_se2"&&c.model!="lidar_twist_se2"&&c.model!="wheel_planar_twist")return {Status::unsupported,{}};
        n=3;break;
    case MetricMotionKind::relative_pose:
        if(c.model!=relative_pose_model)return {Status::unsupported,{}};
        n=3;break;
    }
    if(!n||s.value.size()!=n||!covariance_ok(s.covariance,n)||
       !std::all_of(s.value.begin(),s.value.end(),[](double v){return std::isfinite(v);})||
       (n==3&&!s.rotation_observed))return {Status::invalid_measurement,{}};
    if(s.kind==MetricMotionKind::relative_pose){
        if(!s.start_stamp||*s.start_stamp>=s.stamp)return {Status::invalid_measurement,{}};
        if(c.max_interval_ns&&static_cast<long double>(s.stamp)-*s.start_stamp>*c.max_interval_ns)return {Status::time_gap,{}};
    }else if(s.start_stamp)return {Status::invalid_measurement,{}};
    Measurement z{s.source,s.stamp,s.start_stamp,s.sequence,s.value,s.covariance,s.arrival_stamp,s.evidence_ids};
    if(s.kind==MetricMotionKind::relative_pose)z.value[2]=std::remainder(z.value[2],2.*std::acos(-1.));
    return {Status::ok,std::move(z)};
}
}
