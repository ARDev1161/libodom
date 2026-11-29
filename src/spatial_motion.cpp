#include "odom/spatial_motion.hpp"
#include <Eigen/Geometry>
#include <sstream>
#include <sophus/se3.hpp>
#include <cmath>

namespace odom {
namespace {
constexpr double pi=3.14159265358979323846;
constexpr double numeric_limit=1e12; // explicit arithmetic domain, not a robot speed limit
using Group=Sophus::SE3d;
using Mat6=Eigen::Matrix<double,6,6>;
template<class Derived>bool bounded(const Eigen::MatrixBase<Derived>& v){
    return v.allFinite()&&v.cwiseAbs().maxCoeff()<=numeric_limit;
}
bool valid(const SpatialState& s){
    const auto p=Eigen::Map<const Eigen::Vector3d>(s.reference_from_base.translation.data());
    const auto q=Eigen::Map<const Eigen::Vector4d>(s.reference_from_base.rotation_xyzw.data());
    return bounded(p)&&q.allFinite()&&std::abs(q.squaredNorm()-1.)<=1e-8&&bounded(s.body_twist);
}
Group group(const Transform& t){
    Eigen::Quaterniond q(t.rotation_xyzw[3],t.rotation_xyzw[0],t.rotation_xyzw[1],t.rotation_xyzw[2]);
    q.normalize();
    return Group(q,Eigen::Map<const Eigen::Vector3d>(t.translation.data()));
}
Transform transform(const Group& g){
    Transform t;
    Eigen::Map<Eigen::Vector3d>(t.translation.data())=g.translation();
    Eigen::Map<Eigen::Vector4d>(t.rotation_xyzw.data())=g.unit_quaternion().coeffs();
    return t;
}
SpatialCovariance flow_jacobian(const SpatialTangent& twist,double dt){
    SpatialCovariance f=SpatialCovariance::Identity();
    const SpatialTangent a=-dt*twist;
    f.topLeftCorner<6,6>()=Group::exp(a).Adj();
    f.topRightCorner<6,6>()=dt*Group::leftJacobian(a);
    return f;
}
}
SpatialStateQuery spatial_boxplus(const SpatialState& s,const SpatialError& e){
    if(!valid(s)||!bounded(e))return {Status::invalid_measurement,{}};
    if(e.segment<3>(3).norm()>=pi-1e-6)return {Status::unsupported,{}};
    SpatialState out{transform(group(s.reference_from_base)*Group::exp(e.head<6>())),s.body_twist+e.tail<6>()};
    if(!valid(out))return {Status::numerical_failure,{}};
    return {Status::ok,out};
}
SpatialErrorQuery spatial_boxminus(const SpatialState& value,const SpatialState& reference){
    if(!valid(value)||!valid(reference))return {Status::invalid_measurement,{}};
    const auto delta=group(reference.reference_from_base).inverse()*group(value.reference_from_base);
    // Quaternion scalar is sign-invariant here; avoid choosing an axis at the cut.
    if(std::abs(delta.unit_quaternion().w())<=std::sin(.5e-6))return {Status::unsupported,{}};
    SpatialError e;
    e.head<6>()=delta.log();e.tail<6>()=value.body_twist-reference.body_twist;
    if(!bounded(e))return {Status::numerical_failure,{}};
    return {Status::ok,e};
}
SpatialMotionQuery predict_spatial_constant_twist(const SpatialState& s,double dt,SpatialMotionNoise noise){
    if(!valid(s)||!std::isfinite(dt)||dt<0||!bounded(noise.acceleration_density)||
       (noise.acceleration_density.array()<0).any())return {Status::invalid_measurement,{}};
    if(dt>1||dt*s.body_twist.tail<3>().norm()>pi/2)return {Status::time_gap,{}};
    SpatialMotionPrediction out;out.state=s;
    if(dt==0)return {Status::ok,out};
    out.state.reference_from_base=transform(group(s.reference_from_base)*Group::exp(dt*s.body_twist));
    out.jacobian=flow_jacobian(s.body_twist,dt);
    // Exact flow sensitivity F(s) maps a white acceleration impulse at t-s
    // to the endpoint. Integrate F(s) G D G^T F(s)^T in the right tangent.
    constexpr double nodes[]={-.906179845938664,-.538469310105683,0,.538469310105683,.906179845938664};
    constexpr double weights[]={.236926885056189,.478628670499366,.568888888888889,.478628670499366,.236926885056189};
    const Mat6 density=noise.acceleration_density.array().square().matrix().asDiagonal();
    for(int i=0;i<5;++i){
        const auto f=flow_jacobian(s.body_twist,.5*dt*(nodes[i]+1));
        const Eigen::Matrix<double,12,6> g=f.rightCols<6>();
        out.process_covariance.noalias()+=.5*dt*weights[i]*g*density*g.transpose();
    }
    out.process_covariance=(.5*(out.process_covariance+out.process_covariance.transpose())).eval();
    if(!valid(out.state)||!out.jacobian.allFinite()||!out.process_covariance.allFinite())
        return {Status::numerical_failure,{}};
    return {Status::ok,out};
}
}
