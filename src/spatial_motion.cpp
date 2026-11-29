#include "odom/spatial_observation.hpp"
#include <Eigen/Cholesky>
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
SpatialResetJacobianQuery spatial_reset_jacobian(const SpatialError& d){
    if(!bounded(d))return {Status::invalid_measurement,{}};
    if(d.segment<3>(3).norm()>=pi-1e-6)return {Status::unsupported,{}};
    SpatialCovariance g=SpatialCovariance::Identity();
    g.topLeftCorner<6,6>()=Group::leftJacobian(-d.head<6>());
    if(!g.allFinite())return {Status::numerical_failure,{}};
    return {Status::ok,g};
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

SpatialObservationQuery linearize_spatial_observation(const SpatialState& s,
        const FrameId& reference,const ResolvedMeasurement& m){
    const auto& z=m.measurement;const auto& cfg=m.config;
    if(reference.empty()||cfg.reference_frame!=reference||cfg.sensor_frame.empty()||
       cfg.id.empty()||cfg.id!=z.source.id||cfg.target!=Target::local)
        return {Status::invalid_configuration,{}};
    if(!cfg.enabled)return {Status::disabled,{}};
    if(z.ambiguous||z.start_stamp)return {Status::unsupported,{}};
    const bool pose=cfg.model=="spatial_pose_se3";
    const bool twist=cfg.model=="spatial_twist_se3";
    const bool gyro=cfg.model=="spatial_gyro_xyz";
    if(!pose&&!twist&&!gyro)return {Status::unsupported,{}};
    const int dim=gyro?3:6;
    if(z.value.size()!=static_cast<std::size_t>(pose?7:dim)||
       z.covariance.size()!=static_cast<std::size_t>(dim*dim))
        return {Status::invalid_measurement,{}};
    const Eigen::Map<const Eigen::VectorXd> values(z.value.data(),z.value.size());
    using RowMat=Eigen::Matrix<double,Eigen::Dynamic,Eigen::Dynamic,Eigen::RowMajor>;
    const Eigen::Map<const RowMat> R(z.covariance.data(),dim,dim);
    if(!valid(s)||!valid(SpatialState{m.base_from_sensor})||!bounded(values)||
       !bounded(R)||!R.isApprox(R.transpose(),1e-10))
        return {Status::invalid_measurement,{}};
    Eigen::LLT<Eigen::MatrixXd> llt(R);
    if(llt.info()!=Eigen::Success)return {Status::invalid_measurement,{}};
    SpatialLinearizedObservation out;
    out.jacobian.resize(dim,12);out.jacobian.setZero();
    const Group mount=group(m.base_from_sensor);
    if(pose){
        Transform measured;
        for(int i=0;i<3;++i)measured.translation[i]=z.value[i];
        for(int i=0;i<4;++i)measured.rotation_xyzw[i]=z.value[3+i];
        if(!valid(SpatialState{measured}))return {Status::invalid_measurement,{}};
        const Group predicted=group(s.reference_from_base)*mount;
        const Group relative=predicted.inverse()*group(measured);
        if(std::abs(relative.unit_quaternion().w())<=std::sin(.5e-6))
            return {Status::unsupported,{}};
        const SpatialTangent r=relative.log();
        // Predicted sensor right perturbation is Ad(T_base_sensor^-1) times
        // the base right perturbation. Measurement noise acts on the right.
        out.residual=r;
        out.jacobian.leftCols<6>()=Group::leftJacobianInverse(r)*mount.inverse().Adj();
        const Mat6 Jr_inv=Group::leftJacobianInverse(-r);
        out.covariance=Jr_inv*R*Jr_inv.transpose();
        out.covariance=(.5*(out.covariance+out.covariance.transpose())).eval();
    }else{
        Eigen::Vector3d vrel=Eigen::Vector3d::Zero(),wrel=Eigen::Vector3d::Zero();
        if(!cfg.rigid_mount){
            if(!m.mount_twist||m.mount_twist->stamp!=z.stamp)return {Status::missing_transform,{}};
            vrel=Eigen::Map<const Eigen::Vector3d>(m.mount_twist->linear.data());
            wrel=Eigen::Map<const Eigen::Vector3d>(m.mount_twist->angular.data());
            if(!bounded(vrel)||!bounded(wrel))return {Status::invalid_measurement,{}};
        }
        const Eigen::Matrix3d Rsb=mount.rotationMatrix().transpose();
        const Eigen::Vector3d p=mount.translation();
        const Eigen::Vector3d w=s.body_twist.tail<3>();
        if(gyro){
            out.residual=values-Rsb*(w+wrel);
            out.jacobian.block<3,3>(0,9)=Rsb;
        }else{
            SpatialTangent predicted;
            predicted.head<3>()=Rsb*(s.body_twist.head<3>()+w.cross(p)+vrel);
            predicted.tail<3>()=Rsb*(w+wrel);
            out.residual=values-predicted;
            Eigen::Matrix3d cross;
            cross<<0,-p.z(),p.y(),p.z(),0,-p.x(),-p.y(),p.x(),0;
            out.jacobian.block<3,3>(0,6)=Rsb;
            out.jacobian.block<3,3>(0,9)=-Rsb*cross;
            out.jacobian.block<3,3>(3,9)=Rsb;
        }
        out.covariance=R;
    }
    if(!out.residual.allFinite()||!out.jacobian.allFinite()||!out.covariance.allFinite()||
       Eigen::LLT<Eigen::MatrixXd>(out.covariance).info()!=Eigen::Success)
        return {Status::numerical_failure,{}};
    return {Status::ok,std::move(out)};
}
}
