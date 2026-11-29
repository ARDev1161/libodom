#include "odom/spatial_observation.hpp"
#include <Eigen/Geometry>
#include <Eigen/Cholesky>
#include <cmath>
#include <stdexcept>
using namespace odom;
void check(bool b){if(!b)throw std::runtime_error("spatial observation contract");}
void covariance(ResolvedMeasurement& m,int n){
    m.measurement.covariance.assign(n*n,0);
    for(int i=0;i<n;++i)m.measurement.covariance[i*n+i]=.01*(i+1);
}
void finite_difference(const SpatialState& s,const ResolvedMeasurement& m){
    const auto h=linearize_spatial_observation(s,"odom",m);
    check(h.status==Status::ok&&h.observation.has_value());
    constexpr double eps=1e-6;
    for(int i=0;i<12;++i){
        SpatialError d=SpatialError::Zero();d[i]=eps;
        auto a=spatial_boxplus(s,d),b=spatial_boxplus(s,-d);
        check(a.status==Status::ok&&b.status==Status::ok);
        const auto pa=linearize_spatial_observation(*a.state,"odom",m);
        const auto pb=linearize_spatial_observation(*b.state,"odom",m);
        check(pa.status==Status::ok&&pb.status==Status::ok);
        check(((pb.observation->residual-pa.observation->residual)/(2*eps)-
            h.observation->jacobian.col(i)).norm()<2e-6);
    }
}
int main(){
    SpatialState s;s.body_twist<<1,2,3,.2,.4,.5;
    ResolvedMeasurement m;
    m.config.id="sensor";m.config.model="spatial_twist_se3";
    m.config.sensor_frame="sensor";m.config.reference_frame="odom";
    m.measurement.source={"sensor",1};m.measurement.stamp=100;
    m.base_from_sensor.translation={2,0,0};
    m.measurement.value={1,3,2.2,.2,.4,.5};covariance(m,6);
    auto x=linearize_spatial_observation(s,"odom",m);
    check(x.status==Status::ok&&x.observation->residual.norm()<1e-12);
    finite_difference(s,m);
    m.config.rigid_mount=false;
    check(linearize_spatial_observation(s,"odom",m).status==Status::missing_transform);
    m.mount_twist=MountTwist{100,{.1,0,0},{0,.2,0}};
    m.measurement.value={1.1,3,2.2,.2,.6,.5};
    x=linearize_spatial_observation(s,"odom",m);
    check(x.status==Status::ok&&x.observation->residual.norm()<1e-12);
    finite_difference(s,m);
    m.config.model="spatial_gyro_xyz";m.measurement.value={.2,.6,.5};covariance(m,3);
    x=linearize_spatial_observation(s,"odom",m);
    check(x.status==Status::ok&&x.observation->residual.norm()<1e-12);
    finite_difference(s,m);
    m.config.rigid_mount=true;m.mount_twist.reset();
    // Nontrivial base and mount rotations, nonzero residual, full pose Jacobian.
    Eigen::Quaterniond q(Eigen::AngleAxisd(.4,Eigen::Vector3d(1,2,3).normalized()));
    Eigen::Map<Eigen::Vector4d>(s.reference_from_base.rotation_xyzw.data())=q.coeffs();
    s.reference_from_base.translation={1,-1,.3};
    Eigen::Quaterniond qm(Eigen::AngleAxisd(.2,Eigen::Vector3d::UnitY()));
    Eigen::Map<Eigen::Vector4d>(m.base_from_sensor.rotation_xyzw.data())=qm.coeffs();
    const Eigen::Vector3d predicted=Eigen::Vector3d(1,-1,.3)+q*Eigen::Vector3d(2,0,0);
    const Eigen::Quaterniond qp=q*qm;
    m.config.model="spatial_pose_se3";covariance(m,6);
    m.measurement.value={predicted.x(),predicted.y(),predicted.z(),qp.x(),qp.y(),qp.z(),qp.w()};
    x=linearize_spatial_observation(s,"odom",m);
    check(x.status==Status::ok&&x.observation->residual.norm()<1e-12);
    check(std::abs(x.observation->covariance(0,0)-.01)<1e-12);
    m.measurement.value[1]+=.4;
    const Eigen::Quaterniond qz=qp*Eigen::Quaterniond(Eigen::AngleAxisd(.3,Eigen::Vector3d::UnitZ()));
    for(int i=0;i<4;++i)m.measurement.value[3+i]=qz.coeffs()[i];
    finite_difference(s,m);
    x=linearize_spatial_observation(s,"odom",m);
    check(x.status==Status::ok&&x.observation->residual.norm()>.1);
    check(Eigen::LLT<Eigen::MatrixXd>(x.observation->covariance).info()==Eigen::Success);
    for(int i=3;i<7;++i)m.measurement.value[i]*=-1;
    auto y=linearize_spatial_observation(s,"odom",m);
    check(y.status==Status::ok&&y.observation->residual.isApprox(x.observation->residual,1e-10));
    m.measurement.covariance[0]=-1;
    check(linearize_spatial_observation(s,"odom",m).status==Status::invalid_measurement);
    check(linearize_spatial_observation(s,"map",m).status==Status::invalid_configuration);
}
