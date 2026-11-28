#include "odom/planar_estimator.hpp"
#include <Eigen/Geometry>
#include <cmath>
namespace odom {
namespace {
enum class Kind {wheel,twist,gyro_z,gyro_xyz,flow,heading};
std::optional<LinearizedObservation> evaluate(Kind kind,const ResolvedMeasurement& m,const PlanarState& x) {
    if(m.measurement.start_stamp || !m.config.rigid_mount) return std::nullopt;
    const auto& t=m.base_from_sensor;
    Eigen::Quaterniond q(t.rotation_xyzw[3],t.rotation_xyzw[0],t.rotation_xyzw[1],t.rotation_xyzw[2]);
    if(!q.coeffs().allFinite() || std::abs(q.norm()-1.)>1e-6) return std::nullopt;
    const Eigen::Matrix3d b=q.normalized().toRotationMatrix(), a=b.transpose();
    const Eigen::Vector3d r(t.translation[0],t.translation[1],t.translation[2]);
    if(!r.allFinite()) return std::nullopt;
    Eigen::Matrix<double,3,6> v=Eigen::Matrix<double,3,6>::Zero();
    v(0,3)=1.;v(1,4)=1.;v(0,5)=-r.y();v(1,5)=r.x();
    v=(a*v).eval();
    Eigen::Matrix<double,3,6> w=Eigen::Matrix<double,3,6>::Zero();
    w.col(5)=a.col(2);
    LinearizedObservation o;
    switch(kind) {
    case Kind::wheel:
        o.jacobian.resize(2,6);o.jacobian.row(0)=v.row(0);o.jacobian.row(1)=w.row(2);break;
    case Kind::twist:
        o.jacobian.resize(3,6);o.jacobian.topRows(2)=v.topRows(2);o.jacobian.row(2)=w.row(2);break;
    case Kind::gyro_z:o.jacobian=w.row(2);break;
    case Kind::gyro_xyz:o.jacobian=w;break;
    case Kind::flow:o.jacobian=v.topRows(2);break;
    case Kind::heading:
        if(m.measurement.value.size()!=1 || b.col(0).head<2>().norm()<1e-6) return std::nullopt;
        o.periodic_rows={0};
        o.jacobian=Eigen::MatrixXd::Zero(1,6);o.jacobian(0,2)=1.;
        o.residual=Eigen::VectorXd::Constant(1,std::remainder(m.measurement.value[0]-x(2)-
            std::atan2(b(1,0),b(0,0)),2.*std::acos(-1.)));
        return o;
    }
    if(static_cast<std::size_t>(o.jacobian.rows())!=m.measurement.value.size()) return std::nullopt;
    o.residual=Eigen::Map<const Eigen::VectorXd>(m.measurement.value.data(),o.jacobian.rows())-o.jacobian*x;
    return o;
}
}
PlanarModelRegistry default_planar_models() {
    PlanarModelRegistry r;
    auto add=[&](const char* name,Kind k){r.emplace(name,[k](const ResolvedMeasurement& m,const PlanarState& x){return evaluate(k,m,x);});};
    add("wheel_twist",Kind::wheel);add("wheel_planar_twist",Kind::twist);
    add("gyro_z",Kind::gyro_z);add("gyro_xyz",Kind::gyro_xyz);
    add("flow_xy",Kind::flow);add("ahrs_yaw",Kind::heading);
    return r;
}
}
