#include "odom/planar_estimator.hpp"
#include <Eigen/Geometry>
#include <cmath>
namespace odom {
namespace {
enum class Kind {wheel,twist,gyro_z,gyro_xyz,flow,heading,lateral_constraint};
std::optional<ObservationPrediction> evaluate(Kind kind,const ResolvedMeasurement& m,const PlanarState& x) {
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
    ObservationPrediction o;
    switch(kind) {
    case Kind::wheel:
        o.jacobian.resize(2,6);o.jacobian.row(0)=v.row(0);o.jacobian.row(1)=w.row(2);break;
    case Kind::twist:
        o.jacobian.resize(3,6);o.jacobian.topRows(2)=v.topRows(2);o.jacobian.row(2)=w.row(2);break;
    case Kind::gyro_z:o.jacobian=w.row(2);break;
    case Kind::gyro_xyz:o.jacobian=w;break;
    case Kind::flow:o.jacobian=v.topRows(2);break;
    case Kind::lateral_constraint:o.jacobian=v.row(1);break;
    case Kind::heading:
        if(m.measurement.value.size()!=1 || b.col(0).head<2>().norm()<1e-6) return std::nullopt;
        o.jacobian=Eigen::MatrixXd::Zero(1,6);o.jacobian(0,2)=1.;
        o.value=Eigen::VectorXd::Constant(1,x(2)+std::atan2(b(1,0),b(0,0)));
        return o;
    }
    if(static_cast<std::size_t>(o.jacobian.rows())!=m.measurement.value.size()) return std::nullopt;
    o.value=o.jacobian*x;
    return o;
}
}
bool valid_planar_model(const PlanarModel& model){
    const auto& d=model.descriptor;
    return valid_descriptor(d)&&d.state_layout==planar_state_layout&&bool(model.predict)&&
        (d.payload_dimension==d.residual_dimension||bool(model.residual));
}
std::optional<LinearizedObservation> linearize_observation(
        const PlanarModel& model,const ResolvedMeasurement& m,const PlanarState& x){
    const auto& d=model.descriptor;
    if(!valid_planar_model(model)||!matches_descriptor(m.measurement,d)||!x.allFinite())return std::nullopt;
    auto pred=model.predict(m,x);
    if(!pred||pred->value.size()!=Eigen::Index(d.payload_dimension)||
       pred->jacobian.rows()!=Eigen::Index(d.residual_dimension)||pred->jacobian.cols()!=6||
       !pred->value.allFinite()||!pred->jacobian.allFinite())return std::nullopt;
    Eigen::VectorXd residual;
    if(model.residual){
        auto r=model.residual(m.measurement,pred->value);if(!r)return std::nullopt;residual=std::move(*r);
    }else{
        residual=Eigen::Map<const Eigen::VectorXd>(m.measurement.value.data(),Eigen::Index(d.payload_dimension))-pred->value;
    }
    if(residual.size()!=Eigen::Index(d.residual_dimension)||!residual.allFinite())return std::nullopt;
    for(auto row:d.periodic_rows)residual(row)=std::remainder(residual(row),2.*std::acos(-1.));
    return LinearizedObservation{std::move(residual),std::move(pred->jacobian),d.periodic_rows};
}
PlanarModelRegistry default_planar_models() {
    PlanarModelRegistry r;
    using C=ObservationComponent;
    auto add=[&](const char* name,Kind k,std::vector<C> components,
                 std::vector<std::size_t> periodic={},ObservationFrame frame=ObservationFrame::sensor){
        const auto n=components.size();
        MeasurementDescriptor d{n,n,std::move(periodic),frame,ObservationTime::instantaneous,std::move(components),planar_state_layout};
        d.direct_component_payload=true;
        r.emplace(name,PlanarModel{std::move(d),[k](const ResolvedMeasurement& m,const PlanarState& x){return evaluate(k,m,x);},{}});
    };
    add("wheel_twist",Kind::wheel,{C::velocity_x,C::angular_z});
    add("wheel_planar_twist",Kind::twist,{C::velocity_x,C::velocity_y,C::angular_z});
    add("gyro_z",Kind::gyro_z,{C::angular_z});
    add("gyro_xyz",Kind::gyro_xyz,{C::angular_x,C::angular_y,C::angular_z});
    add("flow_xy",Kind::flow,{C::velocity_x,C::velocity_y});
    add("floor_flow_xy",Kind::flow,{C::velocity_x,C::velocity_y});
    // Same physical model, explicit producer-facing identifiers; all three
    // quantities must actually be measured in metric sensor coordinates.
    for(const auto* id:{"metric_twist_se2","camera_twist_se2","vio_twist_se2","lidar_twist_se2"})
        add(id,Kind::twist,{C::velocity_x,C::velocity_y,C::angular_z});
    add("ahrs_yaw",Kind::heading,{C::heading},{0},ObservationFrame::aligned_reference);
    // Opt-in source at the axle/control frame: finite variance, never a hard zero.
    add("nonholonomic_lateral",Kind::lateral_constraint,{C::velocity_y});
    auto& constraint=r.at("nonholonomic_lateral");
    constraint.descriptor.pseudo_observation=true;constraint.descriptor.direct_component_payload=false;
    constraint.residual=[](const Measurement& m,const Eigen::VectorXd& prediction)->std::optional<Eigen::VectorXd>{
        if(m.value.size()!=1||m.value[0]!=0.)return std::nullopt;
        return Eigen::VectorXd(-prediction);
    };
    return r;
}
}
