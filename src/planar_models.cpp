#include "odom/planar_estimator.hpp"
#include <Eigen/Geometry>
#include <cmath>
namespace odom {
namespace {
enum class Kind {wheel,wheel_speed,twist,dynamic_twist,gyro_z,gyro_xyz,flow,heading,lateral_constraint,position,landmark,range,bearing};
std::optional<ObservationPrediction> evaluate(Kind kind,const ResolvedMeasurement& m,const PlanarState& x) {
    if(m.measurement.start_stamp||m.config.rigid_mount==(kind==Kind::dynamic_twist))return std::nullopt;
    if(kind==Kind::dynamic_twist&&(!m.mount_twist||m.mount_twist->stamp!=m.measurement.stamp))return std::nullopt;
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
    if(kind==Kind::position||kind==Kind::landmark||kind==Kind::range||kind==Kind::bearing){
        const Eigen::Rotation2Dd rot(x(2));
        const Eigen::Matrix2d R=rot.toRotationMatrix();
        const Eigen::Vector2d offset=R*r.head<2>();
        const Eigen::Vector2d offset_derivative(-offset.y(),offset.x());
        const Eigen::Vector2d sensor=x.head<2>()+offset;
        Eigen::Matrix<double,2,6> J=Eigen::Matrix<double,2,6>::Zero();
        J.leftCols<2>().setIdentity();J.col(2)=offset_derivative;
        if(kind==Kind::position){o.value=sensor;o.jacobian=J;return o;}
        if(!m.config.fixed_anchor)return std::nullopt;
        const auto& anchor=*m.config.fixed_anchor;
        const Eigen::Vector2d delta=Eigen::Vector2d(anchor.position[0],anchor.position[1])-sensor;
        const double dz=anchor.position[2]-r.z();
        if(kind==Kind::range){
            const double distance=std::hypot(delta.norm(),dz);
            if(!std::isfinite(distance)||distance<1e-6||m.measurement.value.size()!=1||m.measurement.value[0]<=0.)return std::nullopt;
            o.value=Eigen::VectorXd::Constant(1,distance);
            o.jacobian=-(delta.transpose()*J)/distance;
            return o;
        }
        // These are planar horizontal sensor coordinates, not a projection
        // of raw tilted camera pixels or a general SE(3) marker pose.
        if((b.col(2)-Eigen::Vector3d::UnitZ()).norm()>1e-6)return std::nullopt;
        const double sensor_yaw=x(2)+std::atan2(b(1,0),b(0,0));
        if(kind==Kind::bearing){
            const double d2=delta.squaredNorm();
            if(!std::isfinite(d2)||d2<1e-12)return std::nullopt;
            o.value=Eigen::VectorXd::Constant(1,std::atan2(delta.y(),delta.x())-sensor_yaw);
            const Eigen::RowVector2d grad(-delta.y()/d2,delta.x()/d2);
            o.jacobian=-grad*J;o.jacobian(0,2)-=1.;
            return o;
        }
        const Eigen::Matrix2d S=Eigen::Rotation2Dd(-sensor_yaw).toRotationMatrix();
        const Eigen::Vector2d relative=S*delta;
        o.value=Eigen::Vector3d(relative.x(),relative.y(),anchor.yaw-sensor_yaw);
        o.jacobian=Eigen::MatrixXd::Zero(3,6);
        o.jacobian.topRows(2)=-S*J;
        o.jacobian(0,2)+=relative.y();o.jacobian(1,2)-=relative.x();
        o.jacobian(2,2)=-1.;
        return o;
    }
    switch(kind) {
    case Kind::position:case Kind::landmark:case Kind::range:case Kind::bearing:return std::nullopt;
    case Kind::wheel_speed:o.jacobian=v.row(0);break;
    case Kind::wheel:
        o.jacobian.resize(2,6);o.jacobian.row(0)=v.row(0);o.jacobian.row(1)=w.row(2);break;
    case Kind::dynamic_twist:case Kind::twist:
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
    if(kind==Kind::dynamic_twist){
        const auto& mt=*m.mount_twist;
        const Eigen::Vector3d linear(mt.linear[0],mt.linear[1],mt.linear[2]),angular(mt.angular[0],mt.angular[1],mt.angular[2]);
        if(!linear.allFinite()||!angular.allFinite())return std::nullopt;
        o.value.head<2>()+=(a*linear).head<2>();
        o.value(2)+=(a*angular).z();
    }
    return o;
}
}
bool valid_planar_model(const PlanarModel& model,const std::string& layout){
    const auto& d=model.descriptor;
    return valid_descriptor(d)&&d.state_layout==layout&&bool(model.predict)&&
        (d.payload_dimension==d.residual_dimension||bool(model.residual));
}
std::optional<LinearizedObservation> linearize_observation(
        const PlanarModel& model,const ResolvedMeasurement& m,const PlanarState& x,const std::string& layout){
    const auto& d=model.descriptor;
    if(!valid_planar_model(model,layout)||!matches_descriptor(m.measurement,d)||!x.allFinite())return std::nullopt;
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
    add("wheel_linear_speed",Kind::wheel_speed,{C::velocity_x});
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
    add("dynamic_twist_se2",Kind::dynamic_twist,{C::velocity_x,C::velocity_y,C::angular_z});
    r.at("dynamic_twist_se2").descriptor.requires_mount_twist=true;
    r.at("dynamic_twist_se2").descriptor.direct_component_payload=false;
    add("ahrs_yaw",Kind::heading,{C::heading},{0},ObservationFrame::aligned_reference);
    add("absolute_position_xy",Kind::position,{C::position_x,C::position_y},{},ObservationFrame::aligned_reference);
    add("landmark_pose_se2",Kind::landmark,{C::landmark_x,C::landmark_y,C::landmark_yaw},{2});
    add("anchor_range",Kind::range,{C::range});
    add("anchor_bearing",Kind::bearing,{C::bearing},{0});
    // Different anchor geometries must not be compared as identical raw components.
    for(const auto* id:{"absolute_position_xy","landmark_pose_se2","anchor_range","anchor_bearing"})
        r.at(id).descriptor.direct_component_payload=false;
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
