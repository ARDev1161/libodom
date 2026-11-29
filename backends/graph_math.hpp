#pragma once
#include "odom/planar_estimator.hpp"
#include <Eigen/Geometry>
#include <cmath>
namespace odom::graph_math {
inline constexpr double pi=3.14159265358979323846;
struct RelativePrediction {
    Eigen::Vector3d value;
    Eigen::Matrix<double,3,6> first,second;
};
inline RelativePrediction relative_prediction(const PlanarState& a,const PlanarState& b){
    RelativePrediction out;
    const Eigen::Matrix2d R=Eigen::Rotation2Dd(-a(2)).toRotationMatrix();
    const Eigen::Vector2d delta=R*(b.head<2>()-a.head<2>());
    out.value<<delta,b(2)-a(2);
    out.first.setZero();out.second.setZero();
    out.first.block<2,2>(0,0)=-R;out.second.block<2,2>(0,0)=R;
    out.first(0,2)=delta.y();out.first(1,2)=-delta.x();
    out.first(2,2)=-1.;out.second(2,2)=1.;
    return out;
}
inline bool valid_state(const PlanarState& x){return x.allFinite()&&x.cwiseAbs().maxCoeff()<1e10;}
inline bool motion_error(const IMotionModel& motion,double dt,const PlanarState& a,const PlanarState& b,
                         PlanarState& error,PlanarCovariance& first){
    if(!valid_state(a)||!valid_state(b))return false;
    auto m=motion.transition(a,dt);
    if(!valid_state(m.state)||!m.jacobian.allFinite()||
       std::abs(m.state(2)-a(2))>=pi||std::abs(b(2)-m.state(2))>=pi)return false;
    error=b-m.state;first=-m.jacobian;return error.allFinite();
}
}
