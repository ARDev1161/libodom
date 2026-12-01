#include "odom/differential_consistency.hpp"
#include <algorithm>
#include <cmath>
namespace odom {
namespace {
bool positive(double x){return std::isfinite(x)&&x>0.;}
double seconds(Stamp a,Stamp b){return static_cast<double>((static_cast<long double>(b)-a)*1e-9L);}
template<class T> bool valid_stamps(const std::vector<T>& x,Stamp gap){
    if(x.size()<2||x.size()>512||gap<=0)return false;
    for(std::size_t i=1;i<x.size();++i){
        const long double dt=static_cast<long double>(x[i].stamp)-x[i-1].stamp;
        if(dt<=0||dt>gap)return false;
    }
    return true;
}
Eigen::Vector2d rotate(double yaw,const Eigen::Vector2d& a){
    const auto c=std::cos(yaw),s=std::sin(yaw);
    return {c*a.x()-s*a.y(),s*a.x()+c*a.y()};
}
}
std::optional<Eigen::Vector3d> axle_linear_acceleration(
    const Eigen::Vector3d& f,const Eigen::Vector3d& w,const Eigen::Vector3d& alpha,
    const Eigen::Vector3d& r,const Eigen::Quaterniond& q,double gravity){
    if(!f.allFinite()||!w.allFinite()||!alpha.allFinite()||!r.allFinite()||
       !q.coeffs().allFinite()||std::abs(q.norm()-1.)>1e-6||!positive(gravity))return {};
    const Eigen::Vector3d g=q.conjugate()*Eigen::Vector3d(0.,0.,-gravity);
    const Eigen::Vector3d a=f+g-alpha.cross(r)-w.cross(w.cross(r));
    if(!a.allFinite())return {};
    return a;
}
std::optional<DifferentialConsistency> differential_consistency(
    const std::vector<WheelKinematicSample>& wheel,const std::vector<AxleImuSample>& imu,
    const DifferentialConsistencyOptions& o){
    if(o.min_interval_ns<=0||o.max_interval_ns<o.min_interval_ns||o.max_interval_ns>1000000000LL||
       !positive(o.longitudinal_tolerance_m_s)||!positive(o.lateral_tolerance_m_s)||
       !positive(o.yaw_tolerance_rad)||!positive(o.acceleration_scale_m_s2)||
       !positive(o.turn_scale_rad_s)||!positive(o.angular_accel_scale_rad_s2)||
       !std::isfinite(o.max_risk_scale)||o.max_risk_scale<1.||o.max_risk_scale>1000000.||
       !valid_stamps(wheel,o.max_wheel_gap_ns)||!valid_stamps(imu,o.max_imu_gap_ns)||
       wheel.front().stamp!=imu.front().stamp||wheel.back().stamp!=imu.back().stamp)return {};
    const long double span=static_cast<long double>(wheel.back().stamp)-wheel.front().stamp;
    if(span<o.min_interval_ns||span>o.max_interval_ns)return {};
    for(const auto& s:wheel)if(!std::isfinite(s.vx)||!std::isfinite(s.wz))return {};
    for(const auto& s:imu)if(!std::isfinite(s.ax)||!std::isfinite(s.ay)||!std::isfinite(s.wz))return {};
    DifferentialConsistency d;d.duration_s=seconds(wheel.front().stamp,wheel.back().stamp);
    double yaw_wheel=0.,yaw_imu=0.;
    for(std::size_t i=1;i<wheel.size();++i){
        const auto& a=wheel[i-1];const auto& b=wheel[i];const double dt=seconds(a.stamp,b.stamp);
        yaw_wheel+=.5*dt*(a.wz+b.wz);
        d.max_wheel_accel_m_s2=std::max(d.max_wheel_accel_m_s2,std::abs(b.vx-a.vx)/dt);
        d.max_wheel_angular_accel_rad_s2=std::max(d.max_wheel_angular_accel_rad_s2,std::abs(b.wz-a.wz)/dt);
        d.max_wheel_turn_rad_s=std::max({d.max_wheel_turn_rad_s,std::abs(a.wz),std::abs(b.wz)});
    }
    Eigen::Vector2d dv=Eigen::Vector2d::Zero();
    for(std::size_t i=1;i<imu.size();++i){
        const auto& a=imu[i-1];const auto& b=imu[i];const double dt=seconds(a.stamp,b.stamp);
        const double next=yaw_imu+.5*dt*(a.wz+b.wz);
        dv+=.5*dt*(rotate(yaw_imu,{a.ax,a.ay})+rotate(next,{b.ax,b.ay}));
        yaw_imu=next;
    }
    // Compare velocity change in the INITIAL axle frame, accounting for turn.
    // Use gyro yaw on both sides for the linear residual: a pure wheel-yaw
    // discrepancy is separately reported, not counted as two independent votes.
    const Eigen::Vector2d expected=rotate(yaw_imu,{wheel.back().vx,0.})-
        Eigen::Vector2d(wheel.front().vx,0.);
    const Eigen::Vector2d error=expected-dv;
    d.longitudinal_residual_m_s=error.x();d.lateral_residual_m_s=error.y();
    d.yaw_residual_rad=yaw_wheel-yaw_imu;
    if(!error.allFinite()||!std::isfinite(d.yaw_residual_rad)||
       !std::isfinite(d.max_wheel_accel_m_s2)||!std::isfinite(d.max_wheel_angular_accel_rad_s2))return {};
    d.longitudinal_disagreement=std::abs(error.x())>o.longitudinal_tolerance_m_s;
    d.lateral_disagreement=std::abs(error.y())>o.lateral_tolerance_m_s;
    d.angular_disagreement=std::abs(d.yaw_residual_rad)>o.yaw_tolerance_rad;
    // Risk derives from maneuver intensity alone, not residual magnitude:
    // a two-source contradiction cannot justify blaming one of them.
    const double acc=d.max_wheel_accel_m_s2/o.acceleration_scale_m_s2;
    const double turn=d.max_wheel_turn_rad_s/o.turn_scale_rad_s;
    const double angular=d.max_wheel_angular_accel_rad_s2/o.angular_accel_scale_rad_s2;
    auto bound=[&](double a){return std::min(o.max_risk_scale,1.+a);};
    d.longitudinal_risk_scale=bound(acc*acc);
    d.angular_risk_scale=bound(turn*turn+angular*angular);
    d.lateral_risk_scale=bound(acc*acc+turn*turn+angular*angular);
    return d;
}
}
