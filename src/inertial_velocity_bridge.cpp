#include "odom/inertial_velocity_bridge.hpp"
#include <cmath>
#include <stdexcept>
namespace odom {
namespace {
bool positive(double x){return std::isfinite(x)&&x>0.;}
bool finite(const AxleImuSample& x){return std::isfinite(x.ax)&&std::isfinite(x.ay)&&std::isfinite(x.wz);}
long double ns(Stamp a,Stamp b){return static_cast<long double>(b)-a;}
Eigen::Vector2d rotate(double yaw,const Eigen::Vector2d& x){
    double c=std::cos(yaw),s=std::sin(yaw);
    return {c*x.x()-s*x.y(),s*x.x()+c*x.y()};
}
}
InertialVelocityBridge::InertialVelocityBridge(InertialVelocityBridgeOptions o):o_(o){
    if(o.max_horizon_ns<=0||o.max_horizon_ns>10000000000LL||
       o.max_imu_gap_ns<=0||o.max_imu_gap_ns>o.max_horizon_ns||
       !positive(o.acceleration_error_m_s2)||!positive(o.yaw_rate_error_rad_s)||
       !positive(o.max_velocity_error_m_s))throw std::invalid_argument("invalid velocity bridge options");
}
void InertialVelocityBridge::clear() noexcept{
    anchor_.reset();last_.reset();v_.setZero();yaw_=error_=0.;usable_=false;
}
bool InertialVelocityBridge::reset(const VelocityBridgeAnchor& a,const AxleImuSample& x){
    clear();
    if(a.stamp!=x.stamp||!finite(x)||!a.body_velocity.allFinite()||
       !positive(a.velocity_error_m_s)||a.velocity_error_m_s>=o_.max_velocity_error_m_s)return false;
    anchor_=a;last_=x;v_=a.body_velocity;error_=a.velocity_error_m_s;usable_=true;
    return true;
}
bool InertialVelocityBridge::advance(const AxleImuSample& x){
    if(!usable_||!anchor_||!last_)return false;
    const auto gap=ns(last_->stamp,x.stamp),age=ns(anchor_->stamp,x.stamp);
    if(!finite(x)||gap<=0||gap>o_.max_imu_gap_ns||age>o_.max_horizon_ns){usable_=false;return false;}
    const double dt=static_cast<double>(gap*1e-9L),t=static_cast<double>(age*1e-9L);
    const double next=yaw_+.5*dt*(last_->wz+x.wz);
    const Eigen::Vector2d a(last_->ax,last_->ay),b(x.ax,x.ay);
    // Integrate in the INITIAL axle frame, not rotating body axes.
    const Eigen::Vector2d v=v_+.5*dt*(rotate(yaw_,a)+rotate(next,b));
    // Sum uncertainty budgets linearly to avoid assuming independent errors.
    // 2*sin(|yaw error|/2) <= min(2, |yaw error|).
    const double angle=std::min(2.,o_.yaw_rate_error_rad_s*t);
    const double error=error_+dt*(o_.acceleration_error_m_s2+
        angle*.5*(a.norm()+b.norm()));
    const double body_error=error+angle*v.norm();
    if(!v.allFinite()||!std::isfinite(next)||!std::isfinite(body_error)||
       body_error>o_.max_velocity_error_m_s){usable_=false;return false;}
    last_=x;v_=v;yaw_=next;error_=error;
    return true;
}
std::optional<VelocityBridgePrediction> InertialVelocityBridge::prediction()const noexcept{
    if(!anchor_||!last_)return {};
    const double t=static_cast<double>(ns(anchor_->stamp,last_->stamp)*1e-9L);
    const double angle=std::min(2.,o_.yaw_rate_error_rad_s*t);
    return VelocityBridgePrediction{last_->stamp,anchor_->stamp,rotate(-yaw_,v_),yaw_,
        error_+angle*v_.norm(),usable_};
}
}
