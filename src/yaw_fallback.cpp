#include "odom/yaw_fallback.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace odom {
YawFallback::YawFallback(YawFallbackOptions o):o_(o){
    if(o.pair_skew_ns<=0||o.pair_skew_ns>o.physical_age_ns||
       o.physical_age_ns>500000000||o.flow_age_ns<=0||o.flow_age_ns>2000000000||
       o.max_model_duration_ns<=0||
       // explicit model-only profile (no flow ever required) may run longer than a fallback
       o.max_model_duration_ns>(o.require_flow_before_model?30000000000LL:3600000000000LL)||
       !std::isfinite(o.max_yaw_disagreement_rad_s)||o.max_yaw_disagreement_rad_s<=0.||
       !std::isfinite(o.base_lateral_variance)||o.base_lateral_variance<1e-6||
       o.base_lateral_variance>100.||!std::isfinite(o.lateral_drift_std_m_s)||o.lateral_drift_std_m_s>10.)
        throw std::invalid_argument("invalid yaw-only fallback bounds");
}
void YawFallback::reset() noexcept{
    wheel_={};gyro_={};paired_wheel_=paired_gyro_=flow_=started_=drift_started_=drift_tau_=time_started_=time_tau_=0;good_=0;
}
void YawFallback::wheel(Stamp t,double z) noexcept{observe(wheel_,t,z);}
void YawFallback::gyro(Stamp t,double z) noexcept{observe(gyro_,t,z);}
void YawFallback::flow(Stamp t) noexcept{if(t>flow_){flow_=t;started_=0;}}
void YawFallback::observe(Sample& s,Stamp t,double z) noexcept{
    if(t<=s.stamp||!std::isfinite(z))return;
    if(s.stamp&&t-s.stamp>o_.physical_age_ns)good_=0;
    s={t,z};compare();
}
void YawFallback::compare() noexcept{
    if(wheel_.stamp<=paired_wheel_||gyro_.stamp<=paired_gyro_||
       std::abs(wheel_.stamp-gyro_.stamp)>o_.pair_skew_ns)return;
    paired_wheel_=wheel_.stamp;paired_gyro_=gyro_.stamp;
    good_=std::abs(wheel_.wz-gyro_.wz)>o_.max_yaw_disagreement_rad_s?0:std::min(3u,good_+1);
}
double YawFallback::drift_std()const noexcept{
    return o_.lateral_drift_std_m_s<0.?std::sqrt(o_.base_lateral_variance):o_.lateral_drift_std_m_s;
}
double YawFallback::drift_variance_increment(Stamp now) noexcept{
    // Active only while the model supports vy in this outage (started_ set by variance()).
    if(!started_||now<started_)return 0.;
    if(drift_started_!=started_){drift_started_=started_;drift_tau_=0;}
    const Stamp tau=std::min(now-started_,o_.max_model_duration_ns);
    if(tau<=drift_tau_)return 0.;
    const double sigma=drift_std(),a=double(drift_tau_)*1e-9,b=double(tau)*1e-9;
    drift_tau_=tau;
    return sigma*sigma*(b*b-a*a);
}
double YawFallback::drift_time_increment(Stamp now,bool* new_interval) noexcept{
    if(new_interval)*new_interval=false;
    if(!started_||now<started_)return 0.;
    if(time_started_!=started_){time_started_=started_;time_tau_=0;if(new_interval)*new_interval=true;}
    const Stamp tau=std::min(now-started_,o_.max_model_duration_ns);
    if(tau<=time_tau_)return 0.;
    const double dt=double(tau-time_tau_)*1e-9;time_tau_=tau;return dt;
}
std::optional<double> YawFallback::variance(Stamp now) noexcept{
    const auto fresh=[now](Stamp t,Stamp age){return t>0&&now>=t&&now-t<=age;};
    if(flow_>now||wheel_.stamp>now||gyro_.stamp>now||fresh(flow_,o_.flow_age_ns))return {};
    if(o_.require_flow_before_model&&!flow_)return {}; // not armed: no physical vy seen yet
    if(!fresh(paired_wheel_,o_.physical_age_ns)||!fresh(paired_gyro_,o_.physical_age_ns)){
        good_=0;return {};
    }
    if(good_<3)return {};
    if(!started_)started_=now;
    if(now<started_||now-started_>=o_.max_model_duration_ns)return {};
    const double elapsed=double(now-started_)/double(o_.max_model_duration_ns);
    const double turn=std::min(1.,std::max(std::abs(wheel_.wz),std::abs(gyro_.wz)));
    return o_.base_lateral_variance*(1.+3.*elapsed+2.*turn);
}
}
