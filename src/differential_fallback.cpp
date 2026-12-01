#include "odom/differential_fallback.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
namespace odom {
namespace {
long double elapsed(Stamp a,Stamp b){return static_cast<long double>(b)-a;}
bool positive(double v){return std::isfinite(v)&&v>0.;}
}
DifferentialFallbackSupervisor::DifferentialFallbackSupervisor(DifferentialFallbackOptions o):o_(o){
    if(o.max_evidence_age_ns<=0||o.max_evidence_age_ns>5000000000LL||
       o.max_availability_lag_ns<0||o.max_availability_lag_ns>o.max_evidence_age_ns||
       o.max_interwindow_gap_ns<=0||o.max_interwindow_gap_ns>o.max_evidence_age_ns||
       !o.recovery_good_windows||o.recovery_good_windows>1000||
       !positive(o.base_lateral_variance)||!std::isfinite(o.max_risk_scale)||
       o.max_risk_scale<1.||o.max_risk_scale>1000000.||
       !positive(o.base_lateral_variance*o.max_risk_scale))
        throw std::invalid_argument("invalid differential fallback options");
}
void DifferentialFallbackSupervisor::reset()noexcept{
    end_.reset();available_.reset();good_=0;usable_=false;latched_=false;risk_=1.;
}
bool DifferentialFallbackSupervisor::observe(Stamp start,Stamp end,Stamp available,
        const std::optional<DifferentialConsistency>& result){
    if(start>=end||end>available||elapsed(end,available)>o_.max_availability_lag_ns||
       (end_&&start<=*end_)||(available_&&available<=*available_))return false;
    if(result){
        const auto& d=*result;
        const double duration=static_cast<double>(elapsed(start,end)*1e-9L);
        if(!positive(d.duration_s)||std::abs(d.duration_s-duration)>1e-9||
           !std::isfinite(d.longitudinal_residual_m_s)||!std::isfinite(d.lateral_residual_m_s)||
           !std::isfinite(d.yaw_residual_rad)||!std::isfinite(d.lateral_risk_scale)||
           d.lateral_risk_scale<1.)return false;
    }
    if(end_&&elapsed(*end_,start)>o_.max_interwindow_gap_ns){good_=0;usable_=false;}
    end_=end;available_=available;
    if(!result){good_=0;usable_=false;return true;}
    usable_=true;
    risk_=std::min(o_.max_risk_scale,result->lateral_risk_scale);
    if(result->longitudinal_disagreement||result->lateral_disagreement||result->angular_disagreement){
        latched_=true;good_=0;
    }else{
        good_=std::min(o_.recovery_good_windows,good_+1);
        if(good_>=o_.recovery_good_windows)latched_=false;
    }
    return true;
}
DifferentialFallbackDecision DifferentialFallbackSupervisor::decide(Stamp now,bool wheel_fresh,bool imu_fresh,bool flow_fresh)const noexcept{
    DifferentialFallbackDecision d;d.disagreement_latched=latched_;d.good_windows=good_;
    if(flow_fresh){d.mode=DifferentialFallbackMode::physical_flow_available;return d;}
    if(!wheel_fresh){d.mode=DifferentialFallbackMode::no_wheel_support;return d;}
    if(!imu_fresh||!usable_||!available_||!end_||now<*available_||elapsed(*end_,now)>o_.max_evidence_age_ns){
        d.mode=DifferentialFallbackMode::monitor_unknown;return d;
    }
    if(latched_){d.mode=good_?DifferentialFallbackMode::recovering:DifferentialFallbackMode::inconsistent;return d;}
    if(good_<o_.recovery_good_windows){d.mode=DifferentialFallbackMode::recovering;return d;}
    d.mode=DifferentialFallbackMode::model_supported;
    d.lateral_variance=o_.base_lateral_variance*risk_;
    return d;
}
}
