#include "odom/adaptive_noise.hpp"
#include <algorithm>
#include <cmath>
namespace odom {
namespace {
bool thresholds(const NoiseThresholds& t){
    return std::isfinite(t.good)&&std::isfinite(t.bad)&&
        (t.higher_is_worse?t.good<t.bad:t.good>t.bad);
}
}
bool valid_adaptive_noise(const SourceConfig& c){
    if(!c.adaptive_noise)return true;
    const auto& p=*c.adaptive_noise;
    if(!std::isfinite(p.max_scale)||p.max_scale<1.||p.max_scale>1000000.||
       !std::isfinite(p.increase_factor)||p.increase_factor<=1.||
       !std::isfinite(p.decrease_factor)||p.decrease_factor<=1.||
       !p.bad_after||p.bad_after>10000||!p.good_after||p.good_after>10000||
       (!p.intrinsic&&!p.baseline_nis))return false;
    if(p.baseline_nis&&(!thresholds(*p.baseline_nis)||!p.baseline_nis->higher_is_worse||p.baseline_nis->good<0.))return false;
    if(p.intrinsic){
        if(!c.health_policy||!p.intrinsic->not_accounted_in_covariance||!thresholds(p.intrinsic->thresholds))return false;
        const auto& schemas=c.health_policy->schemas;
        auto i=std::find_if(schemas.begin(),schemas.end(),[&](const auto& s){return s.metric==p.intrinsic->metric;});
        if(i==schemas.end()||(i->type!=EvidenceType::scalar&&i->type!=EvidenceType::integer))return false;
    }
    return true;
}
NoiseSignal classify_noise(double value,const NoiseThresholds& t)noexcept{
    if(!std::isfinite(value))return NoiseSignal::neutral;
    if(t.higher_is_worse){
        if(value>=t.bad)return NoiseSignal::bad;
        if(value<=t.good)return NoiseSignal::good;
    }else{
        if(value<=t.bad)return NoiseSignal::bad;
        if(value>=t.good)return NoiseSignal::good;
    }
    return NoiseSignal::neutral;
}
void adapt_noise(SourceDiagnostics& d,const AdaptiveNoisePolicy& p,NoiseSignal signal)noexcept{
    d.noise_signal=signal;
    if(signal==NoiseSignal::bad){
        d.noise_good_streak=0;
        if(++d.noise_bad_streak>=p.bad_after){
            d.adaptive_noise_scale=std::min(p.max_scale,d.adaptive_noise_scale*p.increase_factor);
            d.noise_bad_streak=0;
        }
    }else if(signal==NoiseSignal::good){
        d.noise_bad_streak=0;
        if(++d.noise_good_streak>=p.good_after){
            d.adaptive_noise_scale=std::max(1.,d.adaptive_noise_scale/p.decrease_factor);
            d.noise_good_streak=0;
        }
    }else d.noise_bad_streak=d.noise_good_streak=0;
}
}
