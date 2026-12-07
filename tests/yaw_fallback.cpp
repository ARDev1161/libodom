#include "odom/yaw_fallback.hpp"
#include <cstdlib>

void check(bool pass){if(!pass)std::abort();}
int main(){
    using namespace odom;
    constexpr Stamp ms=1000000;
    YawFallbackOptions o;o.max_model_duration_ns=200*ms;
    YawFallback f(o);
    const auto pair=[&](Stamp t,double wz=.1,double gyro=.1){
        f.wheel(t*ms,wz);f.gyro((t+2)*ms,gyro);
    };
    f.flow(100*ms);
    pair(560);pair(580);pair(600);
    check(!f.variance(600*ms)); // no future evidence
    const auto first=f.variance(602*ms);
    check(first&&*first>o.base_lateral_variance);
    pair(620,.1,.5);
    check(!f.variance(622*ms)); // veto after one inconsistent pair
    pair(640);pair(660);
    check(!f.variance(662*ms));
    f.gyro(680*ms,.1); // cannot reuse wheel at 660
    check(!f.variance(680*ms));
    f.wheel(681*ms,.1);
    const auto later=f.variance(681*ms);
    check(later&&*later>*first);
    pair(800);
    check(!f.variance(802*ms)); // bounded outage, even with both sensors
    f.flow(803*ms);
    check(!f.variance(804*ms));
    pair(1280);pair(1300);pair(1320);
    check(f.variance(1322*ms).has_value()); // a new outage after restored flow
    check(!f.variance(1500*ms)); // stale physical evidence
    f.reset();
    check(!f.variance(1600*ms));
    pair(1600);pair(1620);pair(1640);
    check(f.variance(1642*ms).has_value()); // wheel+gyro-only startup
    f.reset();
    f.wheel(1700*ms,.1);f.gyro(1750*ms,.1); // skew outside budget
    pair(1760);pair(1780);
    check(!f.variance(1782*ms));
}
