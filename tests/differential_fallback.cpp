#include "odom/differential_fallback.hpp"
#include <cmath>
#include <limits>
#include <stdexcept>
using namespace odom;
void check(bool x){if(!x)throw std::runtime_error("differential fallback");}
int main(){
    DifferentialFallbackSupervisor s;
    const Stamp step=220000000,span=200000000;
    DifferentialConsistency good;good.duration_s=.2;good.lateral_risk_scale=4.;
    auto bad=good;bad.angular_disagreement=true;
    auto vote=[&](int i,const std::optional<DifferentialConsistency>& v){
        Stamp start=i*step;return s.observe(start,start+span,start+span+1000000,v);
    };
    auto decide=[&](int i,bool wheel=true,bool imu=true,bool flow=false){
        return s.decide(i*step+span+1000000,wheel,imu,flow);
    };
    check(!decide(0).lateral_variance);
    check(vote(0,good)&&vote(1,good));
    check(decide(1).mode==DifferentialFallbackMode::recovering);
    check(!vote(1,good)); // duplicate cannot vote
    check(vote(2,good));
    auto d=decide(2);check(d.mode==DifferentialFallbackMode::model_supported&&d.lateral_variance&&std::abs(*d.lateral_variance-.01)<1e-12);
    check(!decide(2,false).lateral_variance&&!decide(2,true,false).lateral_variance);
    check(decide(2,true,true,true).mode==DifferentialFallbackMode::physical_flow_available&&!decide(2,true,true,true).lateral_variance);
    check(!s.decide(2*step+span,true,true,false).lateral_variance); // future evidence
    check(!decide(5).lateral_variance); // stale window
    check(vote(3,bad));d=decide(3);check(d.mode==DifferentialFallbackMode::inconsistent&&d.disagreement_latched&&!d.lateral_variance);
    check(vote(4,good)&&vote(5,good));check(decide(5).mode==DifferentialFallbackMode::recovering&&!decide(5).lateral_variance);
    check(vote(6,std::nullopt));check(decide(6).mode==DifferentialFallbackMode::monitor_unknown&&decide(6).disagreement_latched);
    check(vote(7,good)&&vote(8,good)&&vote(9,good));check(decide(9).lateral_variance&&!decide(9).disagreement_latched);
    check(vote(12,good));check(!decide(12).lateral_variance); // discontinuity
    auto invalid=good;invalid.lateral_risk_scale=std::numeric_limits<double>::quiet_NaN();
    check(!vote(13,invalid)&&vote(13,good)&&vote(14,good));
    check(decide(14).lateral_variance.has_value());
    check(!s.observe(15*step,15*step+span,15*step+span+30000000,good));
    s.reset();check(!decide(14).lateral_variance);
}
