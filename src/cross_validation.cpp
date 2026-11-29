#include "odom/cross_validation.hpp"
#include <algorithm>
#include <cmath>
#include <set>
namespace odom {
bool valid_cross_validation(const SourceConfig& c){
    if(!c.cross_validation)return true;
    const auto& p=*c.cross_validation;
    if(p.peers.size()<2||p.peers.size()>8||p.components.empty()||p.components.size()>6||
       !std::isfinite(p.agreement_nis)||!std::isfinite(p.disagreement_nis)||p.agreement_nis<=0.||p.agreement_nis>=p.disagreement_nis||
       !std::isfinite(p.minimum_peer_trust)||p.minimum_peer_trust<=0.||p.minimum_peer_trust>1.||
       !std::isfinite(p.minimum_trust)||p.minimum_trust<1e-6||p.minimum_trust>p.minimum_peer_trust||
       !std::isfinite(p.decrease_factor)||p.decrease_factor<=0.||p.decrease_factor>=1.||
       !std::isfinite(p.recovery_step)||p.recovery_step<=0.||p.recovery_step>1.||
       !p.bad_after||p.bad_after>10000||!p.good_after||p.good_after>10000)return false;
    std::set<SourceId> ids;
    for(const auto& id:p.peers)if(id.empty()||id.size()>128||id==c.id||!ids.insert(id).second)return false;
    return std::set<ObservationComponent>(p.components.begin(),p.components.end()).size()==p.components.size();
}
void apply_cross_validation(SourceDiagnostics& d,const CrossValidationPolicy& p,CrossState state){
    d.cross_state=state;
    if(state==CrossState::inconsistent){
        d.cross_good_streak=0;
        if(++d.cross_bad_streak>=p.bad_after){
            d.trust=std::max(p.minimum_trust,d.trust*p.decrease_factor);d.cross_bad_streak=0;
        }
    }else if(state==CrossState::consistent){
        d.cross_bad_streak=0;
        if(++d.cross_good_streak>=p.good_after){
            d.trust=std::min(1.,d.trust+p.recovery_step);d.cross_good_streak=0;
        }
    }else d.cross_bad_streak=d.cross_good_streak=0;
}
}
