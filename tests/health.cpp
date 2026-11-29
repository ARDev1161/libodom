#include "odom/fusion.hpp"
#include <limits>
#include <stdexcept>
using namespace odom;
void check(bool x){if(!x)throw std::runtime_error("health regression");}
struct TF final:ITransformProvider{
    std::optional<Transform> lookup(const FrameId&,const FrameId&,Stamp)const override{return Transform{};}
};
struct Backend final:IEstimatorBackend{
    Estimate e;
    bool supports(const SourceConfig&)const override{return true;}
    Status update(const ResolvedMeasurement& m)override{e.stamp=m.measurement.stamp;return Status::ok;}
    Status advance(Stamp t)override{e.stamp=t;return Status::ok;}
    Estimate snapshot()const override{return e;}
};
int main(){
    Fusion f("base",std::make_unique<Backend>(),std::make_shared<TF>());
    SourceConfig a{"a","test","base","odom"},b{"b","test","base","odom"};
    a.freshness_timeout_ns=10;b.freshness_timeout_ns=10;
    auto policy=std::make_shared<SourceHealthPolicy>();
    policy->reject_after=2;policy->recover_after=2;
    EvidenceSchema q;q.producer="camera";q.metric="flow.occluded";q.unit="1";q.minimum=0.;q.maximum=1.;q.max_age_ns=10;q.required=true;
    policy->schemas.push_back(q);a.health_policy=policy;
    check(f.configure_sources({a,b})==Status::ok);
    auto ha=*f.source("a"),hb=*f.source("b");
    auto obs=[&](SourceHandle h,Stamp t,unsigned s,double cov=.1){return f.submit({h,t,{},s,{1.},{cov}});};
    check(f.diagnostics()[0].health==SourceHealth::initializing);
    check(obs(ha,0,0)==Status::ok&&obs(hb,0,0)==Status::ok);
    check(f.diagnostics_at(0)[0].health_reason==HealthReason::required_evidence);
    QualityEvidence e;e.source=ha;e.stamp=0;e.sequence=0;e.producer=q.producer;e.metric=q.metric;e.unit=q.unit;e.value=.2;e.provenance={"camera0"};
    check(f.submit_evidence(e)==Status::ok);
    check(f.evidence_at("a",0)[0].state==EvidenceState::valid&&f.diagnostics_at(0)[0].health==SourceHealth::healthy);
    check(f.submit_evidence(e)==Status::duplicate);
    auto bad=e;bad.stamp=1;bad.unit="percent";check(f.submit_evidence(bad)==Status::invalid_measurement);
    bad=e;bad.stamp=1;bad.value=1.5;check(f.submit_evidence(bad)==Status::invalid_measurement);
    bad=e;bad.stamp=1;bad.value=std::numeric_limits<double>::quiet_NaN();check(f.submit_evidence(bad)==Status::invalid_measurement);
    bad=e;bad.stamp=1;bad.metric="unknown";check(f.submit_evidence(bad)==Status::unsupported);
    check(f.evidence_at("a",11)[0].state==EvidenceState::stale);
    check(f.diagnostics_at(11)[0].health_reason==HealthReason::timeout);
    check(obs(hb,12,1)==Status::ok&&f.snapshot().stamp==12);
    check(obs(ha,12,1)==Status::ok&&f.diagnostics()[0].health==SourceHealth::recovering);
    check(f.evidence_at("a",12)[0].state==EvidenceState::stale);
    e.stamp=12;e.sequence=1;check(f.submit_evidence(e)==Status::ok);
    check(obs(ha,13,2)==Status::ok&&f.diagnostics()[0].health==SourceHealth::healthy);
    check(f.evidence_at("a",13)[0].state==EvidenceState::mismatched);
    check(obs(ha,14,3,-1.)==Status::invalid_measurement&&f.diagnostics()[0].health==SourceHealth::degraded);
    check(obs(ha,15,4,-1.)==Status::invalid_measurement&&f.diagnostics()[0].health==SourceHealth::rejected);
    check(obs(hb,16,2)==Status::ok&&f.snapshot().stamp==16);
    check(obs(ha,16,5)==Status::ok&&f.diagnostics()[0].health==SourceHealth::recovering);
    check(obs(ha,17,6)==Status::ok&&f.diagnostics()[0].health==SourceHealth::healthy);
    check(f.reset_source("a")==Status::ok&&f.evidence_at("a",17)[0].state==EvidenceState::missing);
    check(f.submit_evidence(e)==Status::stale_generation);
    check(f.diagnostics()[0].health==SourceHealth::initializing);
    check(f.set_enabled("a",false)==Status::ok&&f.diagnostics()[0].health==SourceHealth::disabled);
    check(f.diagnostics_at(17)[1].health==SourceHealth::healthy);
}
