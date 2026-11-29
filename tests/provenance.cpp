#include "odom/backends/mherb.hpp"
#include <stdexcept>
#include <cmath>
using namespace odom;
void check(bool x){if(!x)throw std::runtime_error("provenance/ambiguity regression");}
std::unique_ptr<const IPlanarFilter> filter(){
#ifdef TEST_UKF
    return make_mherb_ukf();
#else
    return make_mherb_ekf();
#endif
}
struct TF final:ITransformProvider{
    std::optional<Transform> lookup(const FrameId&,const FrameId&,Stamp)const override{return Transform{};}
};
std::shared_ptr<SourceProvenance> lineage(const std::string& physical){
    auto p=std::make_shared<SourceProvenance>();p->physical_sources={physical};p->complete=true;return p;
}
int main(){
    Fusion f("base",std::make_unique<PlanarEstimator>(filter()),std::make_shared<TF>());
    SourceConfig wheel{"wheel","wheel_twist","base","odom"},flow{"flow","flow_xy","base","odom"};
    wheel.provenance=lineage("wheel0");flow.provenance=lineage("camera0");
    check(f.configure_sources({wheel,flow})==Status::ok);
    check(f.relation("wheel","flow")==ProvenanceRelation::declared_independent);
    auto w=*f.source("wheel"),c=*f.source("flow");
    auto obs=[&](SourceHandle h,Stamp t,unsigned seq,double vx,std::vector<EvidenceId> ids={}){
        Measurement m{h,t,{},seq,{vx,0.},{.01,0.,0.,.01}};m.evidence_ids=std::move(ids);return f.submit(m);
    };
    check(obs(w,0,0,1.,{{"raw.wheel",1,0}})==Status::ok);
    check(obs(c,0,0,0.,{{"raw.camera",1,0}})==Status::ok);
    auto pair=f.compare_sources("wheel","flow",9.);
    check(pair.state==PairState::ambiguous_disagreement&&pair.common_components.size()==1&&pair.nis&&std::abs(*pair.nis-50.)<1e-8);
    auto before=f.snapshot();
    check(obs(c,1,1,0.,{{"raw.wheel",1,0}})==Status::duplicate);
    check(obs(c,1,1,0.,{{"raw.wheel",1,1}})==Status::correlated_evidence);
    check(f.snapshot().stamp==before.stamp&&f.snapshot().body_twist==before.body_twist);
    check(obs(w,1,1,.1,{{"raw.wheel",1,1}})==Status::ok);
    check(f.compare_sources("wheel","flow",9.).state==PairState::insufficient);
    check(obs(c,1,1,.1,{{"raw.camera",1,1}})==Status::ok);
    check(f.compare_sources("wheel","flow",9.).state==PairState::agreement);
    auto related=flow;related.provenance=lineage("wheel0");
    auto revision=f.config_revision();
    check(f.configure_sources({wheel,related})==Status::correlated_evidence&&f.config_revision()==revision);
    auto common=std::make_shared<SourceProvenance>(*flow.provenance);common->failure_groups={"power"};
    auto wp=std::make_shared<SourceProvenance>(*wheel.provenance);wp->failure_groups={"power"};
    flow.provenance=common;wheel.provenance=wp;
    check(f.configure_sources({wheel,flow})==Status::ok&&f.relation("wheel","flow")==ProvenanceRelation::shared_failure);
    check(f.compare_sources("wheel","flow",9.).state==PairState::not_independent);
    auto dependent=std::make_shared<SourceProvenance>(*flow.provenance);dependent->dependencies={"wheel"};
    flow.provenance=dependent;
    check(f.configure_sources({wheel,flow})==Status::correlated_evidence);
    flow.enabled=false;check(f.configure_sources({wheel,flow})==Status::ok);
    SourceConfig derived{"derived","gyro_z","base","odom"};
    auto dp=lineage("gyro0");dp->dependencies={"flow"};derived.provenance=dp;
    check(f.configure_sources({wheel,flow,derived})==Status::correlated_evidence);
    // Producer evidence watermark is retained across handle resets.
    check(f.reset_source("wheel")==Status::ok);w=*f.source("wheel");
    check(obs(w,2,0,.1,{{"raw.wheel",1,1}})==Status::duplicate);
    check(obs(w,2,0,.1,{{"raw.wheel",2,0}})==Status::ok);
    wheel.provenance.reset();flow.provenance.reset();flow.enabled=true;
    check(f.configure_sources({wheel,flow})==Status::ok&&f.relation("wheel","flow")==ProvenanceRelation::unknown);
    check(f.compare_sources("wheel","flow",9.).state==PairState::not_independent);
}
