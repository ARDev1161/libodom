#include "odom/backends/mherb.hpp"
#include <stdexcept>
#include <cmath>
using namespace odom;
void checked(bool b,int line){if(!b)throw std::runtime_error("independent cross-validation regression at line "+std::to_string(line));}
#define check(b) checked((b),__LINE__)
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
SourceConfig config(const std::string& id,const std::vector<SourceId>& peers){
    SourceConfig c{id,"wheel_planar_twist","base","odom"};
    auto lineage=std::make_shared<SourceProvenance>();lineage->complete=true;lineage->physical_sources={id};c.provenance=lineage;
    auto policy=std::make_shared<CrossValidationPolicy>();policy->peers=peers;policy->components={ObservationComponent::velocity_x};
    policy->bad_after=1;policy->good_after=1;policy->minimum_peer_trust=.75;policy->recovery_step=.25;c.cross_validation=policy;
    return c;
}
int main(){
    Fusion f("base",std::make_unique<PlanarEstimator>(filter()),std::make_shared<TF>());
    auto w=config("wheel",{"flow","lidar"}),c=config("flow",{"wheel","lidar"}),l=config("lidar",{"wheel","flow"});
    check(f.configure_sources({w,c,l})==Status::ok);
    auto send=[&](const SourceId& id,Stamp t,unsigned seq,double vx){
        return f.submit({*f.source(id),t,{},seq,{vx,0.,0.},{.01,0.,0.,0.,.01,0.,0.,0.,.01}});
    };
    auto get=[&](const SourceId& id){for(auto d:f.diagnostics())if(d.source.id==id)return d;throw std::runtime_error("unknown source");};
    check(send("wheel",0,0,1.)==Status::ok&&send("flow",0,0,0.)==Status::ok&&send("lidar",0,0,0.)==Status::ok);
    check(f.evaluate_trust(0)==Status::ok);
    check(get("wheel").trust==.5&&get("wheel").cross_state==CrossState::inconsistent);
    check(get("flow").trust==1.&&get("flow").cross_state==CrossState::ambiguous);
    check(get("lidar").trust==1.&&get("lidar").cross_state==CrossState::ambiguous);
    check(f.evaluate_trust(0)==Status::duplicate&&get("wheel").trust==.5);
    check(send("wheel",10000000,1,1.)==Status::ok);
    check(get("wheel").last_applied_noise_scale==2.);
    check(send("flow",10000000,1,0.)==Status::ok&&send("lidar",10000000,1,0.)==Status::ok);
    // New acquisition closes previous group before admitting the new observation.
    check(send("wheel",20000000,2,0.)==Status::ok&&get("wheel").trust==.25);
    check(get("wheel").last_applied_noise_scale==4.);
    check(send("flow",20000000,2,0.)==Status::ok&&send("lidar",20000000,2,0.)==Status::ok);
    check(f.evaluate_trust(20000000)==Status::ok&&get("wheel").trust==.5);
    check(send("wheel",30000000,3,0.)==Status::ok&&send("flow",30000000,3,0.)==Status::ok);
    check(f.evaluate_trust(30000000)==Status::ok&&get("wheel").trust==.5&&get("wheel").cross_state==CrossState::insufficient);
    // Shared failure groups cannot form two independent witnesses.
    auto cp=std::make_shared<SourceProvenance>(*c.provenance),lp=std::make_shared<SourceProvenance>(*l.provenance);
    cp->failure_groups={"common"};lp->failure_groups={"common"};c.provenance=cp;l.provenance=lp;
    check(f.configure_sources({w,c,l})==Status::ok);
    check(send("wheel",40000000,4,1.)==Status::ok&&send("flow",40000000,0,0.)==Status::ok&&send("lidar",40000000,0,0.)==Status::ok);
    check(f.evaluate_trust(40000000)==Status::ok&&get("wheel").trust==.5&&get("wheel").cross_state==CrossState::insufficient);
}
