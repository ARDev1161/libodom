#include "odom/backends/mherb.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <limits>
using namespace odom;
void checked(bool b,int line){if(!b)throw std::runtime_error("fault replay regression at line "+std::to_string(line));}
#define check(x) checked((x),__LINE__)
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
std::unique_ptr<Fusion> make(){return std::make_unique<Fusion>("base",std::make_unique<PlanarEstimator>(filter()),std::make_shared<TF>());}
SourceConfig config(const SourceId& id,const std::string& model="wheel_planar_twist"){
    SourceConfig c{id,model,"base","odom"};
    auto p=std::make_shared<SourceProvenance>();p->physical_sources={id};p->complete=true;c.provenance=p;
    c.freshness_timeout_ns=100000000;return c;
}
void add_cross(SourceConfig& c,std::vector<SourceId> peers){
    auto p=std::make_shared<CrossValidationPolicy>();p->peers=std::move(peers);p->components={ObservationComponent::velocity_x};
    p->minimum_trust=.05;p->bad_after=2;p->good_after=3;p->recovery_step=.2;c.cross_validation=p;
}
SourceDiagnostics diag(const Fusion& f,const SourceId& id){
    for(auto d:f.diagnostics())if(d.source.id==id)return d;
    throw std::runtime_error("missing diagnostic");
}
Status send(Fusion& f,const SourceId& id,Stamp t,unsigned seq,std::vector<double> v,std::vector<EvidenceId> evidence={}){
    const auto n=v.size();std::vector<double> r(n*n);for(std::size_t i=0;i<n;++i)r[i*n+i]=.01;
    Measurement m{*f.source(id),t,{},seq,std::move(v),std::move(r)};m.evidence_ids=std::move(evidence);return f.submit(m);
}
void quality(Fusion& f,Stamp stamp,unsigned seq,double occlusion){
    QualityEvidence q;q.source=*f.source("camera");q.stamp=stamp;q.sequence=seq;q.producer="tracker";q.metric="image.occluded_fraction";q.unit="1";q.value=occlusion;
    check(f.submit_evidence(q)==Status::ok);
}
void configure_quality(SourceConfig& c,bool adaptive){
    auto h=std::make_shared<SourceHealthPolicy>();EvidenceSchema s;s.producer="tracker";s.metric="image.occluded_fraction";s.unit="1";s.minimum=0.;s.maximum=1.;s.max_age_ns=50000000;h->schemas.push_back(s);c.health_policy=h;
    if(adaptive){
        auto p=std::make_shared<AdaptiveNoisePolicy>();p->max_scale=32.;p->bad_after=2;p->good_after=2;
        p->intrinsic=IntrinsicNoiseRule{s.metric,{.1,.6,true},true};c.adaptive_noise=p;
    }
}
void dropout_matrix(){
    auto f=make();auto w=config("wheel"),c=config("camera"),g=config("gyro","gyro_z");
    auto cp=std::make_shared<SourceProvenance>(*c.provenance),gp=std::make_shared<SourceProvenance>(*g.provenance);
    cp->failure_groups={"head_power"};gp->failure_groups={"head_power"};c.provenance=cp;g.provenance=gp;
    check(f->configure_sources({w,c,g})==Status::ok);
    check(f->relation("camera","gyro")==ProvenanceRelation::shared_failure);
    Stamp stamp=0;unsigned seq=0;
    auto step=[&](unsigned mask){
        if(mask&1)check(send(*f,"wheel",stamp,seq,{.3,0.,0.})==Status::ok);
        if(mask&2)check(send(*f,"camera",stamp,seq,{.3,0.,0.})==Status::ok);
        if(mask&4)check(send(*f,"gyro",stamp,seq,{0.})==Status::ok);
        check(f->advance(stamp)==Status::ok);
        ++seq;stamp+=10000000;
    };
    for(int i=0;i<20;++i)step(7);
    for(unsigned mask=0;mask<8;++mask){
        const auto before=f->snapshot();const auto old=*f->source("camera");
        w.enabled=mask&1;c.enabled=mask&2;g.enabled=mask&4;
        check(f->configure_sources({w,c,g})==Status::ok);
        check(f->snapshot().odom_from_base.translation==before.odom_from_base.translation);
        if(!c.enabled&&old.generation!=f->source("camera")->generation){
            check(f->submit({old,stamp,{},seq,{.3,0.,0.},{.01,0.,0.,0.,.01,0.,0.,0.,.01}})==Status::stale_generation);
        }
        for(int i=0;i<4;++i)step(mask);
        const auto e=f->snapshot();check(e.planar_observability.has_value());
        check(e.local_valid==bool(mask&3));
        check(e.planar_observability->physical_axes[5]==bool(mask));
        check(e.planar_observability->physical_axes[3]==bool(mask&3));
        check(!e.trajectory_gap);
    }
    // A source may go silent without a configuration change. Its rank must expire.
    for(int i=0;i<15;++i)step(4);
    auto e=f->snapshot();check(!e.local_valid&&e.planar_observability->physical_axes[5]&&!e.planar_observability->physical_axes[3]);
    check(f->diagnostics_at(e.stamp)[0].freshness==Freshness::stale); // camera sorts first
    step(1);check(f->snapshot().local_valid);
}
struct FaultResult{double velocity_mae{},pose_error{},min_weight{1.},final_weight{1.};};
FaultResult run_fault(bool slip,bool adaptive,bool single){
    auto f=make();auto w=config("wheel"),c=config("camera"),l=config("lidar");
    if(slip&&adaptive)add_cross(w,{"camera","lidar"});
    if(!slip)configure_quality(c,adaptive);
    check(f->configure_sources(single?std::vector<SourceConfig>{w}:std::vector<SourceConfig>{w,c,l})==Status::ok);
    FaultResult out;const double truth=.2;unsigned counted=0;
    for(unsigned i=0;i<=240;++i){
        const Stamp t=i*10000000LL;const bool bad=i>=30&&i<190;
        if(!slip&&!single)quality(*f,t,i,bad?.85:.02);
        check(send(*f,"wheel",t,i,{truth+(slip&&bad?.8:0.),0.,0.})==Status::ok);
        if(!single){
            check(send(*f,"camera",t,i,{truth+(!slip&&bad?.8:0.),0.,0.})==Status::ok);
            check(send(*f,"lidar",t,i,{truth,0.,0.})==Status::ok);
        }
        if(slip&&adaptive)check(f->evaluate_trust(t)==Status::ok);
        const auto e=f->snapshot();check(e.local_valid);
        if(bad&&i>=50){out.velocity_mae+=std::abs(e.body_twist[0]-truth);++counted;}
        if(!single){
            const auto d=diag(*f,slip?"wheel":"camera");
            const double weight=slip?d.trust:1./d.adaptive_noise_scale;
            out.min_weight=std::min(out.min_weight,weight);out.final_weight=weight;
        }
    }
    out.velocity_mae/=counted;
    out.pose_error=std::abs(f->snapshot().odom_from_base.translation[0]-truth*2.4);return out;
}
void independent_faults(){
    auto f=make();auto w=config("wheel"),c=config("camera"),l=config("lidar"),g=config("gyro","gyro_z");
    add_cross(w,{"camera","lidar"});
    check(f->configure_sources({w,c,l,g})==Status::ok);
    auto step=[&](unsigned i,double wheel,double camera,double lidar){
        const Stamp t=i*10000000LL;
        check(send(*f,"wheel",t,i,{wheel,0.,0.})==Status::ok);
        check(send(*f,"camera",t,i,{camera,0.,0.})==Status::ok);
        check(send(*f,"lidar",t,i,{lidar,0.,0.})==Status::ok);
        check(f->evaluate_trust(t)==Status::ok);
    };
    step(0,1.,0.,0.);step(1,1.,0.,0.);
    check(diag(*f,"wheel").trust==.5);
    step(2,1.,0.,-1.);check(diag(*f,"wheel").cross_state==CrossState::ambiguous&&diag(*f,"wheel").trust==.5);
    // Missing/contradictory reference and reused evidence do not vote twice.
    check(f->set_enabled("lidar",false)==Status::ok);
    check(send(*f,"wheel",30000000,3,{1.,0.,0.})==Status::ok);
    check(send(*f,"camera",30000000,3,{0.,0.,0.},{{"camera.raw",1,3}})==Status::ok);
    check(f->evaluate_trust(30000000)==Status::ok&&diag(*f,"wheel").trust==.5);
    check(send(*f,"gyro",30000000,0,{0.},{{"camera.raw",1,3}})==Status::duplicate);
    check(send(*f,"gyro",30000000,0,{0.},{{"camera.raw",1,4}})==Status::correlated_evidence);
    // Correlated VIO/IMU cannot be simultaneously admitted as independent streams.
    auto shared=std::make_shared<SourceProvenance>(*c.provenance);shared->dependencies={"gyro"};auto correlated=c;correlated.provenance=shared;
    auto disabled=l;disabled.enabled=false;
    check(f->configure_sources({w,correlated,disabled,g})==Status::correlated_evidence);
    check(f->set_enabled("lidar",true)==Status::ok);
    for(unsigned i=4;i<13;++i)step(i,0.,0.,0.);
    check(diag(*f,"wheel").trust==1.);
    // Accepted historical input does not become a second cross-validation vote.
    check(f->configure_temporal({TemporalPolicy::rewind_and_replay,16,0,1000000000LL})==Status::ok);
    step(14,0.,0.,0.);step(16,0.,0.,0.);
    const auto d=diag(*f,"wheel");
    check(send(*f,"wheel",150000000,15,{.1,0.,0.})==Status::ok);
    check(diag(*f,"wheel").trust==d.trust&&diag(*f,"wheel").last_cross_stamp==d.last_cross_stamp);
}
int main(){
    dropout_matrix();independent_faults();
    auto wheel=run_fault(true,false,true),fixed=run_fault(true,false,false),adaptive=run_fault(true,true,false);
    check(adaptive.velocity_mae<fixed.velocity_mae*.65&&adaptive.pose_error<fixed.pose_error&&fixed.pose_error<wheel.pose_error);
    check(adaptive.min_weight<=.1&&adaptive.final_weight>.95);
    auto camera_fixed=run_fault(false,false,false),camera_adaptive=run_fault(false,true,false);
    check(camera_adaptive.velocity_mae<camera_fixed.velocity_mae*.65&&camera_adaptive.pose_error<camera_fixed.pose_error);
    check(camera_adaptive.min_weight<=.0625&&camera_adaptive.final_weight==1.);
    std::cout<<"FAULT_REPLAY slip_velocity_mae_mps wheel_only="<<wheel.velocity_mae<<" fixed="<<fixed.velocity_mae<<" adaptive="<<adaptive.velocity_mae
        <<" slip_pose_error_m wheel_only="<<wheel.pose_error<<" fixed="<<fixed.pose_error<<" adaptive="<<adaptive.pose_error
        <<" camera_velocity_mae_mps fixed="<<camera_fixed.velocity_mae<<" adaptive="<<camera_adaptive.velocity_mae
        <<" camera_pose_error_m fixed="<<camera_fixed.pose_error<<" adaptive="<<camera_adaptive.pose_error<<"\n";
}
