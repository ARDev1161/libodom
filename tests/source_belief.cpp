#include "odom/backends/mherb.hpp"
#include <stdexcept>
#include <cmath>
using namespace odom;
void checked(bool b,int line){if(!b)throw std::runtime_error("source belief regression at line "+std::to_string(line));}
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
struct HeightNoise final:IUncertaintyModel{
    std::optional<std::vector<double>> observation_covariance(const ResolvedMeasurement& m)const override{
        double height=1.;
        if(m.uncertainty_context)for(const auto& e:m.uncertainty_context->evidence)
            if(e.metric=="camera.height")height=std::get<double>(e.value);
        auto r=m.measurement.covariance;
        for(auto& v:r)v*=height*height;
        return r;
    }
};
struct Provider final:ISourceBeliefProvider{
    SourceBeliefQuery belief_at(const SourceHandle& h,Stamp t)const override{
        SourceBelief b;b.source=h;b.acquisition_stamp=0;b.estimate_stamp=t;b.frame="odom";b.subject_frame="base";
        b.components={ObservationComponent::velocity_x};
        const double variance=.1+double(t)*1e-9;
        b.hypotheses={{.6,{1.},{variance}},{.4,{-1.},{variance}}};
        b.provenance.physical_sources={"camera"};b.provenance.complete=true;
        return {Status::ok,b};
    }
};
int main(){
    Fusion f("base",std::make_unique<PlanarEstimator>(filter()),std::make_shared<TF>());
    SourceConfig c{"camera","flow_xy","base","odom"};c.noise_scale=2.;c.report_uncertainty=true;
    c.uncertainty=std::make_shared<HeightNoise>();c.belief_provider=std::make_shared<Provider>();
    auto health=std::make_shared<SourceHealthPolicy>();EvidenceSchema schema;
    schema.producer="camera";schema.metric="camera.height";schema.unit="m";schema.kind=EvidenceKind::context;
    schema.max_age_ns=100;schema.minimum=.1;schema.maximum=10.;health->schemas={schema};c.health_policy=health;
    check(f.add_source(c)==Status::ok);
    auto h=*f.source("camera");
    QualityEvidence q;q.source=h;q.producer="camera";q.metric="camera.height";q.unit="m";q.kind=EvidenceKind::context;q.value=2.;
    check(f.submit_evidence(q)==Status::ok);
    check(f.submit({h,0,{},0,{.1,0.},{.01,0.,0.,.01}})==Status::ok);
    auto d=f.diagnostics().front();check(d.last_observation_noise&&d.last_noise_stamp==0&&d.last_noise_status==Status::ok);
    check(std::abs(d.last_observation_noise->native_covariance[0]-.01)<1e-12);
    check(std::abs(d.last_observation_noise->context_covariance[0]-.04)<1e-12);
    check(std::abs(d.last_observation_noise->effective_covariance[0]-.08)<1e-12);
    check(f.submit({h,101,{},1,{.1,0.},{.01,0.,0.,.01}})==Status::ok);
    check(std::abs(f.diagnostics().front().last_observation_noise->effective_covariance[0]-.02)<1e-12);
    const auto before=f.snapshot();
    auto b=f.source_belief_at("camera",500000000,"odom","base");
    check(b.status==Status::ok&&b.belief&&b.belief->components.size()==1&&b.belief->hypotheses.size()==2);
    check(std::abs(b.belief->hypotheses[0].covariance[0]-.6)<1e-12);
    check(f.snapshot().stamp==before.stamp&&f.snapshot().body_twist==before.body_twist);
    check(f.source_belief_at("camera",500000000,"map","base").status==Status::invalid_measurement);
    check(f.source_belief_at("camera",1000000001,"odom","base").status==Status::time_gap);
    check(f.reset_source("camera")==Status::ok&&!f.diagnostics().front().last_observation_noise);
    auto invalid=*b.belief;invalid.hypotheses[0].weight=.1;check(!valid_source_belief(invalid));
    invalid=*b.belief;invalid.hypotheses[0].covariance[0]=-1.;check(!valid_source_belief(invalid));
}
