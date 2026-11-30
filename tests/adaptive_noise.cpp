#include "odom/backends/mherb.hpp"
#include <cmath>
#include <stdexcept>
using namespace odom;
void check(bool b){if(!b)throw std::runtime_error("adaptive noise regression");}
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
int main(){
    Fusion f("base",std::make_unique<PlanarEstimator>(filter()),std::make_shared<TF>());
    SourceConfig c{"g","gyro_z","base","odom"};
    auto health=std::make_shared<SourceHealthPolicy>();EvidenceSchema schema;
    schema.producer="device";schema.metric="quality.occluded";schema.unit="1";schema.minimum=0.;schema.maximum=1.;schema.max_age_ns=1000000000LL;health->schemas.push_back(schema);
    c.health_policy=health;
    auto policy=std::make_shared<AdaptiveNoisePolicy>();policy->max_scale=4.;policy->bad_after=2;policy->good_after=2;
    policy->intrinsic=IntrinsicNoiseRule{schema.metric,{.1,.5,true},false};c.adaptive_noise=policy;
    check(f.add_source(c)==Status::invalid_configuration);
    policy->intrinsic->not_accounted_in_covariance=true;
    check(f.add_source(c)==Status::ok);
    auto h=*f.source("g");
    auto obs=[&](Stamp t,unsigned seq,double v){return f.submit({h,t,{},seq,{v},{.01}});};
    auto quality=[&](Stamp t,double v){QualityEvidence q;q.source=h;q.stamp=t;q.producer=schema.producer;q.metric=schema.metric;q.unit=schema.unit;q.value=v;check(f.submit_evidence(q)==Status::ok);};
    auto scale=[&]{return f.diagnostics()[0].adaptive_noise_scale;};
    quality(0,.8);check(obs(0,0,.2)==Status::ok&&scale()==1.);
    check(obs(10000000LL,1,.2)==Status::ok&&scale()==1.); // same evidence does not vote
    quality(20000000LL,.9);check(obs(20000000LL,2,.2)==Status::ok&&scale()==2.);
    check(f.diagnostics()[0].last_applied_noise_scale==1.);
    quality(30000000LL,.8);check(obs(30000000LL,3,.2)==Status::ok&&scale()==2.);
    quality(40000000LL,.8);check(obs(40000000LL,4,.2)==Status::ok&&scale()==4.);
    quality(50000000LL,.01);check(obs(50000000LL,5,.2)==Status::ok&&scale()==4.);
    quality(60000000LL,.01);check(obs(60000000LL,6,.2)==Status::ok&&scale()==2.);
    check(f.configure_temporal({TemporalPolicy::rewind_and_replay,8,0,1000000000LL})==Status::ok);
    check(obs(80000000LL,8,.2)==Status::ok);
    auto before=scale();check(obs(70000000LL,7,.2)==Status::ok&&scale()==before);
    check(f.reset_source("g")==Status::ok&&scale()==1.);
    // Independent opt-in NIS policy; baseline excludes adaptive noise to avoid
    // manufacturing apparent consistency by inflating the denominator.
    auto nis=std::make_shared<AdaptiveNoisePolicy>();nis->bad_after=1;nis->good_after=2;nis->baseline_nis=NoiseThresholds{1.,9.,true};
    c.adaptive_noise=nis;c.innovation_gate_nis=9.;
    check(f.configure_sources({c})==Status::ok);h=*f.source("g");
    check(obs(90000000LL,0,.2)==Status::ok);
    check(obs(100000000LL,1,100.)==Status::outlier&&scale()==2.);
    check(obs(100000000LL,1,100.)==Status::outlier&&scale()==2.); // duplicate rejected probe not another vote
    auto d=f.diagnostics()[0];
    check(d.last_innovation.statistics&&d.last_baseline_innovation.statistics);
    check(obs(110000000LL,2,100.)==Status::outlier&&scale()==4.);
    d=f.diagnostics()[0];check(d.last_baseline_innovation.statistics->nis>d.last_innovation.statistics->nis);

    // A moderate bias, not an extreme outlier: effective NIS passes once
    // alpha is large, but baseline admission must still reject. Use a known
    // small prior covariance to make this deterministic for EKF and UKF.
    PlanarOptions opts;opts.initial_velocity_variance=.001;
    PlanarEstimator guarded(filter(),opts);
    SourceConfig g{"moderate","gyro_z","base","odom"};
    g.innovation_gate_nis=9.;g.report_innovation=true;g.report_uncertainty=true;
    auto adaptive=std::make_shared<AdaptiveNoisePolicy>();
    adaptive->baseline_nis=NoiseThresholds{1.,9.,true};g.adaptive_noise=adaptive;
    ResolvedMeasurement z{{{g.id,1},0,{},1,{.4},{.01}},g,Transform{}, {},16.};
    auto prior=guarded.gaussian_posterior();
    auto rejected=guarded.update_report(z);
    check(rejected.status==Status::outlier&&rejected.baseline_innovation.statistics&&rejected.innovation.statistics);
    check(rejected.baseline_innovation.statistics->nis>9.&&rejected.innovation.statistics->nis<9.);
    check(rejected.observation_noise&&std::abs(rejected.observation_noise->effective_covariance[0]-.16)<1e-12);
    auto unchanged=guarded.gaussian_posterior();
    check(prior&&unchanged&&prior->stamp==unchanged->stamp&&prior->mean.isApprox(unchanged->mean)&&prior->covariance.isApprox(unchanged->covariance));
    // A consistent observation is accepted but its update still uses inflated R.
    z.measurement.value={.2};
    check(guarded.update_report(z).status==Status::ok);
    PlanarEstimator nominal(filter(),opts);
    z.adaptive_noise_scale=1.;
    check(nominal.update_report(z).status==Status::ok);
    check(std::abs(guarded.snapshot().body_twist[5])<std::abs(nominal.snapshot().body_twist[5]));
    // Trust-only inflation must not relax admission either, even without NIS adaptation.
    PlanarEstimator trust_only(filter(),opts);
    auto cross=std::make_shared<CrossValidationPolicy>();
    cross->peers={"peer1","peer2"};cross->components={ObservationComponent::angular_z};
    cross->minimum_trust=.0625;g.cross_validation=cross;g.adaptive_noise.reset();
    z.config=g;z.adaptive_noise_scale=16.;z.measurement.value={.4};
    auto tr=trust_only.update_report(z);
    check(tr.status==Status::outlier&&tr.baseline_innovation.statistics&&tr.innovation.statistics);
    check(tr.baseline_innovation.statistics->nis>9.&&tr.innovation.statistics->nis<9.);
}
