#include "odom/model_quality_profile.hpp"
#include "odom/backends/mherb.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>
using namespace odom;
void checked(bool b,int line){if(!b)throw std::runtime_error("model quality profiles regression at line "+std::to_string(line));}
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
struct Fixture{
    const char* id;const char* model;ModelQualityProfile profile;const char* metric;const char* producer;bool higher;
    std::vector<double> observation;
};
int main(){
    using P=ModelQualityProfile;
    const std::vector<Fixture> fixtures={
        {"wheel","wheel_linear_speed",P::wheel_contact,"wheel.contact_confidence","contact",false,{0.}},
        {"lidar_valid","lidar_twist_se2",P::lidar_valid_fraction,"lidar.valid_fraction","libodom.lidar_scan",false,{0.,0.,0.}},
        {"lidar_static","lidar_twist_se2",P::lidar_static_fraction,"lidar.static_fraction","registration",false,{0.,0.,0.}},
        {"flow","floor_flow_xy",P::optical_texture,"optical.texture_support_fraction","flow_tracker",false,{0.,0.}},
        {"vio","vio_twist_se2",P::vio_inliers,"vio.inlier_fraction","vio_tracker",false,{0.,0.,0.}},
        {"gyro","gyro_z",P::imu_excess_vibration,"imu.excess_vibration_score","vibration_processor",true,{0.}},
        {"range","anchor_range",P::uwb_nlos,"uwb.nlos_score","uwb_receiver",true,{5.}}
    };
    Fusion f("base",std::make_unique<PlanarEstimator>(filter()),std::make_shared<TF>());
    std::vector<SourceConfig> configs;
    for(const auto& a:fixtures){
        auto info=model_quality_profile_info(a.profile);check(info&&std::string(info->metric)==a.metric&&info->higher_is_worse==a.higher);
        SourceConfig c{a.id,a.model,"base","odom"};
        if(a.profile==P::uwb_nlos)c.fixed_anchor=FixedAnchor{"anchor",{5.,0.,0.},0.};
        auto provenance=std::make_shared<SourceProvenance>();provenance->physical_sources={a.id};provenance->complete=true;c.provenance=provenance;
        ModelQualityOptions o;o.producer=a.producer;o.good_threshold=a.higher?.2:.8;o.bad_threshold=a.higher?.8:.2;
        o.max_age_ns=10000000;o.max_scale=4.;o.bad_after=1;o.good_after=2;
        check(configure_model_quality(c,a.profile,o)==Status::invalid_configuration&&!c.health_policy&&!c.adaptive_noise);
        o.not_accounted_in_covariance=true;
        auto wrong=c;wrong.model="not_compatible";check(configure_model_quality(wrong,a.profile,o)==Status::unsupported);
        auto bad=o;bad.good_threshold=bad.bad_threshold;check(configure_model_quality(c,a.profile,bad)==Status::invalid_configuration);
        bad=o;bad.max_scale=.5;check(configure_model_quality(c,a.profile,bad)==Status::invalid_configuration);
        auto health=std::make_shared<SourceHealthPolicy>();EvidenceSchema extra;extra.metric="device.other";extra.producer=a.producer;extra.unit="1";
        health->schemas.push_back(extra);
        EvidenceSchema existing;existing.metric=a.metric;existing.producer=a.producer;existing.unit="1";existing.minimum=0.;existing.maximum=1.;existing.max_age_ns=o.max_age_ns;
        health->schemas.push_back(existing);c.health_policy=health;
        auto conflict=c;auto conflicting=std::make_shared<SourceHealthPolicy>(*health);conflicting->schemas[1].unit="m";conflict.health_policy=conflicting;
        check(configure_model_quality(conflict,a.profile,o)==Status::invalid_configuration&&conflict.health_policy==conflicting);
        if(a.profile==P::lidar_valid_fraction){bad=o;bad.producer="other";check(configure_model_quality(c,a.profile,bad)==Status::invalid_configuration);}
        check(configure_model_quality(c,a.profile,o)==Status::ok);
        check(c.health_policy->schemas.size()==2&&c.health_policy->schemas[0].metric=="device.other");
        auto policy=c.adaptive_noise;check(configure_model_quality(c,a.profile,o)==Status::invalid_configuration&&c.adaptive_noise==policy);
        configs.push_back(std::move(c));
    }
    check(!model_quality_profile_info(static_cast<P>(99)));
    check(f.configure_sources(configs)==Status::ok);
    auto diag=[&](const char* id){for(const auto& d:f.diagnostics())if(d.source.id==id)return d;throw std::runtime_error("missing source");};
    const double expected[]={2.,4.,4.,4.,4.,4.,4.,2.,2.,1.};
    for(unsigned i=0;i<10;++i){
        const Stamp t=i*100000000LL;
        for(const auto& a:fixtures){
            auto handle=*f.source(a.id);
            if(i!=3){
                QualityEvidence q;q.source=handle;q.stamp=t;q.sequence=i;q.producer=a.producer;q.metric=a.metric;q.unit="1";
                const bool good=i>=6;q.value=a.higher?(good?0.:1.):(good?1.:0.);
                if(i==4){q.stamp-=20000000;q.sequence.reset();q.value=a.higher?0.:1.;}
                if(i==5){q.sequence=i+1;q.value=a.higher?0.:1.;}
                check(f.submit_evidence(q)==Status::ok);
                check(f.submit_evidence(q)==Status::duplicate);
                auto wrong=q;wrong.value=1.2;check(f.submit_evidence(wrong)==Status::invalid_measurement);
            }
            auto v=a.observation;
            if(i==2&&a.profile==P::lidar_static_fraction)v[0]=.15; // biased observation, degraded quality
            std::vector<double> cov(v.size()*v.size());for(std::size_t j=0;j<v.size();++j)cov[j*v.size()+j]=.02;
            check(f.submit({handle,t,{},i,v,cov})==Status::ok);
            const auto d=diag(a.id);
            check(std::abs(d.adaptive_noise_scale-expected[i])<1e-12);
            check(std::abs(d.last_applied_noise_scale-(i?expected[i-1]:1.))<1e-12);
            check(d.trust==1.); // intrinsic evidence is not independent peer attribution
        }
        check(f.snapshot().local_valid);
    }
    check(std::abs(f.snapshot().body_twist[0])<.02);
    const auto old=*f.source("wheel");check(f.reset_source("wheel")==Status::ok);
    check(f.source("wheel")->generation!=old.generation&&diag("wheel").adaptive_noise_scale==1.);
    std::cout<<"MODEL_QUALITY_REPLAY profiles="<<fixtures.size()<<" peak_scale=4 recovered_scale=1 peer_trust=1\n";
}
