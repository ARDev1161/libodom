#include "odom/backends/mherb.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <ctime>
#include <iostream>
#include <stdexcept>
#ifdef __linux__
#include <sys/resource.h>
#include <sys/utsname.h>
#endif
using namespace odom;
using Clock=std::chrono::steady_clock;
struct TF final:ITransformProvider{
    std::optional<Transform> lookup(const FrameId&,const FrameId&,Stamp)const override{return Transform{};}
};
std::unique_ptr<const IPlanarFilter> filter(){
#ifdef ODOM_BENCH_UKF
    return make_mherb_ukf();
#else
    return make_mherb_ekf();
#endif
}
void require(Status s){if(s!=Status::ok)throw std::runtime_error("benchmark failed: "+std::to_string(static_cast<int>(s)));}
int main(int argc,char** argv){
    const bool degraded=argc>1&&std::string(argv[1])=="degraded";
    if(argc>1&&!degraded&&std::string(argv[1])!="healthy")return 2;
    const unsigned count=argc>2?static_cast<unsigned>(std::stoul(argv[2])):3000;
    if(count<100||count>1000000)return 2;
    auto numerical=filter();const std::string backend=numerical->name();
    Fusion f("base",std::make_unique<PlanarEstimator>(std::move(numerical)),std::make_shared<TF>());
    std::vector<SourceConfig> cfg;
    for(const auto* id:{"wheel","camera","lidar"}){
        SourceConfig c{id,"wheel_planar_twist","base","odom"};
        auto p=std::make_shared<SourceProvenance>();p->complete=true;p->physical_sources={id};c.provenance=p;
        auto policy=std::make_shared<CrossValidationPolicy>();policy->components={ObservationComponent::velocity_x};
        for(const auto* peer:{"wheel","camera","lidar"})if(c.id!=peer)policy->peers.emplace_back(peer);
        c.cross_validation=policy;
        if(c.id=="camera"){
            auto health=std::make_shared<SourceHealthPolicy>();EvidenceSchema schema;schema.producer="tracker";schema.metric="image.occluded_fraction";schema.unit="1";schema.minimum=0.;schema.maximum=1.;schema.max_age_ns=50000000;health->schemas.push_back(schema);c.health_policy=health;
            auto adapt=std::make_shared<AdaptiveNoisePolicy>();adapt->intrinsic=IntrinsicNoiseRule{schema.metric,{.1,.6,true},true};c.adaptive_noise=adapt;
        }
        cfg.push_back(std::move(c));
    }
    require(f.configure_sources(cfg));
    std::vector<SourceHandle> handles;for(const auto& c:cfg)handles.push_back(*f.source(c.id));
    double sink=0.;
    auto group=[&](unsigned i,bool fault){
        const Stamp stamp=i*10000000LL;
        QualityEvidence q;q.source=handles[1];q.stamp=stamp;q.sequence=i;q.producer="tracker";q.metric="image.occluded_fraction";q.unit="1";q.value=fault?.8:.02;
        require(f.submit_evidence(q));
        for(std::size_t j=0;j<handles.size();++j){
            if(fault&&j==2&&i%5==0)continue; // lidar dropout
            require(f.submit({handles[j],stamp,{},i,{.2+(fault&&j==0?.8:0.),0.,0.},{.01,0.,0.,0.,.01,0.,0.,0.,.01}}));
        }
        require(f.evaluate_trust(stamp));
        auto e=f.snapshot();if(!e.planar_observability||!e.local_valid)throw std::runtime_error("benchmark lost local validity");
        sink+=e.body_twist[0];
    };
    for(unsigned i=0;i<100;++i)group(i,false);
    std::vector<double> us;us.reserve(count);
    auto wall=Clock::now();const auto cpu=std::clock();
    for(unsigned i=100;i<count+100;++i){
        auto begin=Clock::now();group(i,degraded);us.push_back(std::chrono::duration<double,std::micro>(Clock::now()-begin).count());
    }
    const auto cpu_end=std::clock();
    const double wall_s=std::chrono::duration<double>(Clock::now()-wall).count();
    const double cpu_s=cpu==static_cast<std::clock_t>(-1)||cpu_end==static_cast<std::clock_t>(-1)?-1.:double(cpu_end-cpu)/CLOCKS_PER_SEC;
    std::sort(us.begin(),us.end());auto percentile=[&](double p){return us[static_cast<std::size_t>(std::ceil(p*us.size()))-1];};
    long rss_kib=-1;
#ifdef __linux__
    rusage usage{};if(getrusage(RUSAGE_SELF,&usage)==0)rss_kib=usage.ru_maxrss;
    utsname u{};if(uname(&u)==0)std::cout<<"machine="<<u.machine<<" kernel="<<u.release<<" ";
#endif
    std::cout<<"ODOM_BENCH backend="<<backend<<" profile="<<(degraded?"degraded":"healthy")<<" groups="<<count
        <<" nominal_group_hz=100 sources=3 snapshot_hz=100 cpu_s="<<cpu_s<<" wall_s="<<wall_s
        <<" cpu_ms_per_simulated_second="<<(cpu_s<0.?-1.:cpu_s*100000./count)
        <<" p95_group_us="<<percentile(.95)<<" p99_group_us="<<percentile(.99)<<" peak_rss_kib="<<rss_kib
        <<" checksum="<<sink<<"\n";
}
