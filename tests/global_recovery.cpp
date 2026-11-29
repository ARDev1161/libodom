#ifdef TEST_GLOBAL_MIXTURE
#include "odom/backends/mrpt_mixture.hpp"
#else
#include "odom/backends/mrpt_particles.hpp"
#endif
#include <chrono>
#include <cmath>
#include <iostream>
#include <random>
#include <stdexcept>
#if defined(__linux__)
#include <sys/resource.h>
#endif
using namespace odom;
using Clock=std::chrono::steady_clock;
void check(bool b){if(!b)throw std::runtime_error("global recovery contract");}
constexpr std::size_t count=512,trials=16;
const std::array<double,9> prior_cov{.0225,0,0,0,.0225,0,0,0,.000625};
const std::array<double,9> motion_cov{.0004,0,0,0,.0004,0,0,0,.000025};
const std::array<double,9> obs_cov{.09,0,0,0,.09,0,0,0,.01};
struct Metrics {double ambiguity{},dropout{},recovered{},error{},elapsed_ms{};std::size_t max_modes{};};
double mass_left(const GlobalPosterior& p){
    double mass=0;
    for(const auto& h:p.hypotheses){
        if(h.covariance)mass+=h.weight*.5*std::erfc(h.map_pose[0]/std::sqrt(2*(*h.covariance)[0]));
        else if(h.map_pose[0]<0)mass+=h.weight;
    }
    return mass;
}
double mean_x(const GlobalPosterior& p){double x=0;for(const auto& h:p.hypotheses)x+=h.weight*h.map_pose[0];return x;}
Metrics replay(std::uint32_t seed,bool wrong_single=false){
#ifdef TEST_GLOBAL_MIXTURE
    GlobalGaussianMixtureEstimator e;
    GlobalPosterior p{0,1,"map","base",GlobalPosteriorKind::gaussian_mixture,{},{}};
    if(!wrong_single)p.hypotheses.push_back({.5,{-5,0,0},prior_cov});
    p.hypotheses.push_back({wrong_single?1.:.5,{5,0,0},prior_cov});
#else
    (void)wrong_single;
    GlobalParticleEstimator e({count,1000000000,.5,seed});
    GlobalPosterior p{0,1,"map","base",GlobalPosteriorKind::weighted_particles,{},{}};
    std::mt19937 rng(seed);std::normal_distribution<double> normal(0,1);
    for(std::size_t i=0;i<count/2;++i){
        const double x=.15*normal(rng),y=.15*normal(rng),a=.025*normal(rng);
        p.hypotheses.push_back({1./count,{-5+x,y,a},{}});
        p.hypotheses.push_back({1./count,{5+x,y,a},{}});
    }
#endif
    Metrics m;auto start=Clock::now();
    check(e.initialize(p)==Status::ok);
    auto query=[&](Stamp stamp){
        auto q=query_global_hypotheses(e,{stamp,1,"map","base",count});
        check(q.status==Status::ok&&q.posterior.has_value());
        if(q.posterior->hypotheses.size()>m.max_modes)m.max_modes=q.posterior->hypotheses.size();
        return *q.posterior;
    };
    auto observe=[&](Stamp stamp,double left,double right,bool ambiguous,std::uint64_t sequence){
#ifdef TEST_GLOBAL_MIXTURE
        GlobalGaussianPoseObservation z{{stamp,1,"map","base",{"tag",1,sequence},{}},{}};
        z.alternatives.push_back({ambiguous?.5:1.,{left,0,0},obs_cov});
        if(ambiguous)z.alternatives.push_back({.5,{right,0,0},obs_cov});
#else
        // Zero sensor-to-tag pose, fixed surveyed candidates and isotropic XY
        // noise give the same local pose likelihood as the mixture adapter.
        GlobalLandmarkObservation z{{stamp,1,"map","base",{"tag",1,sequence},{}},{0,0,0},{0,0,0},obs_cov,{}};
        z.candidates.push_back({{left,0,0},ambiguous?.5:1.});
        if(ambiguous)z.candidates.push_back({{right,0,0},.5});
#endif
        check(e.observe(z)==Status::ok);
        check(e.observe(z)==Status::duplicate);
    };
    for(int k=1;k<=20;++k){
        const Stamp t=k*100000000LL;
        check(e.predict({t-100000000,t,1,"base",{"motion",1,static_cast<std::uint64_t>(k)},
                         {.1,0,0},motion_cov,{}})==Status::ok);
        if(k==5){
            observe(t,-4.5,5.5,true,1);
            m.ambiguity=mass_left(query(t));
        }
        if(k==19)m.dropout=mass_left(query(t));
        if(k==20){
            observe(t,-3,7,false,2);
            auto posterior=query(t);
            m.recovered=mass_left(posterior);m.error=std::abs(mean_x(posterior)+3);
        }
    }
    m.elapsed_ms=std::chrono::duration<double,std::milli>(Clock::now()-start).count();
    return m;
}
int main(){
    Metrics total;double worst=0;
    for(std::uint32_t i=0;i<trials;++i){
        const auto m=replay(1729+i);
        check(m.ambiguity>.25&&m.ambiguity<.75);
        check(m.dropout>.25&&m.dropout<.75);
        check(m.recovered>.99&&m.error<.4&&m.max_modes<=count);
        total.ambiguity+=m.ambiguity;total.dropout+=m.dropout;total.recovered+=m.recovered;
        total.error+=m.error;total.elapsed_ms+=m.elapsed_ms;
        if(m.max_modes>total.max_modes)total.max_modes=m.max_modes;
        if(m.error>worst)worst=m.error;
    }
#ifdef TEST_GLOBAL_MIXTURE
    const char* backend="mixture";
    const auto baseline=replay(1729,true);
    std::cout<<"wrong-single-prior final mean error m="<<baseline.error
             <<" left mass="<<baseline.recovered<<"\n";
#else
    const char* backend="particles";
#endif
    long rss=-1;
#if defined(__linux__)
    rusage usage{};if(getrusage(RUSAGE_SELF,&usage)==0)rss=usage.ru_maxrss;
#endif
    std::cout<<"global_recovery backend="<<backend<<" trials="<<trials
             <<" ambiguous_left_mass="<<total.ambiguity/trials<<" dropout_left_mass="<<total.dropout/trials
             <<" recovered_left_mass="<<total.recovered/trials<<" mean_abs_x_error_m="<<total.error/trials
             <<" worst_abs_x_error_m="<<worst<<" mean_replay_ms="<<total.elapsed_ms/trials
             <<" max_output_hypotheses="<<total.max_modes<<" process_peak_rss_kib="<<rss<<"\n";
}
