#include "odom/backends/mrpt_particles.hpp"
#include <cmath>
#include <stdexcept>
using namespace odom;
void check(bool v){if(!v)throw std::runtime_error("particle contract");}
int main(){
    const std::array<double,9> cov{.0001,0,0,0,.0001,0,0,0,.0001};
    GlobalPosterior p{0,1,"map","base",GlobalPosteriorKind::weighted_particles,{},{}};
    for(int i=0;i<32;++i)p.hypotheses.push_back({1./32,{i<16?-5.:5.,0,0},{}});
    GlobalParticleEstimator a,b;
    check(a.initialize(p)==Status::ok&&b.initialize(p)==Status::ok);
    auto query=[](const auto& e,Stamp t){auto q=query_global_hypotheses(e,{t,1,"map","base",32});check(q.status==Status::ok&&q.posterior.has_value());return q.posterior->hypotheses;};
    GlobalRangeObservation range{{0,1,"map","base",{"range",1,1}},{0,0,0},{0,0,0},5,.01};
    check(a.observe(range)==Status::ok&&b.observe(range)==Status::ok);
    check(a.observe(range)==Status::duplicate);
    auto x=query(a,0);
    check(x.size()==32&&std::abs(x[0].weight-1./32)<1e-10&&x[31].map_pose[0]==5);
    check(a.posterior_at({0,1,"map","base",31}).status==Status::queue_overflow);
    GlobalLandmarkObservation landmark{{0,1,"map","base",{"tag",1,1}},{0,0,0},{1,0,0},cov,{{{-4,0,0},.5},{{6,0,0},.5}}};
    check(a.observe(landmark)==Status::ok&&b.observe(landmark)==Status::ok);
    x=query(a,0);
    check(x.front().map_pose[0]==-5&&x.back().map_pose[0]==5&&std::abs(x[0].weight-1./32)<1e-10);
    GlobalParticleMotion m{0,100000000,1,"base",{"motion",1,1},{1,0,0},cov};
    auto bad=m;bad.covariance[0]=-1;
    check(a.predict(bad)==Status::invalid_measurement);
    check(a.predict(m)==Status::ok&&b.predict(m)==Status::ok);
    auto y=query(b,m.end);x=query(a,m.end);
    for(std::size_t i=0;i<x.size();++i)check(x[i].map_pose==y[i].map_pose&&x[i].weight==y[i].weight);
    check(x.front().map_pose[0]<-3.9&&x.back().map_pose[0]>5.9);
    check(a.observe(range)==Status::history_unavailable);
    range.key.stamp=m.end;range.key.evidence.sequence=2;range.map_anchor={-4,0,0};range.range=0;range.variance=.01;
    check(a.observe(range)==Status::ok&&b.observe(range)==Status::ok);
    x=query(a,m.end);y=query(b,m.end);
    for(std::size_t i=0;i<x.size();++i)check(x[i].map_pose==y[i].map_pose&&x[i].map_pose[0]<0&&std::abs(x[i].weight-1./32)<1e-10);
    // Independent calibrated radio scan with two equally likely rooms.
    GlobalParticleEstimator radio;
    check(radio.initialize(p)==Status::ok);
    RadioFingerprintObservation fp{0,1,"map","base",{"scan",1,1},RadioTechnology::wifi,"survey-v1",{0,0},.001,
        {{{-6,-1},{-4,1},.9},{{4,-1},{6,1},.9}}};
    check(radio.observe(fp)==Status::ok);
    check(radio.observe(fp)==Status::duplicate);
    x=query(radio,0);check(x.front().map_pose[0]==-5&&x.back().map_pose[0]==5&&std::abs(x.front().weight-1./32)<1e-10);
    fp.evidence.sequence=2;fp.regions[1].likelihood=.000001;
    check(radio.observe(fp)==Status::ok);
    x=query(radio,0);double left=0;for(const auto& h:x)if(h.map_pose[0]<0)left+=h.weight;
    check(left>.99);
    auto q=radio.posterior_at({0,1,"map","base",32});
    check(q.posterior&&!q.posterior->observed_axes[2]);
    fp.evidence.sequence=3;fp.stamp=1;check(radio.observe(fp)==Status::history_unavailable);
    GlobalParticleEstimator robust(GlobalParticleOptions{512,1000000000,0,1729});
    check(robust.initialize(p)==Status::ok);
    GlobalRangeObservation rr{{0,1,"map","base",{"range-derived",1,1},{{"raw-shared",1,1}}},{-5,0,0},{0,0,0},0,.01};
    rr.fault=RangeFaultModel{.2,0,10000};
    check(robust.observe(rr)==Status::ok);
    auto rw=query(robust,0);double right=0;for(const auto& h:rw)if(h.map_pose[0]>0)right+=h.weight;
    check(right>0.001&&right<.5); // calibrated broad fault branch preserves some alternative mass
    auto copy=rr;copy.key.evidence={"other-derived",1,1};
    check(robust.observe(copy)==Status::duplicate);
    copy.key.upstream_evidence={{"raw-new",1,1}};copy.fault->good_probability=-1;
    check(robust.observe(copy)==Status::invalid_measurement);
    copy.fault->good_probability=0;check(robust.observe(copy)==Status::ok); // rejected transaction did not consume ID
    fp.stamp=0;fp.evidence={"different-radio",1,1};fp.upstream_evidence={{"raw-shared",1,1}};
    check(robust.observe(fp)==Status::duplicate);
    a.reset();check(a.posterior_at({0,1,"map","base",32}).status==Status::uninitialized);
    check(a.initialize(p)==Status::ok);
}
