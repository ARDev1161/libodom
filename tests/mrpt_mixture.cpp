#include "odom/backends/mrpt_mixture.hpp"
#include <cmath>
#include <stdexcept>
#include <iostream>
using namespace odom;
void check(bool b){if(!b)throw std::runtime_error("mixture contract");}
constexpr double pi=3.14159265358979323846;
const std::array<double,9> cov{.1,0,0,0,.1,0,0,0,.0001};
GlobalPosterior prior(double yaw=0){
    return {0,1,"map","base",GlobalPosteriorKind::gaussian_mixture,{false,false,false},
            {{.5,{-5,0,yaw},cov},{.5,{5,0,yaw},cov}}};
}
GlobalGaussianPoseObservation observation(Stamp stamp,std::uint64_t sequence){
    return {{stamp,1,"map","base",{"pose",1,sequence},{}},
            {{.5,{-4,0,0},cov},{.5,{6,0,0},cov}}};
}
int main(){
    GlobalGaussianMixtureEstimator g({8,100,.35});
    check(g.initialize(prior())==Status::ok);
    check(g.predict({0,10,1,"base",{"motion",1,1},{1,0,0},cov,{}})==Status::ok);
    auto q=g.posterior_at({10,1,"map","base",8});
    check(q.status==Status::ok&&q.posterior->hypotheses.size()==2);
    check(std::abs(q.posterior->hypotheses[0].map_pose[0]+4)<1e-9);
    check((*q.posterior->hypotheses[0].covariance)[0]>.1);
    check(g.observe(observation(10,1))==Status::ok);
    q=g.posterior_at({10,1,"map","base",8});
    check(q.status==Status::ok&&q.posterior->hypotheses.size()==4);
    double left=0;for(const auto& h:q.posterior->hypotheses)if(h.map_pose[0]<0)left+=h.weight;
    check(std::abs(left-.5)<1e-8);
    check(g.posterior_at({10,1,"map","base",2}).status==Status::queue_overflow);
    auto z=observation(10,2);z.alternatives.push_back({0.,{0,0,0},cov});
    // 4 positive x 3 positive exceeds hard budget, no silent truncation.
    z.alternatives[0].probability=.3;z.alternatives[1].probability=.3;z.alternatives[2].probability=.4;
    check(g.observe(z)==Status::queue_overflow);
    z.alternatives={{1,{6,0,0},cov}};
    auto invalid=z;invalid.alternatives[0].covariance[0]=-1;
    check(g.observe(invalid)==Status::invalid_measurement);
    check(g.observe(z)==Status::ok);
    check(g.observe(z)==Status::duplicate);
    q=g.posterior_at({10,1,"map","base",8});
    double right=0;for(const auto& h:q.posterior->hypotheses)if(h.map_pose[0]>0)right+=h.weight;
    check(right>.999&&q.posterior->observed_axes[2]);
    check(g.posterior_at({9,1,"map","base",8}).status==Status::history_unavailable);
    // Equal residuals across +/-pi must have equal weight, not branch-dependent evidence.
    g.reset();auto p=prior();p.hypotheses[0].map_pose={0,0,pi-.02};p.hypotheses[1].map_pose={0,0,-pi+.02};
    check(g.initialize(p)==Status::ok);
    auto seam=observation(0,1);seam.alternatives={{1,{0,0,-pi},cov}};
    check(g.observe(seam)==Status::ok);
    q=g.posterior_at({0,1,"map","base",8});
    check(std::abs(q.posterior->hypotheses[0].weight-.5)<1e-9);
    check(std::abs(q.posterior->hypotheses[1].weight-.5)<1e-9);
    check(std::abs(std::abs(q.posterior->hypotheses[0].map_pose[2])-pi)<.02);
    seam.key.evidence.sequence=2;seam.alternatives[0].map_pose[2]=0;
    check(g.observe(seam)==Status::unsupported);
    seam.alternatives[0].map_pose[2]=-pi;
    check(g.observe(seam)==Status::ok); // rollback includes evidence
    std::cout<<"mrpt mixture: ambiguity, motion, correction, angular seam and rollback passed\n";
}
