#include "odom/global_hypotheses.hpp"
#include <cmath>
#include <limits>
#include <stdexcept>
using namespace odom;
void check(bool b){if(!b)throw std::runtime_error("global hypothesis contract");}
struct Provider final:IGlobalHypothesisProvider {
    GlobalPosteriorQuery result;
    mutable unsigned queries{};
    GlobalPosteriorQuery posterior_at(const GlobalHypothesisRequest&)const override{++queries;return result;}
};
int main(){
    GlobalHypothesisRequest r{100,7,"map","base",2};
    GlobalPosterior p{100,7,"map","base",GlobalPosteriorKind::weighted_particles,{true,true,false},
        {{.5,{0.,0.,0.},{}},{.5,{10.,0.,0.},{}}}};
    Provider provider;provider.result={Status::ok,p};
    auto q=query_global_hypotheses(provider,r);
    check(q.status==Status::ok&&q.posterior&&q.posterior->hypotheses.size()==2);
    check(q.posterior->hypotheses[0].map_pose[0]==0.&&q.posterior->hypotheses[1].map_pose[0]==10.);
    auto smaller=r;smaller.max_hypotheses=1;
    check(query_global_hypotheses(provider,smaller).status==Status::queue_overflow);
    auto wrong=r;wrong.stamp=101;
    check(query_global_hypotheses(provider,wrong).status==Status::history_unavailable);
    wrong=r;wrong.timeline_epoch=8;
    check(query_global_hypotheses(provider,wrong).status==Status::history_unavailable);
    wrong=r;wrong.map_frame="other";
    check(query_global_hypotheses(provider,wrong).status==Status::invalid_configuration);
    wrong=r;wrong.max_hypotheses=max_global_hypotheses+1;auto n=provider.queries;
    check(query_global_hypotheses(provider,wrong).status==Status::invalid_configuration&&provider.queries==n);
    auto bad=p;bad.hypotheses[0].weight=.6;
    check(validate_global_posterior(r,bad)==Status::invalid_measurement);
    bad=p;bad.hypotheses[0].map_pose[2]=std::numeric_limits<double>::quiet_NaN();
    check(validate_global_posterior(r,bad)==Status::invalid_measurement);
    const std::array<double,9> cov{.1,0.,0.,0.,.1,0.,0.,0.,.01};
    bad=p;bad.hypotheses[0].covariance=cov;
    check(validate_global_posterior(r,bad)==Status::invalid_measurement);
    p.kind=GlobalPosteriorKind::gaussian_mixture;
    for(auto& h:p.hypotheses)h.covariance=cov;
    check(validate_global_posterior(r,p)==Status::ok);
    bad=p;(*bad.hypotheses[0].covariance)[0]=-1.;
    check(validate_global_posterior(r,bad)==Status::invalid_measurement);
    bad=p;bad.hypotheses[0].covariance.reset();
    check(validate_global_posterior(r,bad)==Status::invalid_measurement);
    provider.result={Status::uninitialized,p};
    q=query_global_hypotheses(provider,r);check(q.status==Status::uninitialized&&!q.posterior);
    provider.result={Status::ok,{}};
    check(query_global_hypotheses(provider,r).status==Status::numerical_failure);
}
