#include "odom/global_hypotheses.hpp"
#include <Eigen/Cholesky>
#include <cmath>
#include <utility>
namespace odom {
namespace {
bool valid_request(const GlobalHypothesisRequest& r){
    return !r.map_frame.empty()&&!r.base_frame.empty()&&r.map_frame!=r.base_frame&&
        r.max_hypotheses>0&&r.max_hypotheses<=max_global_hypotheses;
}
}
Status validate_global_posterior(const GlobalHypothesisRequest& r,const GlobalPosterior& p){
    if(!valid_request(r)||p.map_frame!=r.map_frame||p.base_frame!=r.base_frame)return Status::invalid_configuration;
    if(p.stamp!=r.stamp||p.timeline_epoch!=r.timeline_epoch)return Status::history_unavailable;
    if(p.hypotheses.size()>r.max_hypotheses)return Status::queue_overflow;
    if(p.hypotheses.empty()||(p.kind!=GlobalPosteriorKind::gaussian_mixture&&p.kind!=GlobalPosteriorKind::weighted_particles))
        return Status::invalid_measurement;
    constexpr double pi=3.14159265358979323846;
    double mass=0.;
    for(const auto& h:p.hypotheses){
        if(!std::isfinite(h.weight)||h.weight<0.||h.weight>1.)return Status::invalid_measurement;
        for(double v:h.map_pose)if(!std::isfinite(v))return Status::invalid_measurement;
        if(h.map_pose[2]<-pi||h.map_pose[2]>=pi)return Status::invalid_measurement;
        if(p.kind==GlobalPosteriorKind::gaussian_mixture){
            if(!h.covariance)return Status::invalid_measurement;
            using Row=Eigen::Matrix<double,3,3,Eigen::RowMajor>;
            const Eigen::Matrix3d c=Eigen::Map<const Row>(h.covariance->data());
            if(!c.allFinite()||!c.isApprox(c.transpose(),1e-10)||Eigen::LLT<Eigen::Matrix3d>(c).info()!=Eigen::Success)
                return Status::invalid_measurement;
        }else if(h.covariance)return Status::invalid_measurement;
        mass+=h.weight;
    }
    return std::abs(mass-1.)<=1e-9?Status::ok:Status::invalid_measurement;
}
GlobalPosteriorQuery query_global_hypotheses(const IGlobalHypothesisProvider& provider,const GlobalHypothesisRequest& request){
    if(!valid_request(request))return {Status::invalid_configuration,{}};
    auto q=provider.posterior_at(request);
    if(q.status!=Status::ok)return {q.status,{}};
    if(!q.posterior)return {Status::numerical_failure,{}};
    const auto s=validate_global_posterior(request,*q.posterior);
    if(s!=Status::ok)return {s,{}};
    return q;
}
}
