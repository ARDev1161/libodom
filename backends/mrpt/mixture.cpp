#include "odom/backends/mrpt_mixture.hpp"
#include "odom/provenance.hpp"
#include <mrpt/poses/CPosePDFGaussian.h>
#include <mrpt/bayes/CParticleFilterCapable.h>
#include <Eigen/Cholesky>
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace odom {
namespace {
constexpr double pi=3.14159265358979323846;
using Pose=std::array<double,3>;
using Cov=std::array<double,9>;
using Gaussian=mrpt::poses::CPosePDFGaussian;
using Row=Eigen::Matrix<double,3,3,Eigen::RowMajor>;
double wrap(double a){const double r=std::remainder(a,2*pi);return r>=pi?r-2*pi:r;}
bool valid_pose(const Pose& p){
    return std::all_of(p.begin(),p.end(),[](double x){return std::isfinite(x);})&&p[2]>=-pi&&p[2]<pi;
}
Eigen::Matrix3d matrix(const Cov& c){return Eigen::Map<const Row>(c.data());}
bool valid_cov(const Cov& c,double limit){
    const auto p=matrix(c);
    return p.allFinite()&&p.isApprox(p.transpose(),1e-10)&&
        Eigen::LLT<Eigen::Matrix3d>(p).info()==Eigen::Success&&p(2,2)<=limit*limit;
}
Gaussian gaussian(const Pose& p,const Cov& c){
    mrpt::math::CMatrixDouble33 v;
    for(int i=0;i<3;++i)for(int j=0;j<3;++j)v(i,j)=c[3*i+j];
    return Gaussian(mrpt::poses::CPose2D(p[0],p[1],p[2]),v);
}
GlobalHypothesis hypothesis(const Gaussian& g,double w){
    Cov c{};
    for(int i=0;i<3;++i)for(int j=0;j<3;++j)c[3*i+j]=g.cov(i,j);
    return {w,{g.mean.x(),g.mean.y(),wrap(g.mean.phi())},c};
}
GlobalHypothesisRequest request(const GlobalPosterior& p,std::size_t n){
    return {p.stamp,p.timeline_epoch,p.map_frame,p.base_frame,n};
}
struct State {GlobalPosterior p;EvidenceLedger ledger;};
Status admit(State& s,const EvidenceId& id,const std::vector<EvidenceId>& upstream){
    if(upstream.size()>=16)return Status::invalid_measurement;
    Measurement m;
    m.source.id=id.stream;
    m.evidence_ids=upstream;m.evidence_ids.push_back(id);
    if(!valid_evidence_ids(m.evidence_ids))return Status::invalid_measurement;
    const auto result=s.ledger.check(m);
    if(result==Status::ok)s.ledger.commit(m);
    return result;
}
Status valid_state(const State& s,const GlobalMixtureOptions& o){
    auto status=validate_global_posterior(request(s.p,o.max_components),s.p);
    if(status!=Status::ok)return status;
    for(const auto& h:s.p.hypotheses)
        if(!h.covariance||!valid_cov(*h.covariance,o.max_yaw_std_rad))return Status::unsupported;
    return Status::ok;
}
}
struct GlobalGaussianMixtureEstimator::Impl {
    GlobalMixtureOptions options;
    std::unique_ptr<State> state;
    explicit Impl(GlobalMixtureOptions o):options(o){}
};
GlobalGaussianMixtureEstimator::GlobalGaussianMixtureEstimator(GlobalMixtureOptions o):impl_(std::make_unique<Impl>(o)){
    if(!o.max_components||o.max_components>64||o.max_step_ns<=0||
       !std::isfinite(o.max_yaw_std_rad)||o.max_yaw_std_rad<=0||o.max_yaw_std_rad>pi/6)
        throw std::invalid_argument("invalid Gaussian mixture options");
}
GlobalGaussianMixtureEstimator::~GlobalGaussianMixtureEstimator()=default;
void GlobalGaussianMixtureEstimator::reset()noexcept{impl_->state.reset();}
Status GlobalGaussianMixtureEstimator::initialize(const GlobalPosterior& p){
    if(impl_->state)return Status::invalid_configuration;
    if(p.kind!=GlobalPosteriorKind::gaussian_mixture)return Status::unsupported;
    auto status=validate_global_posterior(request(p,impl_->options.max_components),p);
    if(status!=Status::ok)return status;
    try{
        auto next=std::make_unique<State>();next->p=p;
        status=valid_state(*next,impl_->options);
        if(status==Status::ok)impl_->state=std::move(next);
        return status;
    }catch(const std::exception&){return Status::numerical_failure;}
}
Status GlobalGaussianMixtureEstimator::predict(const GlobalRelativeMotion& m){
    const auto& state=impl_->state;const auto& o=impl_->options;
    if(!state)return Status::uninitialized;
    const auto& p=state->p;
    if(m.timeline_epoch!=p.timeline_epoch||m.base_frame!=p.base_frame)return Status::invalid_configuration;
    if(m.start!=p.stamp||m.end<=m.start)return Status::out_of_order;
    if(static_cast<std::uint64_t>(m.end)-static_cast<std::uint64_t>(m.start)>static_cast<std::uint64_t>(o.max_step_ns))
        return Status::time_gap;
    if(!valid_pose(m.delta)||!valid_cov(m.covariance,o.max_yaw_std_rad))return Status::invalid_measurement;
    try{
        auto next=std::make_unique<State>(*state);
        if(auto s=admit(*next,m.evidence,m.upstream_evidence);s!=Status::ok)return s;
        const auto delta=gaussian(m.delta,m.covariance);
        for(auto& h:next->p.hypotheses){
            auto g=gaussian(h.map_pose,*h.covariance);
            g+=delta; // upstream pose composition Jacobians and covariance propagation
            h=hypothesis(g,h.weight);
        }
        next->p.stamp=m.end;next->p.observed_axes={false,false,false};
        auto s=valid_state(*next,o);
        if(s==Status::ok)impl_->state=std::move(next);
        return s;
    }catch(const std::exception&){return Status::numerical_failure;}
}
Status GlobalGaussianMixtureEstimator::observe(const GlobalGaussianPoseObservation& z){
    const auto& state=impl_->state;const auto& o=impl_->options;
    if(!state)return Status::uninitialized;
    const auto& p=state->p;const auto& k=z.key;
    if(k.timeline_epoch!=p.timeline_epoch||k.map_frame!=p.map_frame||k.base_frame!=p.base_frame)
        return Status::invalid_configuration;
    if(k.stamp!=p.stamp)return Status::history_unavailable;
    if(z.alternatives.empty()||z.alternatives.size()>16)return Status::invalid_measurement;
    double mass=0;std::size_t n=0,m=0;
    for(const auto& a:z.alternatives){
        if(!std::isfinite(a.probability)||a.probability<0||a.probability>1||
           !valid_pose(a.map_pose)||!valid_cov(a.covariance,o.max_yaw_std_rad))
            return Status::invalid_measurement;
        mass+=a.probability;n+=a.probability>0;
    }
    if(std::abs(mass-1)>1e-9||!n)return Status::invalid_measurement;
    for(const auto& h:p.hypotheses)m+=h.weight>0;
    if(m>o.max_components/n)return Status::queue_overflow;
    try{
        auto next=std::make_unique<State>(*state);
        if(auto s=admit(*next,k.evidence,k.upstream_evidence);s!=Status::ok)return s;
        next->p.hypotheses.clear();next->p.hypotheses.reserve(m*n);
        std::vector<double> logw;logw.reserve(m*n);
        for(const auto& h:p.hypotheses){
            if(h.weight==0)continue;
            const auto prior=gaussian(h.map_pose,*h.covariance);
            for(const auto& a:z.alternatives){
                if(a.probability==0)continue;
                const Eigen::Matrix3d sum=matrix(*h.covariance)+matrix(a.covariance);
                const Eigen::Vector3d d(a.map_pose[0]-h.map_pose[0],a.map_pose[1]-h.map_pose[1],
                                        wrap(a.map_pose[2]-h.map_pose[2]));
                // A common local angular chart is required for this approximation.
                if(std::abs(d[2])+3*std::sqrt(sum(2,2))>=pi)return Status::unsupported;
                const Eigen::LLT<Eigen::Matrix3d> llt(sum);
                if(llt.info()!=Eigen::Success)return Status::numerical_failure;
                const Eigen::Matrix3d L=llt.matrixL();
                const Eigen::Vector3d w=L.triangularView<Eigen::Lower>().solve(d);
                double logp=std::log(h.weight)+std::log(a.probability)-.5*w.squaredNorm()-1.5*std::log(2*pi);
                for(int i=0;i<3;++i)logp-=std::log(L(i,i));
                if(std::isnan(logp)||logp==std::numeric_limits<double>::infinity())return Status::numerical_failure;
                Gaussian g;g.bayesianFusion(prior,gaussian(a.map_pose,a.covariance)); // upstream Gaussian correction
                next->p.hypotheses.push_back(hypothesis(g,0));logw.push_back(logp);
            }
        }
        if(std::none_of(logw.begin(),logw.end(),[](double v){return std::isfinite(v);}))return Status::numerical_failure;
        // Explicit association products and chart-invariant evidence weights.
        // MRPT SOG canonical weighting is deliberately not used across yaw seams.
        const auto weights=mrpt::bayes::CParticleFilterCapable::logWeightsToLinear(logw);
        for(std::size_t i=0;i<weights.size();++i)next->p.hypotheses[i].weight=weights[i];
        if(n==1)next->p.observed_axes={true,true,true};
        auto s=valid_state(*next,o);
        if(s==Status::ok)impl_->state=std::move(next);
        return s;
    }catch(const std::exception&){return Status::numerical_failure;}
}
GlobalPosteriorQuery GlobalGaussianMixtureEstimator::posterior_at(const GlobalHypothesisRequest& r)const{
    if(!impl_->state)return {Status::uninitialized,{}};
    const auto& p=impl_->state->p;
    auto status=validate_global_posterior(r,p);
    if(status!=Status::ok)return {status,{}};
    return {Status::ok,p};
}
}
