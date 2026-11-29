#include "odom/backends/mrpt_particles.hpp"
#include "odom/provenance.hpp"
#include <mrpt/bayes/CParticleFilter.h>
#include <mrpt/bayes/CParticleFilterData.h>
#include <mrpt/random/RandomGenerators.h>
#include <Eigen/Cholesky>
#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <map>
#include <stdexcept>
#include <utility>

namespace odom {
namespace {
using Pose=std::array<double,3>;
using Data=mrpt::bayes::CParticleFilterData<Pose,mrpt::bayes::particle_storage_mode::VALUE>;
using PF=mrpt::bayes::CParticleFilter;
using RNG=mrpt::random::CRandomGenerator;
constexpr double pi=3.14159265358979323846;
constexpr double neg_inf=-std::numeric_limits<double>::infinity();
double wrap(double a) {
    double r=std::remainder(a,2*pi);
    return r>=pi?r-2*pi:r;
}
bool finite(const Pose& p){return std::all_of(p.begin(),p.end(),[](double x){return std::isfinite(x);});}
bool pose_ok(const Pose& p){return finite(p)&&p[2]>=-pi&&p[2]<pi;}
Pose compose(const Pose& a,const Pose& b){
    const double c=std::cos(a[2]),s=std::sin(a[2]);
    return {a[0]+c*b[0]-s*b[1],a[1]+s*b[0]+c*b[1],wrap(a[2]+b[2])};
}
Pose relative(const Pose& a,const Pose& b){
    const double c=std::cos(a[2]),s=std::sin(a[2]),x=b[0]-a[0],y=b[1]-a[1];
    return {c*x+s*y,-s*x+c*y,wrap(b[2]-a[2])};
}
std::optional<Eigen::Matrix3d> root(const std::array<double,9>& v){
    using Row=Eigen::Matrix<double,3,3,Eigen::RowMajor>;
    Eigen::Matrix3d m=Eigen::Map<const Row>(v.data());
    if(!m.allFinite()||!m.isApprox(m.transpose(),1e-10))return {};
    Eigen::LLT<Eigen::Matrix3d> llt(m);
    if(llt.info()!=Eigen::Success)return {};
    return Eigen::Matrix3d(llt.matrixL());
}
struct Cloud : Data,mrpt::bayes::CParticleFilterDataImpl<Cloud,Data::CParticleList> {
    std::function<void(Cloud&)> step;
    void prediction_and_update_pfStandardProposal(
        const mrpt::obs::CActionCollection*,const mrpt::obs::CSensoryFrame*,
        const PF::TParticleFilterOptions&) override {
        step(*this);
        bool any=false;
        for(const auto& p:m_particles){
            if(!pose_ok(p.d)||std::isnan(p.log_w)||p.log_w==std::numeric_limits<double>::infinity())
                throw std::runtime_error("invalid particle");
            any|=std::isfinite(p.log_w);
        }
        if(!any)throw std::runtime_error("zero posterior mass");
    }
};
struct ScopedRng {
    RNG& tls=mrpt::random::getRandomGenerator();
    RNG saved=tls;
    explicit ScopedRng(const RNG& r){tls=r;}
    ~ScopedRng(){tls=saved;}
};
struct State {
    Cloud cloud;
    RNG rng;
    Stamp stamp{};
    std::uint64_t epoch{};
    FrameId map,base;
    std::array<bool,3> axes{};
    std::map<std::string,std::pair<std::uint64_t,std::uint64_t>> evidence;
    explicit State(std::uint32_t seed):rng(seed){}
};
Status admit(State& s,const EvidenceId& e){
    if(e.stream.empty()||e.stream.size()>128)return Status::invalid_measurement;
    const auto key=std::make_pair(e.epoch,e.sequence);
    auto it=s.evidence.find(e.stream);
    if(it!=s.evidence.end()){
        if(key<=it->second)return Status::duplicate;
        it->second=key;
    }else{
        if(s.evidence.size()>=256)return Status::queue_overflow;
        s.evidence.emplace(e.stream,key);
    }
    return Status::ok;
}
Status admit_many(State& s,const EvidenceId& e,const std::vector<EvidenceId>& upstream){
    if(upstream.size()>=16)return Status::invalid_measurement;
    auto ids=upstream;ids.push_back(e);
    if(!valid_evidence_ids(ids))return Status::invalid_measurement;
    // All known shared contributors are consumed in the same transaction.
    // No split vote through a different transport or derived source ID.
    for(const auto& id:ids){const auto status=admit(s,id);if(status!=Status::ok)return status;}
    return Status::ok;
}
double log_mixture(double t,double good,double bad){
    if(t==0)return bad;
    if(t==1)return good;
    const double a=std::log(t)+good,b=std::log1p(-t)+bad,m=std::max(a,b);
    if(m==neg_inf)return m;
    return m+std::log(std::exp(a-m)+std::exp(b-m));
}
double range_log_pdf(double residual,double variance){
    const double r=residual/std::sqrt(variance);
    return -.5*r*r-.5*(std::log(2*pi)+std::log(variance));
}
Status check_key(const State& s,const GlobalObservationKey& k){
    if(k.timeline_epoch!=s.epoch||k.map_frame!=s.map||k.base_frame!=s.base)return Status::invalid_configuration;
    return k.stamp==s.stamp?Status::ok:Status::history_unavailable;
}
void run(State& s,double beta,std::function<void(Cloud&)> step){
    ScopedRng scope(s.rng);
    s.cloud.step=std::move(step);
    PF pf;
    pf.m_options.PF_algorithm=PF::pfStandardProposal;
    pf.m_options.resamplingMethod=PF::prSystematic;
    pf.m_options.adaptiveSampleSize=false;
    pf.m_options.sampleSize=static_cast<unsigned>(s.cloud.m_particles.size());
    pf.m_options.BETA=beta;
    pf.executeOn(s.cloud,nullptr,nullptr);
    s.cloud.step={};
    s.rng=scope.tls;
}
}
struct GlobalParticleEstimator::Impl {
    GlobalParticleOptions options;
    std::unique_ptr<State> state;
    explicit Impl(GlobalParticleOptions o):options(o){}
    Status correct(const GlobalObservationKey& key,const std::function<double(const Pose&)>& likelihood,
                   bool full_pose=false){
        if(!state)return Status::uninitialized;
        if(auto s=check_key(*state,key);s!=Status::ok)return s;
        try {
            auto next=std::make_unique<State>(*state);
            if(auto s=admit_many(*next,key.evidence,key.upstream_evidence);s!=Status::ok)return s;
            run(*next,options.resample_ess_fraction,[&](Cloud& c){
                for(auto& p:c.m_particles)p.log_w+=likelihood(p.d);
            });
            if(full_pose)next->axes={true,true,true};
            state=std::move(next);
            return Status::ok;
        }catch(const std::exception&){return Status::numerical_failure;}
    }
};
GlobalParticleEstimator::GlobalParticleEstimator(GlobalParticleOptions o):impl_(std::make_unique<Impl>(o)){
    if(!o.max_particles||o.max_particles>max_global_hypotheses||o.max_step_ns<=0||
       !std::isfinite(o.resample_ess_fraction)||o.resample_ess_fraction<0||o.resample_ess_fraction>1)
        throw std::invalid_argument("invalid global particle options");
}
GlobalParticleEstimator::~GlobalParticleEstimator()=default;
void GlobalParticleEstimator::reset() noexcept{impl_->state.reset();}
Status GlobalParticleEstimator::initialize(const GlobalPosterior& p){
    if(impl_->state)return Status::invalid_configuration;
    if(p.kind!=GlobalPosteriorKind::weighted_particles)return Status::unsupported;
    auto s=validate_global_posterior({p.stamp,p.timeline_epoch,p.map_frame,p.base_frame,impl_->options.max_particles},p);
    if(s!=Status::ok)return s;
    try {
        auto next=std::make_unique<State>(impl_->options.seed);
        next->stamp=p.stamp;next->epoch=p.timeline_epoch;next->map=p.map_frame;next->base=p.base_frame;next->axes=p.observed_axes;
        for(const auto& h:p.hypotheses)next->cloud.m_particles.emplace_back(h.map_pose,h.weight>0?std::log(h.weight):neg_inf);
        impl_->state=std::move(next);
        return Status::ok;
    }catch(const std::exception&){return Status::numerical_failure;}
}
Status GlobalParticleEstimator::predict(const GlobalParticleMotion& m){
    const auto& state=impl_->state;
    if(!state)return Status::uninitialized;
    if(m.timeline_epoch!=state->epoch||m.base_frame!=state->base)return Status::invalid_configuration;
    if(m.start!=state->stamp||m.end<=m.start)return Status::out_of_order;
    if(static_cast<std::uint64_t>(m.end)-static_cast<std::uint64_t>(m.start)>static_cast<std::uint64_t>(impl_->options.max_step_ns))return Status::time_gap;
    auto l=root(m.covariance);
    if(!pose_ok(m.delta)||!l)return Status::invalid_measurement;
    try {
        auto next=std::make_unique<State>(*state);
        if(auto s=admit_many(*next,m.evidence,m.upstream_evidence);s!=Status::ok)return s;
        run(*next,0,[&](Cloud& c){
            auto& rng=mrpt::random::getRandomGenerator();
            for(auto& p:c.m_particles){
                Eigen::Vector3d z;
                for(int i=0;i<3;++i)z[i]=rng.drawGaussian1D_normalized();
                const Eigen::Vector3d d=*l*z;
                p.d=compose(p.d,{m.delta[0]+d[0],m.delta[1]+d[1],m.delta[2]+d[2]});
            }
        });
        next->stamp=m.end;
        // No new global axis evidence from relative motion.
        next->axes={false,false,false};
        impl_->state=std::move(next);
        return Status::ok;
    }catch(const std::exception&){return Status::numerical_failure;}
}
Status GlobalParticleEstimator::observe(const GlobalRangeObservation& o){
    if(!finite(o.map_anchor)||!finite(o.base_sensor)||!std::isfinite(o.range)||o.range<0||
       !std::isfinite(o.variance)||o.variance<=0)return Status::invalid_measurement;
    if(o.fault&&(!std::isfinite(o.fault->good_probability)||o.fault->good_probability<0||o.fault->good_probability>1||
       !std::isfinite(o.fault->bias)||!std::isfinite(o.fault->variance)||o.fault->variance<=0))
        return Status::invalid_measurement;
    return impl_->correct(o.key,[&](const Pose& p){
        const auto s=compose(p,{o.base_sensor[0],o.base_sensor[1],0});
        const double d=std::hypot(s[0]-o.map_anchor[0],s[1]-o.map_anchor[1],o.base_sensor[2]-o.map_anchor[2]);
        const double residual=d-o.range;
        if(!o.fault)return range_log_pdf(residual,o.variance);
        return log_mixture(o.fault->good_probability,range_log_pdf(residual,o.variance),
                           range_log_pdf(residual+o.fault->bias,o.fault->variance));
    });
}
Status GlobalParticleEstimator::observe(const GlobalLandmarkObservation& o){
    auto l=root(o.covariance);
    if(!pose_ok(o.base_from_sensor)||!pose_ok(o.sensor_from_landmark)||!l||o.candidates.empty()||o.candidates.size()>16)
        return Status::invalid_measurement;
    double mass=0;
    for(const auto& c:o.candidates){
        if(!pose_ok(c.map_pose)||!std::isfinite(c.probability)||c.probability<0||c.probability>1)return Status::invalid_measurement;
        mass+=c.probability;
    }
    if(std::abs(mass-1)>1e-9)return Status::invalid_measurement;
    return impl_->correct(o.key,[&](const Pose& p){
        const auto sensor=compose(p,o.base_from_sensor);
        std::array<double,16> logp{};
        double best=neg_inf;
        for(std::size_t i=0;i<o.candidates.size();++i){
            const auto& c=o.candidates[i];
            const auto z=relative(sensor,c.map_pose);
            const Eigen::Vector3d e(z[0]-o.sensor_from_landmark[0],z[1]-o.sensor_from_landmark[1],wrap(z[2]-o.sensor_from_landmark[2]));
            const Eigen::Vector3d w=l->triangularView<Eigen::Lower>().solve(e);
            logp[i]=c.probability>0?std::log(c.probability)-0.5*w.squaredNorm():neg_inf;
            best=std::max(best,logp[i]);
        }
        if(!std::isfinite(best))return best;
        double sum=0;
        for(std::size_t i=0;i<o.candidates.size();++i)sum+=std::exp(logp[i]-best);
        return best+std::log(sum);
    },o.candidates.size()==1);
}
Status GlobalParticleEstimator::observe(const RadioFingerprintObservation& o){
    const auto status=validate_radio_fingerprint(o);
    if(status!=Status::ok)return status;
    const GlobalObservationKey key{o.stamp,o.timeline_epoch,o.map_frame,o.base_frame,o.evidence,o.upstream_evidence};
    return impl_->correct(key,[&](const Pose& p){
        const auto q=evaluate_validated_radio_fingerprint(o,p);
        if(q.status!=Status::ok||!q.log_likelihood)throw std::runtime_error("invalid fingerprint likelihood");
        return *q.log_likelihood;
    }); // no absolute yaw or axis evidence inferred from radio
}
GlobalPosteriorQuery GlobalParticleEstimator::posterior_at(const GlobalHypothesisRequest& r)const{
    const auto& s=impl_->state;
    if(!s)return {Status::uninitialized,{}};
    if(r.map_frame!=s->map||r.base_frame!=s->base||!r.max_hypotheses||r.max_hypotheses>max_global_hypotheses)return {Status::invalid_configuration,{}};
    if(r.stamp!=s->stamp||r.timeline_epoch!=s->epoch)return {Status::history_unavailable,{}};
    if(s->cloud.m_particles.size()>r.max_hypotheses)return {Status::queue_overflow,{}};
    try {
        std::vector<double> logw;
        for(const auto& p:s->cloud.m_particles)logw.push_back(p.log_w);
        const auto w=mrpt::bayes::CParticleFilterCapable::logWeightsToLinear(logw);
        GlobalPosterior p{s->stamp,s->epoch,s->map,s->base,GlobalPosteriorKind::weighted_particles,s->axes,{}};
        for(std::size_t i=0;i<w.size();++i)p.hypotheses.push_back({w[i],s->cloud.m_particles[i].d,{}});
        const auto status=validate_global_posterior(r,p);
        if(status!=Status::ok)return {status,{}};
        return {Status::ok,std::move(p)};
    }catch(const std::exception&){return {Status::numerical_failure,{}};}
}
}
