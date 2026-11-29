#include "odom/inertial_session.hpp"
#include <Eigen/Cholesky>
#include <algorithm>
#include <stdexcept>
#include <utility>
namespace odom {
namespace {
template<class M>bool spd(const M& p){
    return p.allFinite()&&p.isApprox(p.transpose(),1e-10)&&Eigen::LLT<M>(p).info()==Eigen::Success;
}
bool valid_prior(const InertialPosterior& p){
    return spd(p.covariance)&&inertial_boxplus(p.mean,InertialError::Zero()).status==Status::ok;
}
bool valid_name(const std::string& s){return !s.empty()&&s.size()<=128;}
}
InertialSession::InertialSession(InertialSessionOptions o):options_(std::move(o)){
    auto& s=options_.independent_correction_streams;
    std::sort(s.begin(),s.end());
    if(!valid_name(options_.core_imu_stream)||s.size()>64||options_.freshness_ns<=0||
       options_.freshness_ns>1000000000LL||std::adjacent_find(s.begin(),s.end())!=s.end()||
       !std::all_of(s.begin(),s.end(),valid_name)||
       std::binary_search(s.begin(),s.end(),options_.core_imu_stream)||
       !options_.noise.gravity.allFinite()||!spd(options_.noise.accelerometer)||!spd(options_.noise.gyro)||
       !spd(options_.noise.integration)||!spd(options_.noise.accelerometer_bias)||!spd(options_.noise.gyro_bias))
        throw std::invalid_argument("invalid inertial session options");
}
Status InertialSession::initialize(const InertialPosterior& p,std::uint64_t epoch){
    if(posterior_)return Status::invalid_configuration;
    if(!valid_prior(p))return Status::invalid_measurement;
    posterior_=p;epoch_=epoch;return Status::ok;
}
Status InertialSession::reset(const InertialPosterior& p,std::uint64_t epoch){
    if(!posterior_)return Status::uninitialized;
    if(epoch<=epoch_)return Status::stale_generation;
    if(!valid_prior(p))return Status::invalid_measurement;
    posterior_=p;epoch_=epoch;last_imu_.reset();gap_=false;return Status::ok;
}
Status InertialSession::predict(const InertialInterval& m,std::uint64_t epoch,const EvidenceId& id){
    if(!posterior_)return Status::uninitialized;
    if(epoch!=epoch_)return Status::stale_generation;
    if(gap_)return Status::history_unavailable;
    if(id.stream!=options_.core_imu_stream)return Status::invalid_configuration;
    Measurement evidence;evidence.source.id=id.stream;evidence.evidence_ids={id};
    const auto s=ledger_.check(evidence);if(s!=Status::ok)return s;
    auto q=predict_inertial_combined(*posterior_,m,options_.noise);
    if(q.status!=Status::ok)return q.status;
    auto next=ledger_;next.commit(evidence);
    ledger_=std::move(next);posterior_=q.prediction->posterior;last_imu_=m.end;return Status::ok;
}
InertialCorrectionQuery InertialSession::correct(const InertialObservation& m,std::uint64_t epoch,
        const EvidenceId& primary,const std::vector<EvidenceId>& upstream,InertialCorrectionOptions options){
    if(!posterior_)return {Status::uninitialized,{},{}};
    if(epoch!=epoch_)return {Status::stale_generation,{},{}};
    if(gap_)return {Status::history_unavailable,{},{}};
    if(primary.stream==options_.core_imu_stream||
       std::any_of(upstream.begin(),upstream.end(),[&](const auto& e){return e.stream==options_.core_imu_stream;}))
        return {Status::correlated_evidence,{},{}};
    if(!std::binary_search(options_.independent_correction_streams.begin(),
                           options_.independent_correction_streams.end(),primary.stream))
        return {Status::invalid_configuration,{},{}};
    if(upstream.size()>=16)return {Status::invalid_measurement,{},{}};
    Measurement evidence;evidence.source.id=primary.stream;evidence.evidence_ids=upstream;
    evidence.evidence_ids.push_back(primary);
    auto s=ledger_.check(evidence);if(s!=Status::ok)return {s,{},{}};
    auto q=correct_inertial_gaussian(*posterior_,m,options);
    if(q.status!=Status::ok)return q;
    auto next=ledger_;next.commit(evidence);ledger_=std::move(next);posterior_=*q.posterior;return q;
}
Status InertialSession::declare_gap(Stamp now,std::uint64_t epoch){
    if(!posterior_)return Status::uninitialized;
    if(epoch!=epoch_)return Status::stale_generation;
    if(now<=posterior_->stamp)return Status::out_of_order;
    gap_=true;return Status::ok;
}
InertialSessionSnapshot InertialSession::snapshot(Stamp now)const{
    if(!posterior_)return {};
    if(now<posterior_->stamp)return {Status::out_of_order,{},epoch_,false,gap_};
    const bool fresh=!gap_&&last_imu_&&static_cast<long double>(now)-*last_imu_<=options_.freshness_ns;
    return {gap_?Status::history_unavailable:fresh?Status::ok:Status::time_gap,posterior_,epoch_,fresh,gap_};
}
}
