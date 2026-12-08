#include "odom/fusion.hpp"
#include "odom/uncertainty_model.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace odom {
namespace {
bool finite(const std::vector<double>& v) {
    return std::all_of(v.begin(), v.end(), [](double x){return std::isfinite(x);});
}
bool valid_measurement(const Measurement& m, const std::optional<MeasurementDescriptor>& d) {
    const auto n = d?d->residual_dimension:m.value.size();
    if(m.ambiguous||(d&&!matches_descriptor(m,*d)))return false;
    if(!d&&m.start_stamp)return false;
    if (m.value.empty() || m.value.size()>64 || !n || n > 64 || m.covariance.size() != n*n ||
        !finite(m.value) || !finite(m.covariance) || !valid_evidence_ids(m.evidence_ids) ||
        (m.start_stamp && *m.start_stamp >= m.stamp)) return false;
    // Cholesky: M1 accepts positive definite observation noise only.
    std::vector<double> l(n*n,0.0);
    for (std::size_t i=0;i<n;++i) {
        for (std::size_t j=0;j<=i;++j) {
            double a=m.covariance[i*n+j], b=m.covariance[j*n+i];
            if (std::abs(a-b)>1e-10*std::max({1.0,std::abs(a),std::abs(b)})) return false;
            for (std::size_t k=0;k<j;++k) a-=l[i*n+k]*l[j*n+k];
            if (!std::isfinite(a)) return false;
            if (i==j) {
                if (a<=0.0) return false;
                l[i*n+j]=std::sqrt(a);
            } else {
                l[i*n+j]=a/l[j*n+j];
                if (!std::isfinite(l[i*n+j])) return false;
            }
        }
    }
    return true;
}
bool valid_config(const SourceConfig& c) {
    return !c.id.empty()&&!c.model.empty()&&!c.sensor_frame.empty()&&!c.reference_frame.empty()&&
        std::isfinite(c.noise_scale)&&c.noise_scale>0.&&(!c.freshness_timeout_ns||*c.freshness_timeout_ns>0)&&(!c.health_policy||valid_health_policy(*c.health_policy))&&(!c.innovation_gate_nis||(std::isfinite(*c.innovation_gate_nis)&&*c.innovation_gate_nis>0.))&&valid_adaptive_noise(c)&&valid_provenance(c)&&valid_cross_validation(c)&&c.belief_horizon_ns>0&&c.belief_horizon_ns<=60000000000LL&&(!c.max_interval_ns||*c.max_interval_ns>0);
}
bool same_config(const SourceConfig& a,const SourceConfig& b){
    return a.id==b.id&&a.model==b.model&&a.sensor_frame==b.sensor_frame&&a.reference_frame==b.reference_frame&&
        a.target==b.target&&a.enabled==b.enabled&&a.noise_scale==b.noise_scale&&
        a.rigid_mount==b.rigid_mount&&a.uncertainty==b.uncertainty&&a.freshness_timeout_ns==b.freshness_timeout_ns&&a.health_policy==b.health_policy&&a.report_innovation==b.report_innovation&&a.innovation_gate_nis==b.innovation_gate_nis&&a.adaptive_noise==b.adaptive_noise&&a.provenance==b.provenance&&a.cross_validation==b.cross_validation&&a.report_uncertainty==b.report_uncertainty&&a.belief_provider==b.belief_provider&&a.belief_horizon_ns==b.belief_horizon_ns&&a.max_interval_ns==b.max_interval_ns&&a.fixed_anchor==b.fixed_anchor;
}
bool valid_transform(const Transform& t) {
    double norm=0;
    for (double x:t.translation) if (!std::isfinite(x)) return false;
    for (double x:t.rotation_xyzw) { if (!std::isfinite(x)) return false; norm+=x*x; }
    return std::abs(norm-1.0)<1e-6;
}
}
Fusion::Fusion(FrameId base, std::unique_ptr<IEstimatorBackend> backend,
               std::shared_ptr<const ITransformProvider> transforms)
    : base_(std::move(base)), backend_(std::move(backend)), transforms_(std::move(transforms)) {
    if(base_.empty() || !backend_ || !transforms_) throw std::invalid_argument("invalid fusion dependencies");
    if(auto c=backend_->capabilities()){
        const auto t=backend_->temporal_capabilities();
        if(!valid_backend_capabilities(*c)||c->temporal.delayed_replay!=t.delayed_replay||
           c->temporal.fixed_lag!=t.fixed_lag||c->temporal.joint_intervals!=t.joint_intervals||c->temporal.process_intervals!=t.process_intervals||
           c->adaptive_noise!=backend_->supports_adaptive_noise())throw std::invalid_argument("inconsistent backend capabilities");
    }
}
Status Fusion::check_backend_requirements(const BackendRequirements& req)const{
    auto c=backend_->capabilities();
    if(!c||!supports_backend_requirements(*c,req))return Status::unsupported;
    if(req.temporal==TemporalPolicy::rewind_and_replay&&!backend_->checkpoint())return Status::unsupported;
    return Status::ok;
}
Status Fusion::configure_sources(const std::vector<SourceConfig>& configs){
    const auto caps=backend_->capabilities();
    if(caps&&!satisfies_backend_sources(*caps,configs))return Status::unsupported;
    std::map<SourceId,Entry> candidate;
    auto generation=next_generation_;
    bool changed=configs.size()!=sources_.size();
    for(const auto& c:configs){
        if(!valid_config(c)||candidate.count(c.id))return Status::invalid_configuration;
        if(!backend_->supports(c)||((c.adaptive_noise||c.cross_validation)&&!backend_->supports_adaptive_noise()))return Status::unsupported;
        auto descriptor=backend_->descriptor(c);
        if(caps&&(!descriptor||descriptor->state_layout!=caps->state_layout||
            ((c.innovation_gate_nis||c.report_innovation||(c.adaptive_noise&&c.adaptive_noise->baseline_nis))&&!caps->innovation_statistics)))return Status::unsupported;
        if(descriptor&&(!valid_descriptor(*descriptor)||(descriptor->time==ObservationTime::interval&&!backend_->temporal_capabilities().joint_intervals)||
            (descriptor->time==ObservationTime::process_interval&&!backend_->temporal_capabilities().process_intervals)))return Status::unsupported;
        auto old=sources_.find(c.id);
        if(old!=sources_.end()&&same_config(c,old->second.config)){
            candidate.emplace(c.id,old->second);
            continue;
        }
        if(generation==std::numeric_limits<std::uint64_t>::max())return Status::invalid_configuration;
        SourceDiagnostics d;d.source={c.id,generation++};d.enabled=c.enabled;
        if(old!=sources_.end()){
            d.accepted=old->second.diag.accepted;d.rejected=old->second.diag.rejected;
        }
        auto added=candidate.emplace(c.id,Entry{c,d,std::nullopt,{}});
        initialize_health(added.first->second);added.first->second.interval_floor=cursor_;changed=true;
    }
    for(auto& item:candidate){
        auto expanded=expand_provenance(item.second.config,configs);
        if(!expanded)return Status::invalid_configuration;
        item.second.lineage=std::move(*expanded);
    }
    for(auto a=candidate.begin();a!=candidate.end();++a)if(a->second.config.enabled){
        auto b=a;++b;
        for(;b!=candidate.end();++b)if(b->second.config.enabled&&
            provenance_relation(a->first,a->second.lineage,b->first,b->second.lineage)==ProvenanceRelation::correlated)
            return Status::correlated_evidence;
    }
    if(backend_->temporal_capabilities().process_intervals){
        for(const auto& a:candidate)if(a.second.config.enabled){
            const auto d=backend_->descriptor(a.second.config);
            if(!d||d->time!=ObservationTime::process_interval)continue;
            for(const auto& b:candidate)if(b.second.config.enabled&&a.first!=b.first&&
                provenance_relation(a.first,a.second.lineage,b.first,b.second.lineage)!=ProvenanceRelation::declared_independent)
                return Status::correlated_evidence;
        }
    }
    if(!changed)return Status::ok;
    for(auto& item:candidate)item.second.latest_comparable.reset();
    // A config boundary discards any unfinished comparison group.
    if(config_revision_==std::numeric_limits<std::uint64_t>::max())return Status::invalid_configuration;
    // Stop old-generation producers before publishing the new configuration.
    // No user callbacks under a mailbox lock, and no backend state is reset.
    for(auto it=attached_.begin();it!=attached_.end();){
        auto old=sources_.find(it->first),next=candidate.find(it->first);
        if(old==sources_.end()||next==candidate.end()||
           old->second.diag.source.generation!=next->second.diag.source.generation)
            it=attached_.erase(it);
        else ++it;
    }
    for(const auto& entry:sources_){
        auto next=candidate.find(entry.first);
        if(next==candidate.end()||next->second.diag.source.generation!=entry.second.diag.source.generation){
            backend_->forget_source(entry.second.diag.source);
            auto count=temporal_.discard(entry.second.diag.source);
            if(next!=candidate.end())next->second.diag.queued_discarded=entry.second.diag.queued_discarded+count;
        }
    }
    sources_.swap(candidate);next_generation_=generation;++config_revision_;
    cross_group_.reset();cross_closed_=cursor_;
    invalidate_history();
    record_local_pose();
    return Status::ok;
}
Status Fusion::reset_source(const SourceId& id){
    auto it=sources_.find(id);
    if(it==sources_.end())return Status::unknown_source;
    if(next_generation_==std::numeric_limits<std::uint64_t>::max()||
       config_revision_==std::numeric_limits<std::uint64_t>::max())return Status::invalid_configuration;
    attached_.erase(id);
    auto& e=it->second;
    backend_->forget_source(e.diag.source);
    e.diag.queued_discarded+=temporal_.discard(e.diag.source);
    e.diag.source.generation=next_generation_++;
    e.last_sequence.reset();e.interval_floor=cursor_;e.diag.last_accepted_stamp.reset();e.diag.last_status=Status::ok;
    e.diag.last_received_stamp.reset();e.diag.latest_acquisition_stamp.reset();e.diag.last_arrival_stamp.reset();
    initialize_health(e);e.evidence.clear();
    cross_group_.reset();cross_closed_=cursor_;
    ++config_revision_;
    invalidate_history();
    record_local_pose();
    return Status::ok;
}
Status Fusion::reset_timeline(ResetMode mode){
    if(mode!=ResetMode::preserve_local_pose&&mode!=ResetMode::reset_local_origin)return Status::invalid_configuration;
    const auto max=std::numeric_limits<std::uint64_t>::max();
    if(config_revision_==max||timeline_epoch_==max||sources_.size()>max-next_generation_)return Status::invalid_configuration;
    // Prepare all new source identities before resetting the backend. On backend
    // rejection, the previous epoch, transports and queues remain untouched.
    auto candidate=sources_;auto generation=next_generation_;
    for(auto& item:candidate){
        auto& e=item.second;
        SourceDiagnostics d;d.source={item.first,generation++};d.enabled=e.config.enabled;
        e.diag=std::move(d);e.last_sequence.reset();e.interval_floor.reset();e.evidence.clear();initialize_health(e);
    }
    auto s=backend_->reset(mode);
    if(s!=Status::ok)return s;
    attached_.clear();temporal_.reset_epoch();
    sources_.swap(candidate);next_generation_=generation;
    cursor_.reset();local_pose_history_.clear();cross_group_.reset();cross_closed_.reset();++timeline_epoch_;++config_revision_;
    if(global_alignment_)global_alignment_->reset(0,timeline_epoch_);
    invalidate_history();return Status::ok;
}
Status Fusion::attach_source(const SourceId& id,std::unique_ptr<IDataSource> data,
        std::size_t capacity,std::unique_ptr<ISourceProcessor> processor){
    auto it=sources_.find(id);
    if(it==sources_.end())return Status::unknown_source;
    if(!it->second.config.enabled)return Status::disabled;
    if(!data||!capacity||capacity>4096||attached_.count(id))return Status::invalid_configuration;
    auto instance=std::make_unique<SensorInstance>(it->second.diag.source,std::move(data),capacity,std::move(processor));
    const auto status=instance->start();
    if(status!=Status::ok)return status;
    attached_.emplace(id,std::move(instance));return Status::ok;
}
Status Fusion::detach_source(const SourceId& id){
    if(!sources_.count(id))return Status::unknown_source;
    if(!attached_.count(id))return Status::invalid_configuration;
    return reset_source(id);
}
SourceDrain Fusion::drain_source(const SourceId& id,std::size_t max_events){
    auto it=attached_.find(id);
    if(it==attached_.end())return {sources_.count(id)?Status::disabled:Status::unknown_source,{}};
    auto batch=it->second->drain(max_events);
    for(auto& event:batch.events)if(event.status==Status::ok){
        for(const auto& q:event.evidence)event.evidence_status.push_back(submit_evidence(q));
        if(event.observation)event.status=ingest(*event.observation);
    }
    return batch;
}
Status Fusion::add_source(const SourceConfig& c){
    if(sources_.count(c.id))return Status::invalid_configuration;
    std::vector<SourceConfig> configs;configs.reserve(sources_.size()+1);
    for(const auto& entry:sources_)configs.push_back(entry.second.config);
    configs.push_back(c);return configure_sources(configs);
}
Status Fusion::remove_source(const SourceId& id){
    if(!sources_.count(id))return Status::unknown_source;
    std::vector<SourceConfig> configs;configs.reserve(sources_.size()-1);
    for(const auto& entry:sources_)if(entry.first!=id)configs.push_back(entry.second.config);
    return configure_sources(configs);
}
Status Fusion::set_enabled(const SourceId& id,bool enabled){
    auto it=sources_.find(id);
    if(it==sources_.end())return Status::unknown_source;
    if(it->second.config.enabled==enabled)return Status::ok;
    std::vector<SourceConfig> configs;configs.reserve(sources_.size());
    for(const auto& entry:sources_){
        configs.push_back(entry.second.config);
        if(entry.first==id)configs.back().enabled=enabled;
    }
    return configure_sources(configs);
}
std::optional<SourceHandle> Fusion::source(const SourceId& id) const {
    auto it=sources_.find(id);
    if(it==sources_.end()) return std::nullopt;
    return it->second.diag.source;
}
void Fusion::initialize_health(Entry& e){
    auto& d=e.diag;
    d.health=e.config.enabled?SourceHealth::initializing:SourceHealth::disabled;
    d.health_reason=e.config.enabled?HealthReason::awaiting_observation:HealthReason::disabled;
    d.consecutive_rejections=d.recovery_accepts=0;
    d.evidence_accepted=d.evidence_rejected=0;d.last_evidence_status=Status::ok;
    d.configured_noise_scale=e.config.noise_scale;
    d.last_innovation={};d.last_innovation_stamp.reset();d.last_innovation_sequence.reset();d.innovation_rejections=0;
    d.adaptive_noise_scale=1.;d.last_applied_noise_scale=e.config.noise_scale;d.noise_bad_streak=d.noise_good_streak=0;d.noise_signal=NoiseSignal::neutral;d.last_baseline_innovation={};
    e.last_noise_evidence.reset();e.last_noise_sequence.reset();e.latest_comparable.reset();d.correlation_rejections=0;
    e.cross_sample_sequence.reset();d.trust=1.;d.cross_state=CrossState::insufficient;
    d.last_cross_stamp.reset();d.cross_peers.clear();d.cross_bad_streak=d.cross_good_streak=0;
    d.last_observation_noise.reset();d.last_noise_stamp.reset();d.last_noise_observation_sequence.reset();d.last_noise_status=Status::unsupported;
}
Status Fusion::reject_input(Entry& e,Status s){
    auto& d=e.diag;++d.rejected;d.last_status=s;
    if(s==Status::correlated_evidence)++d.correlation_rejections;
    // Transport ordering, stale handles, and disabled inputs do not demonstrate
    // a fault in the current source generation. No trust update here.
    if(s==Status::invalid_measurement||s==Status::missing_transform||s==Status::numerical_failure||s==Status::unsupported||s==Status::outlier){
        const unsigned limit=e.config.health_policy?e.config.health_policy->reject_after:3;
        if(d.consecutive_rejections<limit)++d.consecutive_rejections;
        d.recovery_accepts=0;
        d.health=d.consecutive_rejections>=limit?SourceHealth::rejected:SourceHealth::degraded;
        d.health_reason=s==Status::outlier?HealthReason::innovation_gate:HealthReason::rejected_input;
        if(s==Status::outlier)++d.innovation_rejections;
    }
    return s;
}
void Fusion::accept_health(Entry& e,Stamp stamp,std::optional<Stamp> previous){
    auto& d=e.diag;
    // A historic correction cannot recover an already-newer source.
    if(previous&&stamp<*previous)return;
    const bool timeout=previous&&e.config.freshness_timeout_ns&&
        static_cast<long double>(stamp)-*previous>*e.config.freshness_timeout_ns;
    d.consecutive_rejections=0;
    if(timeout||d.health==SourceHealth::degraded||d.health==SourceHealth::rejected||d.health==SourceHealth::recovering){
        if(timeout)d.recovery_accepts=0;
        const unsigned need=e.config.health_policy?e.config.health_policy->recover_after:2;
        if(d.recovery_accepts<need)++d.recovery_accepts;
        d.health=d.recovery_accepts>=need?SourceHealth::healthy:SourceHealth::recovering;
        d.health_reason=d.health==SourceHealth::healthy?HealthReason::none:HealthReason::recovering;
    }else{d.health=SourceHealth::healthy;d.health_reason=HealthReason::none;}
}
void Fusion::update_adaptive_noise(Entry& e,const Measurement& m,const UpdateReport& report){
    if(!e.config.adaptive_noise)return;
    // Count an observation identity at most once (including gate rejections).
    if(e.last_noise_sequence&&m.sequence<=*e.last_noise_sequence)return;
    e.last_noise_sequence=m.sequence;
    const auto& p=*e.config.adaptive_noise;
    auto& d=e.diag;
    d.last_baseline_innovation=report.baseline_innovation;
    NoiseSignal quality=NoiseSignal::neutral,nis=NoiseSignal::neutral;
    bool quality_fresh=false;
    if(p.intrinsic){
        const auto& schemas=e.config.health_policy->schemas;
        auto s=std::find_if(schemas.begin(),schemas.end(),[&](const auto& v){return v.metric==p.intrinsic->metric;});
        auto q=e.evidence.find(p.intrinsic->metric);
        if(s!=schemas.end()&&q!=e.evidence.end()&&evidence_state(q->second,*s,m.stamp,m.sequence,m.stamp)==EvidenceState::valid){
            auto key=std::make_pair(q->second.stamp,q->second.sequence);
            if(!e.last_noise_evidence||*e.last_noise_evidence!=key){
                e.last_noise_evidence=key;quality_fresh=true;
                const auto& value=q->second.value;
                const double number=std::holds_alternative<double>(value)?std::get<double>(value):static_cast<double>(std::get<std::int64_t>(value));
                quality=classify_noise(number,p.intrinsic->thresholds);
            }
        }
    }
    if(p.baseline_nis&&report.baseline_innovation.statistics)
        nis=classify_noise(report.baseline_innovation.statistics->nis,*p.baseline_nis);
    NoiseSignal result=NoiseSignal::neutral;
    if(quality==NoiseSignal::bad||nis==NoiseSignal::bad)result=NoiseSignal::bad;
    else if(report.status==Status::ok&&(!p.intrinsic||(quality_fresh&&quality==NoiseSignal::good))&&(!p.baseline_nis||nis==NoiseSignal::good))
        result=NoiseSignal::good;
    // Missing/repeated evidence is not an extra vote. A pure intrinsic policy
    // preserves its streak until the next distinct usable metric.
    if(!p.baseline_nis&&!quality_fresh){d.noise_signal=NoiseSignal::neutral;return;}
    adapt_noise(d,p,result);
}
Status Fusion::submit_evidence(const QualityEvidence& q){
    auto it=sources_.find(q.source.id);
    if(it==sources_.end())return Status::unknown_source;
    auto& e=it->second;auto& d=e.diag;
    auto reject=[&](Status s){++d.evidence_rejected;d.last_evidence_status=s;return s;};
    if(q.source.generation!=d.source.generation)return reject(Status::stale_generation);
    if(!e.config.enabled)return reject(Status::disabled);
    if(!valid_evidence_envelope(q))return reject(Status::invalid_measurement);
    if(!e.config.health_policy)return reject(Status::unsupported);
    const auto& schemas=e.config.health_policy->schemas;
    auto schema=std::find_if(schemas.begin(),schemas.end(),[&](const auto& s){return s.metric==q.metric;});
    if(schema==schemas.end())return reject(Status::unsupported);
    if(!matches_schema(q,*schema))return reject(Status::invalid_measurement);
    auto old=e.evidence.find(q.metric);
    if(old!=e.evidence.end()){
        if(q.stamp<old->second.stamp)return reject(Status::out_of_order);
        if(q.stamp==old->second.stamp&&q.sequence==old->second.sequence)return reject(Status::duplicate);
        if(q.stamp==old->second.stamp&&q.sequence&&old->second.sequence&&*q.sequence<*old->second.sequence)return reject(Status::out_of_order);
    }
    e.evidence.insert_or_assign(q.metric,q);
    ++d.evidence_accepted;d.last_evidence_status=Status::ok;return Status::ok;
}
std::vector<EvidenceDiagnostic> Fusion::evidence_at(const SourceId& id,Stamp now)const{
    std::vector<EvidenceDiagnostic> out;
    auto it=sources_.find(id);
    if(it==sources_.end()||!it->second.config.health_policy)return out;
    const auto& e=it->second;
    for(const auto& schema:e.config.health_policy->schemas){
        EvidenceDiagnostic d{schema.metric,EvidenceState::missing,schema.required,{}};
        auto q=e.evidence.find(schema.metric);
        if(q!=e.evidence.end()){
            d.state=evidence_state(q->second,schema,now,e.last_sequence,e.diag.last_accepted_stamp);
            d.evidence=q->second;
        }
        out.push_back(std::move(d));
    }
    return out;
}
void Fusion::note_receipt(Entry& e,const Measurement& m){
    auto& d=e.diag;
    d.last_received_stamp=m.stamp;
    if(!d.latest_acquisition_stamp||m.stamp>*d.latest_acquisition_stamp)d.latest_acquisition_stamp=m.stamp;
    if(m.arrival_stamp){
        if(d.last_arrival_stamp&&*m.arrival_stamp<*d.last_arrival_stamp)++d.arrival_clock_regressions;
        if(m.stamp>*m.arrival_stamp)++d.acquisition_after_arrival;
        d.last_arrival_stamp=m.arrival_stamp;
    }
}
Status Fusion::configure_temporal(const TemporalOptions& o){
    if(backend_->temporal_capabilities().process_intervals&&o.policy!=TemporalPolicy::reject_late)return Status::unsupported;
    if(o.policy==TemporalPolicy::fixed_lag&&!backend_->temporal_capabilities().fixed_lag)return Status::unsupported;
    if(o.policy==TemporalPolicy::rewind_and_replay&&
       (!backend_->temporal_capabilities().delayed_replay||!backend_->checkpoint()))return Status::unsupported;
    auto s=temporal_.configure(o);
    if(s==Status::ok)invalidate_history();
    return s;
}
Status Fusion::ingest(const Measurement& m){
    if(temporal_.options().policy!=TemporalPolicy::reorder)return submit(m);
    auto it=sources_.find(m.source.id);
    if(it==sources_.end())return Status::unknown_source;
    auto& e=it->second;
    auto reject=[&](Status s){return reject_input(e,s);};
    if(m.source.generation!=e.diag.source.generation)return reject(Status::stale_generation);
    if(!e.config.enabled)return reject(Status::disabled);
    note_receipt(e,m);
    if(m.start_stamp){
        const auto d=backend_->descriptor(e.config);if(!d||
           (d->time==ObservationTime::process_interval?!backend_->temporal_capabilities().process_intervals:!backend_->temporal_capabilities().joint_intervals))return reject(Status::unsupported);
        if(e.interval_floor&&*m.start_stamp<*e.interval_floor)return reject(Status::history_unavailable);
        if(e.config.max_interval_ns&&static_cast<long double>(m.stamp)-*m.start_stamp>*e.config.max_interval_ns)return reject(Status::time_gap);
    }
    if(!valid_measurement(m,backend_->descriptor(e.config)))return reject(Status::invalid_measurement);
    if(e.last_sequence&&m.sequence<=*e.last_sequence)return reject(Status::duplicate);
    if(cursor_&&m.stamp<*cursor_)return reject(Status::out_of_order);
    auto s=temporal_.enqueue(m);
    if(s!=Status::queued)return reject(s);
    e.diag.last_status=s;return s;
}
TemporalDrain Fusion::flush_until(Stamp through){
    TemporalDrain out;
    if(temporal_.options().policy!=TemporalPolicy::reorder){out.status=Status::unsupported;return out;}
    auto batch=temporal_.take_until(through);
    out.outcomes.reserve(batch.size());
    for(const auto& m:batch)out.outcomes.push_back({m.source,m.stamp,m.sequence,submit_impl(m,false)});
    return out;
}
TemporalDrain Fusion::flush_ready(){
    if(temporal_.options().policy!=TemporalPolicy::reorder)return {Status::unsupported,{}};
    auto t=temporal_.ready_watermark();return t?flush_until(*t):TemporalDrain{};
}
Status Fusion::submit(const Measurement& m){
    if(!temporal_.empty())return Status::pending_measurements;
    if(temporal_.options().policy==TemporalPolicy::reorder&&temporal_.closed(m.stamp))return Status::out_of_order;
    return submit_impl(m,true);
}
Status Fusion::submit_impl(const Measurement& m,bool record_receipt) {
    auto it=sources_.find(m.source.id);
    if(it==sources_.end()) return Status::unknown_source;
    auto& e=it->second;
    auto reject=[&](Status s){return reject_input(e,s);};
    if(m.source.generation!=e.diag.source.generation) return reject(Status::stale_generation);
    if(!e.config.enabled) return reject(Status::disabled);
    if(record_receipt)note_receipt(e,m);
    if(m.start_stamp){
        const auto d=backend_->descriptor(e.config);if(!d||
           (d->time==ObservationTime::process_interval?!backend_->temporal_capabilities().process_intervals:!backend_->temporal_capabilities().joint_intervals))return reject(Status::unsupported);
        if(e.interval_floor&&*m.start_stamp<*e.interval_floor)return reject(Status::history_unavailable);
        if(e.config.max_interval_ns&&static_cast<long double>(m.stamp)-*m.start_stamp>*e.config.max_interval_ns)return reject(Status::time_gap);
    }
    const auto model_descriptor=backend_->descriptor(e.config);
    if(!valid_measurement(m,model_descriptor)) return reject(Status::invalid_measurement);
    auto evidence_status=evidence_ledger_.check(m);
    if(evidence_status!=Status::ok)return reject(evidence_status);
    for(const auto& id:m.evidence_ids){
        auto owner=evidence_ledger_.owner(id.stream);
        if(owner&&*owner!=m.source.id){
            auto active=sources_.find(*owner);
            if(active!=sources_.end()&&active->second.config.enabled)return reject(Status::correlated_evidence);
        }
    }
    const auto previous=e.diag.last_accepted_stamp;
    const bool late=cursor_&&m.stamp<*cursor_;
    if((!late||(!replay_enabled()&&!fixed_lag_enabled()))&&e.last_sequence&&m.sequence<=*e.last_sequence)return reject(Status::duplicate);
    if(late&&!replay_enabled()&&!fixed_lag_enabled())return reject(Status::out_of_order);
    if(late&&fixed_lag_enabled()&&e.interval_floor&&m.stamp<*e.interval_floor)return reject(Status::history_unavailable);
    auto tf=transforms_->lookup(base_,e.config.sensor_frame,m.stamp);
    if(!tf || !valid_transform(*tf)) return reject(Status::missing_transform);
    std::optional<Transform> start;
    if(m.start_stamp) {
        start=transforms_->lookup(base_,e.config.sensor_frame,*m.start_stamp);
        if(!start || !valid_transform(*start)) return reject(Status::missing_transform);
    }
    std::optional<MountTwist> mount_twist;
    if(model_descriptor&&model_descriptor->requires_mount_twist){
        mount_twist=transforms_->lookup_mount_twist(base_,e.config.sensor_frame,m.stamp);
        if(!mount_twist||mount_twist->stamp!=m.stamp||
           !std::all_of(mount_twist->linear.begin(),mount_twist->linear.end(),[](double x){return std::isfinite(x);})||
           !std::all_of(mount_twist->angular.begin(),mount_twist->angular.end(),[](double x){return std::isfinite(x);}))
            return reject(Status::missing_transform);
    }
    if(!late)close_cross_before(m.stamp);
    // Conservative single inflation: do not multiply independent-check and
    // intrinsic/fused-NIS penalties for potentially overlapping evidence.
    ResolvedMeasurement resolved{m,e.config,*tf,start,std::max(e.diag.adaptive_noise_scale,1./e.diag.trust)};
    resolved.mount_twist=mount_twist;
    if(e.config.uncertainty&&e.config.health_policy&&!e.evidence.empty()){
        auto context=std::make_shared<UncertaintyContext>();
        for(const auto& schema:e.config.health_policy->schemas){
            auto q=e.evidence.find(schema.metric);
            if(q!=e.evidence.end()&&evidence_state(q->second,schema,m.stamp,m.sequence,m.stamp)==EvidenceState::valid)
                context->evidence.push_back(q->second);
        }
        if(!context->evidence.empty())resolved.uncertainty_context=std::move(context);
    }
    e.diag.last_applied_noise_scale=e.config.noise_scale*resolved.adaptive_noise_scale;
    UpdateReport report;
    auto record_innovation=[&]{
        if(e.config.report_uncertainty){
            e.diag.last_observation_noise=report.observation_noise;e.diag.last_noise_stamp=m.stamp;
            e.diag.last_noise_observation_sequence=m.sequence;e.diag.last_noise_status=report.status;
        }
        if(e.config.report_innovation||e.config.innovation_gate_nis||(e.config.adaptive_noise&&e.config.adaptive_noise->baseline_nis)){
            e.diag.last_innovation=report.innovation;e.diag.last_baseline_innovation=report.baseline_innovation;
            e.diag.last_innovation_stamp=m.stamp;e.diag.last_innovation_sequence=m.sequence;
        }
    };
    if(late){
        const auto s=fixed_lag_enabled()?graph_late(resolved,report):replay_late(resolved,report);
        record_innovation();
        if(s!=Status::ok)return reject(s);
        // Historic input is not a new independent trust vote. Keep the latest live comparison sample.
        if(!e.last_sequence||m.sequence>*e.last_sequence)e.last_sequence=m.sequence;
        if(!e.diag.last_accepted_stamp||m.stamp>*e.diag.last_accepted_stamp)e.diag.last_accepted_stamp=m.stamp;
    }else{
        std::shared_ptr<const IBackendCheckpoint> before;
        if(replay_enabled()){before=backend_->checkpoint();if(!before)return reject(Status::unsupported);}
        report=backend_->update_report(resolved);record_innovation();
        update_adaptive_noise(e,m,report);
        if(report.status==Status::ok||report.status==Status::outlier)cache_cross_sample(e,resolved);
        if(report.status!=Status::ok)return reject(report.status);
        cursor_=m.stamp;e.last_sequence=m.sequence;e.diag.last_accepted_stamp=m.stamp;
        if(before||fixed_lag_enabled()){history_.push_back({m.stamp,std::move(resolved),std::move(before)});trim_history();}
    }
    evidence_ledger_.commit(m);
    ++e.diag.accepted;e.diag.last_status=Status::ok;if(!late||!fixed_lag_enabled())accept_health(e,m.stamp,previous);
    if(late||(backend_->temporal_capabilities().fixed_lag&&m.start_stamp)){
        local_pose_history_.clear(); // historical published samples superseded by native interval/late update or replay
        if(global_alignment_)global_alignment_->reset(*cursor_,timeline_epoch_,true);
    }
    record_local_pose();return Status::ok;
}
Status Fusion::advance(Stamp stamp) {
    if(!temporal_.empty())return Status::pending_measurements;
    if(cursor_ && stamp<*cursor_) return Status::out_of_order;
    if(cursor_&&stamp==*cursor_)return Status::ok;
    close_cross_before(stamp);
    std::shared_ptr<const IBackendCheckpoint> before;
    if(replay_enabled()){before=backend_->checkpoint();if(!before)return Status::unsupported;}
    auto s=backend_->advance(stamp);
    if(s==Status::ok){
        cursor_=stamp;
        if(before){history_.push_back({stamp,{},std::move(before)});trim_history();}
        else if(fixed_lag_enabled())trim_history();
        record_local_pose();
    }
    return s;
}
void Fusion::invalidate_history(){
    history_.clear();history_floor_=cursor_;history_floor_sequences_.clear();
    if(replay_enabled()||fixed_lag_enabled())for(const auto& entry:sources_)history_floor_sequences_.emplace(entry.first,entry.second.last_sequence);
}
void Fusion::trim_history(){
    const auto& o=temporal_.options();
    std::size_t count=0;
    while(count<history_.size()&&(history_.size()-count>o.capacity||
          (cursor_&&static_cast<long double>(*cursor_)-history_[count].stamp>o.replay_window_ns))){
        const auto& e=history_[count];
        history_floor_=e.stamp;
        if(e.observation)history_floor_sequences_[e.observation->measurement.source.id]=e.observation->measurement.sequence;
        ++count;
    }
    if(count)history_.erase(history_.begin(),history_.begin()+count);
}
Status Fusion::graph_late(const ResolvedMeasurement& resolved,UpdateReport& report){
    const auto& m=resolved.measurement;
    const auto& opts=temporal_.options();
    if(!cursor_||(history_floor_&&m.stamp<=*history_floor_)||
       static_cast<long double>(*cursor_)-m.stamp>opts.replay_window_ns)
        return Status::history_unavailable;
    if(m.start_stamp&&((history_floor_&&*m.start_stamp<*history_floor_)||
       static_cast<long double>(*cursor_)-*m.start_stamp>opts.replay_window_ns))return Status::history_unavailable;
    const auto floor=history_floor_sequences_.find(m.source.id);
    if(floor!=history_floor_sequences_.end()&&floor->second&&m.sequence<=*floor->second)return Status::duplicate;
    std::size_t at=0;
    while(at<history_.size()&&history_[at].stamp<=m.stamp)++at;
    for(std::size_t i=0;i<history_.size();++i){
        if(!history_[i].observation)continue;
        const auto& old=history_[i].observation->measurement;
        if(old.source.id!=m.source.id||old.source.generation!=m.source.generation)continue;
        if(old.sequence==m.sequence)return Status::duplicate;
        if((i<at&&old.sequence>m.sequence)||(i>=at&&old.sequence<m.sequence))return Status::out_of_order;
    }
    // Prepare bounded identity history before touching the graph. No checkpoint
    // history or numerical replay: the backend inserts one native factor.
    auto candidate=history_;
    candidate.insert(candidate.begin()+at,HistoryEvent{m.stamp,resolved,{}});
    report=backend_->update_late_report(resolved);
    if(report.status!=Status::ok)return report.status;
    if(backend_->snapshot().stamp!=*cursor_)throw std::logic_error("native late backend changed live stamp");
    history_.swap(candidate);trim_history();return Status::ok;
}
Status Fusion::replay_late(const ResolvedMeasurement& resolved,UpdateReport& report){
    const auto& m=resolved.measurement;
    if(!cursor_||history_.empty()||(history_floor_&&m.stamp<=*history_floor_)||
       static_cast<long double>(*cursor_)-m.stamp>temporal_.options().replay_window_ns)
        return Status::history_unavailable;
    auto floor=history_floor_sequences_.find(m.source.id);
    if(floor!=history_floor_sequences_.end()&&floor->second&&m.sequence<=*floor->second)return Status::duplicate;
    // Within equal-stamp groups preserve prior arrival order; late insert follows
    // already accepted equal-time corrections. Same-source sequence must remain monotonic.
    std::size_t at=0;
    while(at<history_.size()&&history_[at].stamp<=m.stamp)++at;
    if(at==history_.size())return Status::history_unavailable;
    for(std::size_t i=0;i<history_.size();++i){
        if(!history_[i].observation)continue;
        const auto& old=history_[i].observation->measurement;
        if(old.source.id!=m.source.id||old.source.generation!=m.source.generation)continue;
        if(old.sequence==m.sequence)return Status::duplicate;
        if((i<at&&old.sequence>m.sequence)||(i>=at&&old.sequence<m.sequence))return Status::out_of_order;
    }
    auto current=backend_->checkpoint();
    if(!current||!history_[at].before)return Status::unsupported;
    auto candidate=history_;
    candidate.insert(candidate.begin()+at,HistoryEvent{m.stamp,resolved,history_[at].before});
    if(backend_->restore(*history_[at].before)!=Status::ok)return Status::numerical_failure;
    auto rollback=[&](Status s){
        // Checkpoint contract: restoration of a self-generated token cannot fail.
        if(backend_->restore(*current)!=Status::ok)throw std::logic_error("backend violated checkpoint restore contract");
        return s;
    };
    try{
        for(std::size_t i=at;i<candidate.size();++i){
            auto& e=candidate[i];e.before=backend_->checkpoint();
            if(!e.before)return rollback(Status::unsupported);
            Status s;
            if(i==at){report=backend_->update_report(*e.observation);s=report.status;}
            else s=e.observation?backend_->update(*e.observation):backend_->advance(e.stamp);
            if(s!=Status::ok)return rollback(s);
        }
    }catch(...){rollback(Status::numerical_failure);throw;}
    history_.swap(candidate);trim_history();return Status::ok;
}
ProvenanceRelation Fusion::relation(const SourceId& a,const SourceId& b)const{
    auto x=sources_.find(a),y=sources_.find(b);
    if(x==sources_.end()||y==sources_.end())return ProvenanceRelation::unknown;
    return provenance_relation(a,x->second.lineage,b,y->second.lineage);
}
void Fusion::close_cross_before(Stamp stamp){
    if(cross_group_&&stamp>*cross_group_)evaluate_trust(*cross_group_);
}
void Fusion::cache_cross_sample(Entry& e,const ResolvedMeasurement& m){
    // Keep the existing pair diagnostic even when no cross policy is selected.
    if(e.cross_sample_sequence&&m.measurement.sequence<=*e.cross_sample_sequence)return;
    e.cross_sample_sequence=m.measurement.sequence;
    e.latest_comparable=m;
    if(!cross_closed_||m.measurement.stamp>*cross_closed_)
        cross_group_=m.measurement.stamp;
}
Status Fusion::evaluate_trust(Stamp stamp){
    if(cross_closed_&&stamp<=*cross_closed_)return Status::duplicate;
    if(!cross_group_||stamp!=*cross_group_)return Status::invalid_configuration;
    // Collect decisions before changing any score: prior peer trust snapshot.
    std::vector<IndependentReference> decisions;
    auto compare=[&](const Entry& a,const Entry& b,const CrossValidationPolicy& p){
        PairConsistency invalid;
        auto ad=backend_->descriptor(a.config),bd=backend_->descriptor(b.config);
        if(!ad||!bd||!a.latest_comparable||!b.latest_comparable)return invalid;
        return compare_pair(*a.latest_comparable,*ad,*b.latest_comparable,*bd,
            provenance_relation(a.config.id,a.lineage,b.config.id,b.lineage),p.disagreement_nis,p.components);
    };
    for(const auto& item:sources_){
        const auto& e=item.second;
        if(!e.config.enabled||!e.config.cross_validation||!e.latest_comparable||
           e.latest_comparable->measurement.stamp!=stamp)continue;
        const auto& p=*e.config.cross_validation;
        IndependentReference out{item.first,{},stamp,CrossState::insufficient};
        std::vector<const Entry*> peers;
        for(const auto& id:p.peers){
            auto it=sources_.find(id);
            if(it==sources_.end())continue;
            const auto& peer=it->second;
            if(!peer.config.enabled||peer.diag.trust<p.minimum_peer_trust||
               peer.diag.health!=SourceHealth::healthy||peer.diag.last_accepted_stamp!=stamp||
               peer.diag.last_status!=Status::ok||!peer.latest_comparable||
               peer.latest_comparable->measurement.stamp!=stamp)continue;
            if(peer.config.health_policy){
                bool ready=true;
                for(const auto& q:evidence_at(id,stamp))if(q.required&&q.state!=EvidenceState::valid)ready=false;
                if(!ready)continue;
            }
            const auto pair=compare(e,peer,p);
            if(!pair.nis)continue;
            peers.push_back(&peer);out.peers.push_back(id);
        }
        if(peers.size()>=2){
            bool independent=true,coherent=true,good=true,bad=true;
            for(std::size_t i=0;i<peers.size();++i){
                const auto pair=compare(e,*peers[i],p);
                good=good&&pair.nis&&*pair.nis<=p.agreement_nis;
                bad=bad&&pair.nis&&*pair.nis>=p.disagreement_nis;
                for(std::size_t j=0;j<i;++j){
                    auto support=compare(*peers[i],*peers[j],p);
                    independent=independent&&support.nis.has_value();
                    coherent=coherent&&support.nis&&*support.nis<=p.agreement_nis;
                }
            }
            if(!independent)out.state=CrossState::insufficient;
            else if(!coherent)out.state=CrossState::ambiguous;
            else if(bad)out.state=CrossState::inconsistent;
            else if(good&&e.diag.noise_signal!=NoiseSignal::bad)out.state=CrossState::consistent;
            else out.state=CrossState::ambiguous;
        }
        decisions.push_back(std::move(out));
    }
    for(const auto& result:decisions){
        auto& e=sources_.at(result.source);
        e.diag.last_cross_stamp=stamp;e.diag.cross_peers=result.peers;
        apply_cross_validation(e.diag,*e.config.cross_validation,result.state);
    }
    cross_closed_=stamp;cross_group_.reset();return Status::ok;
}
SourceBeliefQuery Fusion::source_belief_at(const SourceId& id,Stamp stamp,const FrameId& frame,const FrameId& subject)const{
    auto it=sources_.find(id);
    if(it==sources_.end())return {Status::unknown_source,{}};
    const auto& e=it->second;
    if(!e.config.enabled)return {Status::disabled,{}};
    if(!e.config.belief_provider)return {};
    auto q=e.config.belief_provider->belief_at(e.diag.source,stamp);
    if(q.status!=Status::ok)return {q.status,{}};
    if(!q.belief||!valid_source_belief(*q.belief))return {Status::invalid_measurement,{}};
    const auto& b=*q.belief;
    if(b.source.id!=id||b.source.generation!=e.diag.source.generation)return {Status::stale_generation,{}};
    if(b.estimate_stamp!=stamp||b.frame!=frame||b.subject_frame!=subject)return {Status::invalid_measurement,{}};
    if(static_cast<long double>(stamp)-b.acquisition_stamp>e.config.belief_horizon_ns)return {Status::time_gap,{}};
    return q;
}
PairConsistency Fusion::compare_sources(const SourceId& a,const SourceId& b,double threshold)const{
    PairConsistency out;out.relation=relation(a,b);
    auto x=sources_.find(a),y=sources_.find(b);
    if(x==sources_.end()||y==sources_.end()||!x->second.config.enabled||!y->second.config.enabled)return out;
    if(out.relation!=ProvenanceRelation::declared_independent){out.state=PairState::not_independent;return out;}
    if(!x->second.latest_comparable||!y->second.latest_comparable)return out;
    auto ad=backend_->descriptor(x->second.config),bd=backend_->descriptor(y->second.config);
    if(!ad||!bd){out.state=PairState::incompatible;return out;}
    return compare_pair(*x->second.latest_comparable,*ad,*y->second.latest_comparable,*bd,out.relation,threshold);
}
Status Fusion::configure_pose_history(PoseHistoryOptions o){
    if(o.capacity&&backend_->local_reference_frame().empty())return Status::unsupported;
    if(auto c=backend_->capabilities();o.capacity&&c&&(std::find(c->outputs.begin(),c->outputs.end(),BackendOutput::spatial_observability)!=c->outputs.end()||std::find(c->outputs.begin(),c->outputs.end(),BackendOutput::inertial_status)!=c->outputs.end()))
        return Status::unsupported; // existing history interpolator is planar only
    const auto s=local_pose_history_.configure(o);
    if(s==Status::ok)record_local_pose();
    return s;
}
void Fusion::record_local_pose(){
    if(!local_pose_history_.enabled()||!cursor_)return;
    auto e=backend_->snapshot();
    if(e.stamp!=*cursor_){local_pose_history_.clear();return;}
    LocalPoseSample s{e.stamp,timeline_epoch_,backend_->local_reference_frame(),base_,e.odom_from_base,
        e.pose_covariance,e.local_valid,e.trajectory_gap,false};
    if(local_pose_history_.append(std::move(s))!=Status::ok)local_pose_history_.clear();
}
LocalPoseSample Fusion::local_sample(const Estimate& e)const{
    return {e.stamp,timeline_epoch_,backend_->local_reference_frame(),base_,e.odom_from_base,
        e.pose_covariance,e.local_valid,e.trajectory_gap,false};
}
LocalPoseQuery Fusion::local_for_global(Stamp t)const{
    if(!cursor_||t>*cursor_)return {Status::history_unavailable,{}};
    if(t==*cursor_)return {Status::ok,local_sample(backend_->snapshot())};
    return local_pose_history_.at(t);
}
Status Fusion::configure_global_alignment(std::unique_ptr<GlobalAlignment> alignment){
    if(alignment&&backend_->local_reference_frame().empty())return Status::unsupported;
    if(auto c=backend_->capabilities();alignment&&c&&(std::find(c->outputs.begin(),c->outputs.end(),BackendOutput::spatial_observability)!=c->outputs.end()||std::find(c->outputs.begin(),c->outputs.end(),BackendOutput::inertial_status)!=c->outputs.end()))
        return Status::unsupported; // do not project a spatial pose into planar alignment
    global_alignment_=std::move(alignment);return Status::ok;
}
Status Fusion::submit_global_pose(AbsolutePlanarPose z,bool relocalize){
    if(!global_alignment_)return Status::unsupported;
    if(z.timeline_epoch!=timeline_epoch_)return Status::stale_generation;
    if(!temporal_.empty())return Status::pending_measurements;
    auto l=local_for_global(z.stamp);if(l.status!=Status::ok)return l.status;
    auto tf=transforms_->lookup(base_,z.sensor_frame,z.stamp);
    if(!tf||!valid_transform(*tf))return Status::missing_transform;
    z.base_from_sensor=*tf;
    return relocalize?global_alignment_->relocalize(z,*l.pose):global_alignment_->update(z,*l.pose);
}
Status Fusion::submit_global_posterior(const GlobalPosterior& p,const GlobalSelectionOptions& o,
                                       const EvidenceId& id,bool relocalize){
    if(!global_alignment_)return Status::unsupported;
    if(p.timeline_epoch!=timeline_epoch_)return Status::stale_generation;
    if(!temporal_.empty())return Status::pending_measurements;
    auto l=local_for_global(p.stamp);if(l.status!=Status::ok)return l.status;
    return global_alignment_->update(p,*l.pose,o,id,relocalize);
}
Status Fusion::submit_global_position(AbsolutePlanarPosition z){
    if(!global_alignment_)return Status::unsupported;
    if(z.timeline_epoch!=timeline_epoch_)return Status::stale_generation;
    if(!temporal_.empty())return Status::pending_measurements;
    auto l=local_for_global(z.stamp);if(l.status!=Status::ok)return l.status;
    auto tf=transforms_->lookup(base_,z.sensor_frame,z.stamp);
    if(!tf||!valid_transform(*tf))return Status::missing_transform;
    z.base_from_sensor=*tf;return global_alignment_->update(z,*l.pose);
}
Status Fusion::reset_global_alignment(){
    if(!global_alignment_)return Status::unsupported;
    global_alignment_->reset(cursor_.value_or(0),timeline_epoch_);return Status::ok;
}
AnchorQuery Fusion::global_anchor_at(Stamp t)const{
    if(!global_alignment_)return {Status::unsupported,{}};
    return global_alignment_->anchor_at(t,timeline_epoch_);
}
GlobalPoseQuery Fusion::global_pose_at(Stamp t)const{
    if(!global_alignment_)return {Status::unsupported,{}};
    auto l=local_for_global(t);if(l.status!=Status::ok)return {l.status,{}};
    return global_alignment_->compose(*l.pose);
}
std::optional<GlobalCorrectionEvent> Fusion::last_global_correction()const{
    return global_alignment_?global_alignment_->last_event():std::nullopt;
}
void Fusion::decorate_global(Estimate& e)const{
    e.timeline_epoch=timeline_epoch_;
    if(!global_alignment_)return;
    e.global_valid=false;e.map_from_odom.reset();
    if(!cursor_)return;
    auto a=global_alignment_->anchor_at(e.stamp,timeline_epoch_);
    if(a.status!=Status::ok)return;
    auto g=compose_global_pose(a.anchor,local_sample(e));
    if(g.status==Status::ok&&g.pose&&g.pose->valid){e.global_valid=true;e.map_from_odom=a.anchor->map_from_odom;}
}
Estimate Fusion::snapshot() const {auto e=backend_->snapshot();decorate_global(e);return e;}
Status Fusion::accumulate_lateral_drift(double sigma,double dtau){
    if(!std::isfinite(sigma)||sigma<0.||!std::isfinite(dtau)||dtau<0.)return Status::invalid_measurement;
    if(replay_enabled()||fixed_lag_enabled())return Status::unsupported;
    if(dtau==0.||sigma==0.)return Status::ok;
    const auto e=backend_->snapshot();
    if(!e.stamp)return Status::uninitialized;
    const auto& q=e.odom_from_base.rotation_xyzw;
    const double yaw=std::atan2(2.*(q[3]*q[2]+q[0]*q[1]),1.-2.*(q[1]*q[1]+q[2]*q[2]));
    const std::array<double,2> m{drift_m_[0]-std::sin(yaw)*dtau,drift_m_[1]+std::cos(yaw)*dtau};
    const double s2=sigma*sigma;
    const std::array<double,4> target{s2*m[0]*m[0],s2*m[0]*m[1],s2*m[0]*m[1],s2*m[1]*m[1]};
    const std::array<double,4> delta{target[0]-drift_block_[0],target[1]-drift_block_[1],
                                     target[2]-drift_block_[2],target[3]-drift_block_[3]};
    const auto s=backend_->adjust_position_covariance(delta);
    if(s!=Status::ok)return s;
    lateral_variance_added_+=(target[0]+target[3])-(drift_block_[0]+drift_block_[3]);  // trace (m^2)
    drift_m_=m;drift_block_=target;
    return Status::ok;
}
Status Fusion::add_lateral_position_variance(double variance_m2){
    if(!std::isfinite(variance_m2)||variance_m2<0.)return Status::invalid_measurement;
    if(replay_enabled()||fixed_lag_enabled())return Status::unsupported;
    if(variance_m2==0.)return Status::ok;
    const auto e=backend_->snapshot();
    if(!e.stamp)return Status::uninitialized;
    const auto& q=e.odom_from_base.rotation_xyzw;
    const double yaw=std::atan2(2.*(q[3]*q[2]+q[0]*q[1]),1.-2.*(q[1]*q[1]+q[2]*q[2]));
    const double nx=-std::sin(yaw),ny=std::cos(yaw);   // body +y (lateral) in the reference frame
    const auto s=backend_->add_position_variance({variance_m2*nx*nx,variance_m2*nx*ny,variance_m2*nx*ny,variance_m2*ny*ny});
    if(s==Status::ok)lateral_variance_added_+=variance_m2;
    return s;
}
EstimateQuery Fusion::predict_at(Stamp stamp)const{auto q=backend_->predict_at(stamp);if(q.estimate)decorate_global(*q.estimate);return q;}
TrajectoryQuery Fusion::predict_trajectory(Stamp horizon,Stamp step)const{auto q=backend_->predict_trajectory(horizon,step);for(auto& e:q.estimates)decorate_global(e);return q;}
std::vector<SourceDiagnostics> Fusion::diagnostics() const {
    std::vector<SourceDiagnostics> out;
    for(const auto& item:sources_) out.push_back(item.second.diag);
    return out;
}
std::vector<SourceDiagnostics> Fusion::diagnostics_at(Stamp now)const{
    std::vector<SourceDiagnostics> out;out.reserve(sources_.size());
    for(const auto& entry:sources_){
        const auto& e=entry.second;auto d=e.diag;
        auto age=[now](Stamp t){return static_cast<double>((static_cast<long double>(now)-t)*1e-9L);};
        if(d.last_arrival_stamp)d.arrival_age_s=age(*d.last_arrival_stamp);
        if(d.last_accepted_stamp)d.accepted_age_s=age(*d.last_accepted_stamp);
        if(!d.enabled)d.freshness=Freshness::disabled;
        else if(!d.last_accepted_stamp)d.freshness=Freshness::unknown;
        else if(now<*d.last_accepted_stamp)d.freshness=Freshness::future_stamp;
        else if(e.config.freshness_timeout_ns)
            d.freshness=(static_cast<long double>(now)-*d.last_accepted_stamp>*e.config.freshness_timeout_ns)?Freshness::stale:Freshness::fresh;
        if(d.freshness==Freshness::stale&&d.health!=SourceHealth::rejected){d.health=SourceHealth::degraded;d.health_reason=HealthReason::timeout;}
        if(d.freshness==Freshness::future_stamp&&d.health!=SourceHealth::rejected){d.health=SourceHealth::degraded;d.health_reason=HealthReason::clock_anomaly;}
        if(d.enabled&&d.health==SourceHealth::healthy&&e.config.health_policy){
            for(const auto& q:evidence_at(entry.first,now))
                if(q.required&&q.state!=EvidenceState::valid){d.health=SourceHealth::degraded;d.health_reason=HealthReason::required_evidence;break;}
        }
        out.push_back(std::move(d));
    }
    return out;
}
} // namespace odom
