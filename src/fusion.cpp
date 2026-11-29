#include "odom/fusion.hpp"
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
    if(d&&!matches_descriptor(m,*d))return false;
    if (m.value.empty() || m.value.size()>64 || !n || n > 64 || m.covariance.size() != n*n ||
        !finite(m.value) || !finite(m.covariance) ||
        (m.start_stamp && *m.start_stamp > m.stamp)) return false;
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
        std::isfinite(c.noise_scale)&&c.noise_scale>0.&&(!c.freshness_timeout_ns||*c.freshness_timeout_ns>0);
}
bool same_config(const SourceConfig& a,const SourceConfig& b){
    return a.id==b.id&&a.model==b.model&&a.sensor_frame==b.sensor_frame&&a.reference_frame==b.reference_frame&&
        a.target==b.target&&a.enabled==b.enabled&&a.noise_scale==b.noise_scale&&
        a.rigid_mount==b.rigid_mount&&a.uncertainty==b.uncertainty&&a.freshness_timeout_ns==b.freshness_timeout_ns;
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
}
Status Fusion::configure_sources(const std::vector<SourceConfig>& configs){
    std::map<SourceId,Entry> candidate;
    auto generation=next_generation_;
    bool changed=configs.size()!=sources_.size();
    for(const auto& c:configs){
        if(!valid_config(c)||candidate.count(c.id))return Status::invalid_configuration;
        if(!backend_->supports(c))return Status::unsupported;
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
        candidate.emplace(c.id,Entry{c,d,std::nullopt});changed=true;
    }
    if(!changed)return Status::ok;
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
            auto count=temporal_.discard(entry.second.diag.source);
            if(next!=candidate.end())next->second.diag.queued_discarded=entry.second.diag.queued_discarded+count;
        }
    }
    sources_.swap(candidate);next_generation_=generation;++config_revision_;
    return Status::ok;
}
Status Fusion::reset_source(const SourceId& id){
    auto it=sources_.find(id);
    if(it==sources_.end())return Status::unknown_source;
    if(next_generation_==std::numeric_limits<std::uint64_t>::max()||
       config_revision_==std::numeric_limits<std::uint64_t>::max())return Status::invalid_configuration;
    attached_.erase(id);
    auto& e=it->second;
    e.diag.queued_discarded+=temporal_.discard(e.diag.source);
    e.diag.source.generation=next_generation_++;
    e.last_sequence.reset();e.diag.last_accepted_stamp.reset();e.diag.last_status=Status::ok;
    e.diag.last_received_stamp.reset();e.diag.latest_acquisition_stamp.reset();e.diag.last_arrival_stamp.reset();
    ++config_revision_;
    return Status::ok;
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
    for(auto& event:batch.events)if(event.status==Status::ok&&event.observation)
        event.status=ingest(*event.observation);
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
    // Replay/fixed-lag are explicit unsupported until their engine paths exist.
    return temporal_.configure(o);
}
Status Fusion::ingest(const Measurement& m){
    if(temporal_.options().policy==TemporalPolicy::reject_late)return submit(m);
    auto it=sources_.find(m.source.id);
    if(it==sources_.end())return Status::unknown_source;
    auto& e=it->second;
    auto reject=[&](Status s){++e.diag.rejected;e.diag.last_status=s;return s;};
    if(m.source.generation!=e.diag.source.generation)return reject(Status::stale_generation);
    if(!e.config.enabled)return reject(Status::disabled);
    note_receipt(e,m);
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
    auto reject=[&](Status s){++e.diag.rejected; e.diag.last_status=s; return s;};
    if(m.source.generation!=e.diag.source.generation) return reject(Status::stale_generation);
    if(!e.config.enabled) return reject(Status::disabled);
    if(record_receipt)note_receipt(e,m);
    if(!valid_measurement(m,backend_->descriptor(e.config))) return reject(Status::invalid_measurement);
    if(e.last_sequence && m.sequence<=*e.last_sequence) return reject(Status::duplicate);
    if(cursor_ && m.stamp<*cursor_) return reject(Status::out_of_order);
    auto tf=transforms_->lookup(base_,e.config.sensor_frame,m.stamp);
    if(!tf || !valid_transform(*tf)) return reject(Status::missing_transform);
    std::optional<Transform> start;
    if(m.start_stamp) {
        start=transforms_->lookup(base_,e.config.sensor_frame,*m.start_stamp);
        if(!start || !valid_transform(*start)) return reject(Status::missing_transform);
    }
    ResolvedMeasurement resolved{m,e.config,*tf,start};
    const auto s=backend_->update(resolved);
    if(s!=Status::ok) return reject(s);
    cursor_=m.stamp;
    e.last_sequence=m.sequence;
    ++e.diag.accepted; e.diag.last_accepted_stamp=m.stamp; e.diag.last_status=Status::ok;
    return Status::ok;
}
Status Fusion::advance(Stamp stamp) {
    if(!temporal_.empty())return Status::pending_measurements;
    if(cursor_ && stamp<*cursor_) return Status::out_of_order;
    auto s=backend_->advance(stamp);
    if(s==Status::ok) cursor_=stamp;
    return s;
}
Estimate Fusion::snapshot() const {return backend_->snapshot();}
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
        out.push_back(std::move(d));
    }
    return out;
}
} // namespace odom
