#include "odom/temporal_coordinator.hpp"
#include <limits>
#include <algorithm>
#include <utility>
namespace odom {
Status TemporalCoordinator::configure(const TemporalOptions& o){
    if(!o.capacity||o.capacity>65536||o.reorder_window_ns<0)return Status::invalid_configuration;
    if((o.policy==TemporalPolicy::rewind_and_replay||o.policy==TemporalPolicy::fixed_lag)&&(o.capacity>4096||o.replay_window_ns<=0||o.replay_window_ns>60000000000LL))return Status::invalid_configuration;
    if(o.policy!=TemporalPolicy::reject_late&&o.policy!=TemporalPolicy::reorder&&o.policy!=TemporalPolicy::rewind_and_replay&&o.policy!=TemporalPolicy::fixed_lag)return Status::unsupported;
    if(!queue_.empty())return Status::pending_measurements;
    options_=o;newest_.reset();closed_.reset();return Status::ok;
}
Status TemporalCoordinator::enqueue(Measurement m){
    if(options_.policy!=TemporalPolicy::reorder)return Status::unsupported;
    if(closed(m.stamp))return Status::out_of_order;
    Key key{m.stamp,m.source.id,m.source.generation,m.sequence};
    // Same identity at a different stamp is still a duplicate.
    for(const auto& entry:queue_){
        const auto& x=entry.second;
        if(x.source.id==m.source.id&&x.source.generation==m.source.generation&&x.sequence==m.sequence)
            return Status::duplicate;
    }
    if(queue_.size()>=options_.capacity)return Status::queue_overflow;
    const auto stamp=m.stamp;queue_.emplace(std::move(key),std::move(m));
    if(!newest_||stamp>*newest_)newest_=stamp;
    return Status::queued;
}
std::optional<Stamp> TemporalCoordinator::ready_watermark()const noexcept{
    if(!newest_)return std::nullopt;
    if(*newest_<std::numeric_limits<Stamp>::min()+options_.reorder_window_ns)return std::nullopt;
    return *newest_-options_.reorder_window_ns;
}
std::vector<Measurement> TemporalCoordinator::take_until(Stamp through){
    if(closed_&&through<*closed_)return {};
    std::vector<Measurement> out;out.reserve(queue_.size());
    auto it=queue_.begin();
    while(it!=queue_.end()&&std::get<0>(it->first)<=through){
        out.push_back(std::move(it->second));it=queue_.erase(it);
    }
    closed_=through;return out;
}
void TemporalCoordinator::reset_epoch()noexcept{queue_.clear();newest_.reset();closed_.reset();}
std::size_t TemporalCoordinator::discard(const SourceHandle& h){
    std::size_t count=0;
    for(auto it=queue_.begin();it!=queue_.end();){
        const auto& s=it->second.source;
        if(s.id==h.id&&s.generation==h.generation){it=queue_.erase(it);++count;}
        else ++it;
    }
    // Preserve the watermark of observations already received, even if discarded.
    return count;
}
}
