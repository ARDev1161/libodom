#pragma once
#include "odom/types.hpp"
#include <map>
#include <tuple>

namespace odom {
enum class TemporalPolicy { reject_late, reorder, rewind_and_replay, fixed_lag };
struct TemporalOptions {
    TemporalPolicy policy{TemporalPolicy::reject_late};
    std::size_t capacity{256};
    Stamp reorder_window_ns{50000000};
    Stamp replay_window_ns{1000000000};
};
struct TemporalCapabilities {
    bool delayed_replay{false};
    bool fixed_lag{false};
    bool joint_intervals{false}; // actual two-endpoint joint uncertainty, not merely delayed replay
    bool process_intervals{false}; // contiguous process input, not a joint observation
};
struct TemporalOutcome {
    SourceHandle source;
    Stamp stamp{};
    std::uint64_t sequence{};
    Status status{Status::ok};
};
struct TemporalDrain {
    Status status{Status::ok};
    std::vector<TemporalOutcome> outcomes;
};
// Serialized acquisition-time coordinator. Equal stamps sort by source ID,
// generation and sequence, not callback arrival. Closed watermark is inclusive.
class TemporalCoordinator {
public:
    Status configure(const TemporalOptions&);
    const TemporalOptions& options()const noexcept{return options_;}
    bool empty()const noexcept{return queue_.empty();}
    std::size_t size()const noexcept{return queue_.size();}
    Status enqueue(Measurement);
    std::optional<Stamp> ready_watermark()const noexcept;
    std::vector<Measurement> take_until(Stamp);
    // Removed/replaced source entries are explicitly accounted for by caller.
    std::size_t discard(const SourceHandle&);
    void reset_epoch()noexcept;
    bool closed(Stamp t)const noexcept{return closed_&&t<=*closed_;}
private:
    using Key=std::tuple<Stamp,SourceId,std::uint64_t,std::uint64_t>;
    TemporalOptions options_;
    std::map<Key,Measurement> queue_;
    std::optional<Stamp> newest_,closed_;
};
}
