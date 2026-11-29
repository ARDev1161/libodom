#pragma once
#include "odom/types.hpp"
#include <deque>

namespace odom {
struct PoseHistoryOptions {
    std::size_t capacity{}; // zero: disabled, no snapshot overhead on correction
    Stamp max_age_ns{1000000000};
    Stamp max_interpolation_gap_ns{100000000};
};
struct LocalPoseSample {
    Stamp stamp{};
    std::uint64_t timeline_epoch{};
    FrameId odom_frame,base_frame;
    Transform odom_from_base;
    std::optional<std::array<double,36>> covariance;
    bool local_valid{false};
    bool trajectory_gap{false};
    bool interpolated{false};
};
struct LocalPoseQuery {
    Status status{Status::unsupported};
    std::optional<LocalPoseSample> pose;
};
// Serialized, opt-in bounded local history. Interpolation provides geometry
// only: endpoint cross-covariance and between-sample model error are unknown.
class LocalPoseHistory {
public:
    Status configure(PoseHistoryOptions);
    bool enabled()const noexcept{return options_.capacity!=0;}
    std::size_t size()const noexcept{return samples_.size();}
    Status append(LocalPoseSample);
    LocalPoseQuery at(Stamp)const;
    void clear()noexcept{samples_.clear();}
private:
    PoseHistoryOptions options_;
    std::deque<LocalPoseSample> samples_;
};

// Map alignment is not an observation fed into the local estimator.
// Covariance order: translation x/y and yaw in the named reference frame.
// An incomplete anchor cannot publish a full map->odom transform.
struct GlobalAnchor {
    Stamp stamp{};
    std::uint64_t timeline_epoch{};
    FrameId map_frame,odom_frame,base_frame;
    std::array<bool,3> observed_axes{};
    std::optional<Transform> map_from_odom;
    std::optional<std::array<double,9>> covariance;
};
struct GlobalPose {
    Stamp stamp{},anchor_stamp{};
    std::uint64_t timeline_epoch{};
    FrameId map_frame,base_frame;
    Transform map_from_base;
    std::optional<std::array<double,9>> covariance;
    bool valid{false}; // valid full planar composition, not an independent new measurement
};
struct GlobalPoseQuery {
    Status status{Status::uninitialized};
    std::optional<GlobalPose> pose;
};
// Compose a held alignment with a local pose at its timestamp, never mutate
// either. Optional first-order covariance is conservative for unknown
// correlation between the two marginal estimates (not a fusion operation).
GlobalPoseQuery compose_global_pose(const std::optional<GlobalAnchor>&,const LocalPoseSample&);
}
