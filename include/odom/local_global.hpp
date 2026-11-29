#pragma once
#include "odom/types.hpp"
#include <deque>
#include <map>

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

// Absolute pose of a mounted sensor, expressed in map, at acquisition time.
// Covariance is row-major x/y/yaw in map coordinates; mounting TF is known
// and resolved at acquisition by the caller (no implicit calibration).
struct AbsolutePlanarPose {
    Stamp stamp{};
    std::uint64_t timeline_epoch{};
    FrameId map_frame,sensor_frame;
    Transform map_from_sensor,base_from_sensor;
    std::array<double,9> covariance{};
    EvidenceId evidence; // stable producer stream, epoch and sequence
};
struct AnchorQuery {
    Status status{Status::uninitialized};
    std::optional<GlobalAnchor> anchor;
};
AnchorQuery normalize_absolute_pose(const AbsolutePlanarPose&,const LocalPoseSample&);

class IPlanarFilter;
struct AlignmentOptions {
    Stamp max_anchor_age_ns{5000000000LL};
};
// Separate estimator of map->odom. Uses an explicitly supplied numerical
// Gaussian backend; never feeds corrections into local odometry. Serialized.
class GlobalAlignment {
public:
    explicit GlobalAlignment(std::unique_ptr<const IPlanarFilter>,AlignmentOptions={});
    ~GlobalAlignment();
    GlobalAlignment(const GlobalAlignment&)=delete;
    GlobalAlignment& operator=(const GlobalAlignment&)=delete;
    Status update(const AbsolutePlanarPose&,const LocalPoseSample&);
    AnchorQuery anchor_at(Stamp,std::uint64_t timeline_epoch)const;
    GlobalPoseQuery compose(const LocalPoseSample&)const;
private:
    std::unique_ptr<const IPlanarFilter> filter_;
    AlignmentOptions options_;
    std::optional<GlobalAnchor> anchor_;
    std::map<std::string,EvidenceId> watermarks_;
};
}
