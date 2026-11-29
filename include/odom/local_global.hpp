#pragma once
#include "odom/types.hpp"
#include "odom/global_hypotheses.hpp"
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
// Position-only constraint: map sensor x/y = translation + R(yaw)*odom sensor x/y.
// With unknown yaw this is not an independently observed map->odom translation.
struct GlobalPositionConstraint {
    std::array<double,2> map_sensor_xy{},odom_sensor_xy{};
    std::array<double,4> map_covariance{},odom_covariance{};
};
struct GlobalAnchor {
    Stamp stamp{};
    std::uint64_t timeline_epoch{};
    FrameId map_frame,odom_frame,base_frame;
    std::array<bool,3> observed_axes{};
    std::optional<Transform> map_from_odom;
    std::optional<std::array<double,9>> covariance;
    std::optional<Stamp> heading_stamp; // only a full absolute pose refreshes this
    std::optional<GlobalPositionConstraint> position_constraint;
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
struct AbsolutePlanarPosition {
    Stamp stamp{};
    std::uint64_t timeline_epoch{};
    FrameId map_frame,sensor_frame;
    std::array<double,2> map_sensor_xy{};
    Transform base_from_sensor;
    std::array<double,4> covariance{};
    EvidenceId evidence;
};
enum class GlobalCorrectionKind { initialized, filtered, position_only, relocalized, reset, local_history_invalidated };
struct GlobalCorrectionEvent {
    GlobalCorrectionKind kind{GlobalCorrectionKind::reset};
    std::uint64_t revision{},timeline_epoch{};
    Stamp stamp{};
    std::optional<Transform> previous,current;
};
struct AnchorQuery {
    Status status{Status::uninitialized};
    std::optional<GlobalAnchor> anchor;
};
AnchorQuery normalize_absolute_pose(const AbsolutePlanarPose&,const LocalPoseSample&);

// Explicit application-calibrated acceptance policy, no permissive defaults.
// Particle mass is an empirical diagnostic, not a guaranteed probability of
// correct localization. The floor must represent calibrated model/sample error.
struct GlobalSelectionOptions {
    double minimum_mass{},position_radius_m{},yaw_radius_rad{};
    double max_position_std_m{},max_yaw_std_rad{};
    std::size_t minimum_distinct_particles{};
    std::array<double,9> covariance_floor{};
    double max_correction_translation_m{},max_correction_yaw_rad{};
};
struct GlobalSelectionQuery {
    Status status{Status::unsupported};
    std::optional<AbsolutePlanarPose> pose;
    double concentrated_mass{};
};
GlobalSelectionQuery select_global_particle_pose(const GlobalPosterior&,const GlobalSelectionOptions&,const EvidenceId& posterior_revision);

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
    Status update(const AbsolutePlanarPosition&,const LocalPoseSample&);
    // Explicit posterior promotion only, never an implicit local observation.
    Status update(const GlobalPosterior&,const LocalPoseSample&,const GlobalSelectionOptions&,
                  const EvidenceId& posterior_revision,bool relocalize=false);
    Status relocalize(const AbsolutePlanarPose&,const LocalPoseSample&);
    void reset(Stamp,std::uint64_t,bool history_invalidated=false)noexcept;
    const std::optional<GlobalCorrectionEvent>& last_event()const noexcept{return event_;}
    AnchorQuery anchor_at(Stamp,std::uint64_t timeline_epoch)const;
    GlobalPoseQuery compose(const LocalPoseSample&)const;
private:
    std::unique_ptr<const IPlanarFilter> filter_;
    AlignmentOptions options_;
    std::optional<GlobalAnchor> anchor_;
    std::map<std::string,EvidenceId> watermarks_;
    std::optional<GlobalCorrectionEvent> event_;
    std::uint64_t revision_{};
    Status admit(const GlobalAnchor&,const EvidenceId&)const;
    Status accept(GlobalAnchor,const EvidenceId&,GlobalCorrectionKind);
    Status update_full(const AbsolutePlanarPose&,const LocalPoseSample&,bool relocalize);
};
}
