#pragma once
#include <array>
#include <cstdint>
#include <optional>
#include <memory>
#include <string>
#include <vector>

namespace odom {
using Stamp = std::int64_t; // nanoseconds in a single application clock domain
using SourceId = std::string;
using FrameId = std::string;
struct Transform {
    std::array<double, 3> translation{};
    std::array<double, 4> rotation_xyzw{0,0,0,1};
}; // T_parent_child
enum class Target { local, global, relocalization };
enum class ResetMode { preserve_local_pose, reset_local_origin };
enum class Status {
    ok, invalid_configuration, unknown_source, disabled, stale_generation,
    invalid_measurement, unsupported, missing_transform, out_of_order, duplicate, time_gap, numerical_failure, queue_overflow, queued, pending_measurements, history_unavailable, uninitialized, outlier, correlated_evidence
};
class IUncertaintyModel;
struct SourceHealthPolicy;
struct AdaptiveNoisePolicy;
struct SourceProvenance;
struct CrossValidationPolicy;
struct UncertaintyContext;
class ISourceBeliefProvider;
// Surveyed, fixed geometry in SourceConfig::reference_frame. Its uncertainty
// is NOT estimated by the local Gaussian filter; do not use an uncertain map
// landmark as independent repeated evidence.
struct FixedAnchor {
    std::string id;
    std::array<double,3> position{};
    double yaw{};
    bool operator==(const FixedAnchor& other) const {
        return id==other.id&&position==other.position&&yaw==other.yaw;
    }
    bool operator!=(const FixedAnchor& other) const {return !(*this==other);}
};
struct SourceConfig {
    SourceId id;
    std::string model;
    FrameId sensor_frame;
    FrameId reference_frame;
    Target target{Target::local};
    bool enabled{true};
    double noise_scale{1.0};
    bool rigid_mount{true};
    std::shared_ptr<const IUncertaintyModel> uncertainty; // optional immutable configuration, native covariance if absent
    std::optional<Stamp> freshness_timeout_ns; // caller clock; no implicit threshold
    std::shared_ptr<const SourceHealthPolicy> health_policy;
    bool report_innovation{false};
    std::optional<double> innovation_gate_nis; // explicit threshold in residual dimension, no automatic universal gate
    std::shared_ptr<const AdaptiveNoisePolicy> adaptive_noise;
    std::shared_ptr<const SourceProvenance> provenance;
    std::shared_ptr<const CrossValidationPolicy> cross_validation;
    bool report_uncertainty{false};
    std::shared_ptr<const ISourceBeliefProvider> belief_provider;
    Stamp belief_horizon_ns{1000000000};
    std::optional<Stamp> max_interval_ns; // optional producer-specific duration bound
    std::optional<FixedAnchor> fixed_anchor; // one surveyed anchor per source instance
};
struct SourceHandle { SourceId id; std::uint64_t generation{}; };
struct EvidenceId {
    std::string stream; // stable upstream evidence stream, not transport topic
    std::uint64_t epoch{},sequence{};
};
struct Measurement {
    SourceHandle source;
    Stamp stamp{};
    std::optional<Stamp> start_stamp;
    std::uint64_t sequence{};
    std::vector<double> value;
    std::vector<double> covariance; // row-major; model defines dimensions and tangent space
    std::optional<Stamp> arrival_stamp; // same application clock as acquisition, optional
    std::vector<EvidenceId> evidence_ids; // explicit upstream identities, optional
    bool ambiguous{false}; // producer cannot select one unambiguous observation hypothesis
};
// Relative sensor origin velocity and orientation angular velocity in base axes at acquisition.
struct MountTwist {
    Stamp stamp{};
    std::array<double,3> linear{};
    std::array<double,3> angular{};
};
struct ResolvedMeasurement {
    Measurement measurement;
    SourceConfig config;
    Transform base_from_sensor;
    std::optional<Transform> start_base_from_sensor;
    double adaptive_noise_scale{1.}; // frozen at admission, also used for historical replay
    std::shared_ptr<const UncertaintyContext> uncertainty_context; // validated evidence frozen at admission
    std::optional<MountTwist> mount_twist; // acquisition-time kinematics frozen for replay
};
enum class InnovationKind { linearized_gaussian, unscented_local_chart };
struct InnovationStatistics {
    InnovationKind kind{InnovationKind::linearized_gaussian};
    std::size_t dimension{};
    std::vector<double> residual;
    std::vector<double> covariance; // row-major innovation covariance S
    double nis{};
};
struct InnovationQuery {
    Status status{Status::unsupported};
    std::optional<InnovationStatistics> statistics;
};
struct ObservationNoise {
    std::size_t dimension{};
    std::vector<double> native_covariance,context_covariance,effective_covariance;
};
struct UpdateReport {
    Status status{Status::unsupported};
    InnovationQuery innovation;
    InnovationQuery baseline_innovation; // configured R, excluding adaptive multiplier
    std::optional<ObservationNoise> observation_noise;
};
// Local instantaneous rank diagnostic in planar state coordinates:
// odom x,y,yaw; body vx,vy,wz. No claim of global pose observability.
struct PlanarObservability {
    std::array<bool,6> physical_axes{},supported_axes{};
    std::array<double,6> standard_deviation{};
    unsigned physical_rank{},supported_rank{};
    bool motion_valid{false}; // all planar twist axes with physical evidence or explicit constraints
};
// Conditional probabilities of mutually exclusive motion models, not separate
// position hypotheses or independent sensor votes. Estimate::stamp is the
// acquisition/prediction time. measurement_updated distinguishes correction
// at that time from prediction-only propagation.
struct MotionModeProbability { std::string id; double probability{}; };
struct MotionModeDistribution {
    std::vector<MotionModeProbability> modes;
    bool measurement_updated{false};
};
// Recent instantaneous body-twist evidence only; not nonlinear trajectory
// observability or evidence of an absolute reference pose.
struct SpatialObservability {
    std::array<bool,6> physical_twist_axes{};
    std::array<double,6> twist_standard_deviation{};
    unsigned physical_twist_rank{};
    bool motion_valid{false};
};
struct InertialStatus {
    bool imu_fresh{}; // propagation evidence, not absolute observability
    std::array<double,3> reference_velocity{},accelerometer_bias{},gyro_bias{};
};
struct Estimate {
    Stamp stamp{};
    Transform odom_from_base;
    std::array<double, 6> body_twist{};
    std::optional<std::array<double, 36>> pose_covariance;
    std::optional<Transform> map_from_odom;
    std::optional<std::array<double,36>> twist_covariance;
    bool local_valid{false};
    bool global_valid{false};
    std::optional<PlanarObservability> planar_observability;
    bool prediction_held{false}; // no continued extrapolation beyond bounded coast
    bool trajectory_gap{false}; // unresolved missing interval; full pose covariance unavailable
    std::uint64_t timeline_epoch{}; // changes on explicit clock/odometry reset
    std::optional<SpatialObservability> spatial_observability;
    std::optional<InertialStatus> inertial_status;
    std::optional<MotionModeDistribution> motion_modes; // absent before initialization or during held prediction
};
struct EstimateQuery {
    Status status{Status::unsupported};
    std::optional<Estimate> estimate;
};
struct TrajectoryQuery {
    Status status{Status::unsupported};
    std::vector<Estimate> estimates;
};
enum class Freshness { unknown, disabled, fresh, stale, future_stamp };
enum class NoiseSignal { neutral, good, bad };
enum class SourceHealth { disabled, initializing, healthy, degraded, rejected, recovering };
enum class HealthReason { none, disabled, awaiting_observation, rejected_input, recovering, timeout, clock_anomaly, required_evidence, innovation_gate };
enum class CrossState { insufficient, ambiguous, consistent, inconsistent };
struct SourceDiagnostics {
    SourceHandle source;
    bool enabled{};
    std::uint64_t accepted{};
    std::uint64_t rejected{};
    std::optional<Stamp> last_accepted_stamp;
    Status last_status{Status::ok};
    std::optional<Stamp> last_received_stamp, latest_acquisition_stamp, last_arrival_stamp;
    std::uint64_t arrival_clock_regressions{}, acquisition_after_arrival{}, queued_discarded{};
    Freshness freshness{Freshness::unknown};
    std::optional<double> accepted_age_s, arrival_age_s; // signed seconds, negative means future
    SourceHealth health{SourceHealth::initializing};
    HealthReason health_reason{HealthReason::awaiting_observation};
    unsigned consecutive_rejections{}, recovery_accepts{};
    std::uint64_t evidence_accepted{}, evidence_rejected{};
    Status last_evidence_status{Status::ok};
    double configured_noise_scale{1.};
    InnovationQuery last_innovation;
    std::optional<Stamp> last_innovation_stamp;
    std::optional<std::uint64_t> last_innovation_sequence;
    std::uint64_t innovation_rejections{};
    std::uint64_t correlation_rejections{};
    double adaptive_noise_scale{1.}; // next observation, not trust
    double last_applied_noise_scale{1.}; // last attempted correction, configured times adaptive
    unsigned noise_bad_streak{},noise_good_streak{};
    NoiseSignal noise_signal{NoiseSignal::neutral};
    InnovationQuery last_baseline_innovation;
    double trust{1.}; // policy score, separate from intrinsic covariance adaptation
    CrossState cross_state{CrossState::insufficient};
    std::optional<Stamp> last_cross_stamp;
    std::vector<SourceId> cross_peers;
    unsigned cross_bad_streak{},cross_good_streak{};
    std::optional<ObservationNoise> last_observation_noise;
    std::optional<Stamp> last_noise_stamp;
    std::optional<std::uint64_t> last_noise_observation_sequence;
    Status last_noise_status{Status::unsupported};
};
} // namespace odom
