#pragma once
#include "odom/measurement_descriptor.hpp"
namespace odom {
// Relative sensor pose T_sensor(start)_sensor(end); payload x/y/yaw in
// the START sensor's planar metric frame, covariance of additive x/y/yaw
// coordinates in that frame. Not a body velocity or independent position.
inline constexpr const char* relative_pose_model="relative_pose_se2";
MeasurementDescriptor relative_pose_descriptor();
struct RelativeBasePose {
    Stamp start{},end{};
    SourceHandle source;
    Transform start_base_from_end_base;
    std::array<double,9> covariance{}; // additive SE(2), start base coordinates
};
struct RelativePoseQuery {
    Status status{Status::unsupported};
    std::optional<RelativeBasePose> pose;
};
// Deterministic, known endpoint extrinsics only. Converts sensor displacement
// to base displacement; does not perform a filter correction or estimate
// joint endpoint uncertainty. Actual interval fusion needs joint_intervals.
RelativePoseQuery normalize_relative_pose(const ResolvedMeasurement&);

enum class MetricMotionKind { planar_flow, complete_twist, relative_pose };
struct MetricMotionSample {
    SourceHandle source;
    Stamp stamp{};
    std::optional<Stamp> start_stamp;
    std::uint64_t sequence{};
    FrameId sensor_frame,reference_frame;
    MetricMotionKind kind{MetricMotionKind::planar_flow};
    bool metric_scale_known{false};
    bool rotation_observed{false};
    std::vector<double> value,covariance;
    std::optional<Stamp> arrival_stamp;
    std::vector<EvidenceId> evidence_ids;
};
struct MetricMotionQuery {
    Status status{Status::unsupported};
    std::optional<Measurement> observation;
};
// Adapter for already metric, normalized producer results (flow, camera,
// VIO, LiDAR). Never tracks pixels or converts a delta to instantaneous twist.
// Model, frame, scale, observed components, interval and covariance validated.
MetricMotionQuery normalize_metric_motion(const MetricMotionSample&,const SourceConfig&);
}
