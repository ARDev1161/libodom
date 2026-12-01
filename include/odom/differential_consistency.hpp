#pragma once
#include "odom/types.hpp"
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <optional>
#include <vector>

namespace odom {
// All IMU vectors are rotated to axle axes before calling this function.
// q maps axle axes to a local gravity-aligned frame (yaw may be arbitrary).
// r is axle origin -> IMU origin expressed in axle axes. Caller supplies
// angular acceleration and establishes that tilt is valid during dynamics.
std::optional<Eigen::Vector3d> axle_linear_acceleration(
    const Eigen::Vector3d& specific_force, const Eigen::Vector3d& gyro,
    const Eigen::Vector3d& angular_acceleration, const Eigen::Vector3d& r,
    const Eigen::Quaterniond& level_from_axle, double gravity=9.81);

struct WheelKinematicSample {
    Stamp stamp{};
    double vx{}, wz{};
};
struct AxleImuSample {
    Stamp stamp{};
    double ax{}, ay{}, wz{}; // gravity and lever arm compensated; axle axes
};
struct DifferentialConsistencyOptions {
    Stamp min_interval_ns{100000000};
    Stamp max_interval_ns{300000000};
    Stamp max_wheel_gap_ns{60000000};
    Stamp max_imu_gap_ns{20000000};
    // Engineering scales, NOT calibrated variances or probability thresholds.
    double longitudinal_tolerance_m_s{.05};
    double lateral_tolerance_m_s{.05};
    double yaw_tolerance_rad{.02};
    double acceleration_scale_m_s2{.5};
    double turn_scale_rad_s{.5};
    double angular_accel_scale_rad_s2{1.};
    double max_risk_scale{16.};
};
struct DifferentialConsistency {
    double duration_s{};
    double longitudinal_residual_m_s{}, lateral_residual_m_s{}, yaw_residual_rad{};
    double max_wheel_accel_m_s2{}, max_wheel_angular_accel_rad_s2{}, max_wheel_turn_rad_s{};
    // Risk of invalid kinematic assumptions, not posterior fault probability.
    double longitudinal_risk_scale{1.}, angular_risk_scale{1.}, lateral_risk_scale{1.};
    bool longitudinal_disagreement{}, lateral_disagreement{}, angular_disagreement{};
};
// Both streams must cover EXACTLY the same bounded interval. Caller may use
// timestamp interpolation only within a bounded observed bracket, without
// extrapolation. No state, pose, command or truth input. Do not treat adjacent
// windows sharing samples as independent. Pairwise disagreement does not
// identify which physical source is wrong. No measurement is synthesized.
std::optional<DifferentialConsistency> differential_consistency(
    const std::vector<WheelKinematicSample>&,
    const std::vector<AxleImuSample>&,
    const DifferentialConsistencyOptions& = {});
}
