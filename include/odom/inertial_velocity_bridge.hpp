#pragma once
#include "odom/differential_consistency.hpp"

namespace odom {
// Diagnostic/prediction-only bridge. It starts from an EXTERNAL velocity
// anchor, integrates compensated IMU over a bounded continuous interval,
// and never emits a fresh independent velocity observation for Fusion.
// All quantities use near-planar axle axes. Yaw gauge is the anchor frame.
struct InertialVelocityBridgeOptions {
    Stamp max_horizon_ns{2000000000};
    Stamp max_imu_gap_ns{20000000};
    // Engineering uncertainty envelopes, NOT calibrated probabilities.
    // Include residual accelerometer bias, tilt/gravity and lever-arm errors.
    double acceleration_error_m_s2{.15};
    double yaw_rate_error_rad_s{.02};
    double max_velocity_error_m_s{.5};
};
struct VelocityBridgeAnchor {
    Stamp stamp{};
    Eigen::Vector2d body_velocity{Eigen::Vector2d::Zero()};
    double velocity_error_m_s{}; // vector norm error budget, includes timing/anchor model
};
struct VelocityBridgePrediction {
    Stamp stamp{},anchor_stamp{};
    Eigen::Vector2d body_velocity{Eigen::Vector2d::Zero()};
    double relative_yaw_rad{};
    double velocity_error_m_s{}; // modeled envelope, not a covariance or guarantee
    bool usable{};
};
class InertialVelocityBridge {
public:
    explicit InertialVelocityBridge(InertialVelocityBridgeOptions={});
    // Initial IMU sample must be exactly aligned with the anchor. Caller must
    // ensure valid attitude and sensor lineage. Invalid reset clears history.
    bool reset(const VelocityBridgeAnchor&,const AxleImuSample&);
    // Only chronological actual samples, no extrapolation; gaps, invalid
    // input or exhaustion permanently invalidate this epoch until reanchored.
    bool advance(const AxleImuSample&);
    std::optional<VelocityBridgePrediction> prediction() const noexcept;
    void clear() noexcept;
private:
    InertialVelocityBridgeOptions o_;
    std::optional<VelocityBridgeAnchor> anchor_;
    std::optional<AxleImuSample> last_;
    Eigen::Vector2d v_{Eigen::Vector2d::Zero()};
    double yaw_{},error_{};
    bool usable_{};
};
}
