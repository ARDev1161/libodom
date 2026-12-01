#pragma once
#include "odom/differential_consistency.hpp"

namespace odom {
// Explicit decision about one kinematic pseudo-observation, NOT validity of
// the fused pose or an attribution of failure to either physical source.
enum class DifferentialFallbackMode {
    physical_flow_available, no_wheel_support, monitor_unknown,
    inconsistent, recovering, model_supported
};
struct DifferentialFallbackOptions {
    Stamp max_evidence_age_ns{400000000};
    Stamp max_availability_lag_ns{20000000};
    Stamp max_interwindow_gap_ns{100000000};
    unsigned recovery_good_windows{3};
    double base_lateral_variance{.0025};
    double max_risk_scale{16.};
};
struct DifferentialFallbackDecision {
    DifferentialFallbackMode mode{DifferentialFallbackMode::monitor_unknown};
    std::optional<double> lateral_variance;
    bool disagreement_latched{false};
    unsigned good_windows{};
};
// Caller supplies accepted physical freshness and acquisition/availability
// timestamps from a single monitored wheel/IMU pair. Never re-use old
// windows after reset, source generation change, or clock epoch change.
// With unavailable IMU evidence this conservative policy does not silently
// substitute a wheel-only prior; that is a separate explicitly opted-in mode.
class DifferentialFallbackSupervisor {
public:
    explicit DifferentialFallbackSupervisor(DifferentialFallbackOptions={});
    bool observe(Stamp start,Stamp end,Stamp available,
        const std::optional<DifferentialConsistency>&);
    DifferentialFallbackDecision decide(Stamp now,bool wheel_fresh,bool imu_fresh,bool flow_fresh)const noexcept;
    void reset()noexcept;
private:
    DifferentialFallbackOptions o_;
    std::optional<Stamp> end_,available_;
    unsigned good_{0};
    bool usable_{false},latched_{false};
    double risk_{1.};
};
}
