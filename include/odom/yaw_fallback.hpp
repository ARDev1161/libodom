#pragma once
#include "odom/types.hpp"

namespace odom {
// An explicitly weaker alternative to DifferentialFallbackSupervisor when
// only angular velocity is available. Agreement is a veto, not evidence of
// traction or absence of lateral slide. Never use this as a physical vy source.
struct YawFallbackOptions {
    Stamp physical_age_ns{150000000};
    Stamp pair_skew_ns{20000000};
    Stamp flow_age_ns{500000000};
    Stamp max_model_duration_ns{3000000000LL};
    double max_yaw_disagreement_rad_s{.12};
    double base_lateral_variance{.01};
    // Arm the model only after at least one accepted physical flow sample since the last
    // reset. false = explicit wheel+gyro-only startup profile (no camera ever seen).
    bool require_flow_before_model{true};
    // Unknown persistent lateral speed of the axle while the model is active, 1-sigma (m/s).
    // Modelled as a constant b ~ N(0, sigma^2) per outage: lateral displacement b*tau, so the
    // position variance grows as sigma^2*tau^2 (tau = time in model). Negative = use
    // sqrt(base_lateral_variance). 0 disables the budget. Not a calibrated value.
    double lateral_drift_std_m_s{-1.};
};

class YawFallback {
public:
    explicit YawFallback(YawFallbackOptions options={});
    // Call only for accepted inputs; both yaw rates must be in axle +Z.
    void wheel(Stamp stamp,double wz) noexcept;
    void gyro(Stamp stamp,double wz) noexcept;
    void flow(Stamp stamp) noexcept;
    // Evaluate in the same clock as the input stamps, including before publication.
    // Returns the variance of a soft axle vy=0 prior, in (m/s)^2.
    std::optional<double> variance(Stamp now) noexcept;
    // Lateral position variance (m^2) to add for the model time elapsed since the previous call
    // in this outage: sigma^2*(tau_now^2 - tau_prev^2), tau capped by max_model_duration.
    // Zero when the model is not active; the per-outage sum is sigma^2*tau_end^2.
    double drift_variance_increment(Stamp now) noexcept;   // straight-line form (stage 2), kept for reference
    // Model time (s) elapsed in this outage since the previous call, capped by the budget;
    // *new_interval is set when a new outage started since the last call.
    double drift_time_increment(Stamp now,bool* new_interval=nullptr) noexcept;
    double drift_std() const noexcept;
    void reset() noexcept;
private:
    struct Sample { Stamp stamp{}; double wz{}; };
    void observe(Sample&,Stamp,double) noexcept;
    void compare() noexcept;
    YawFallbackOptions o_;
    Sample wheel_,gyro_;
    Stamp paired_wheel_{},paired_gyro_{},flow_{},started_{},drift_started_{},drift_tau_{},time_started_{},time_tau_{};
    unsigned good_{};
};
}
