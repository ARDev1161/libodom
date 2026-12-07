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
    void reset() noexcept;
private:
    struct Sample { Stamp stamp{}; double wz{}; };
    void observe(Sample&,Stamp,double) noexcept;
    void compare() noexcept;
    YawFallbackOptions o_;
    Sample wheel_,gyro_;
    Stamp paired_wheel_{},paired_gyro_{},flow_{},started_{};
    unsigned good_{};
};
}
