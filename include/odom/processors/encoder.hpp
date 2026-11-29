#pragma once
#include "odom/data_source.hpp"
namespace odom {
inline constexpr const char* wheel_rate_schema="wheel.rate.v1"; // rad/s
inline constexpr const char* wheel_angle_schema="wheel.angle.v1"; // rad
inline constexpr const char* wheel_ticks_schema="wheel.ticks.v1"; // integer counts
// One wheel: output wheel_linear_speed at wheel rolling frame.
// Two wheels: left/right order, output wheel_twist at axle midpoint.
// All input covariance is row-major in input units, known and positive definite.
// Angle/tick endpoint pairs are disjoint; optional average-rate approximation
// at end stamp, requires a configured positive modelling-noise variance.
struct EncoderOptions {
    std::size_t wheels{2};
    std::array<double,2> radius_m{.1,.1};
    double track_m{.5};
    std::array<double,2> ticks_per_revolution{2048.,2048.};
    double tick_modulus{0.}; // zero = unwrapped; otherwise [0, modulus)
    double angle_period_rad{0.}; // zero = unwrapped; otherwise [0, period)
    double max_wheel_rad_s{50.};
    Stamp max_interval_ns{100000000};
    bool approximate_interval_rate{false};
    double interval_rate_variance{0.}; // extra independent (rad/s)^2 per wheel
    Stamp evidence_age_ns{200000000};
};
std::unique_ptr<ISourceProcessor> make_encoder_processor(EncoderOptions={});
SourceHealthPolicy encoder_evidence_schema(Stamp max_age_ns=200000000);
}
