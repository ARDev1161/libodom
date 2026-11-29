#pragma once
#include "odom/quality.hpp"
namespace odom {
struct NoiseThresholds {double good{},bad{};bool higher_is_worse{true};};
struct IntrinsicNoiseRule {
    std::string metric;
    NoiseThresholds thresholds;
    // Explicit declaration by integrator: metric's effect is not already in R.
    bool not_accounted_in_covariance{false};
};
struct AdaptiveNoisePolicy {
    double max_scale{16.};
    double increase_factor{2.},decrease_factor{2.};
    unsigned bad_after{2},good_after{3};
    std::optional<IntrinsicNoiseRule> intrinsic;
    std::optional<NoiseThresholds> baseline_nis;
};
bool valid_adaptive_noise(const SourceConfig&);
NoiseSignal classify_noise(double,const NoiseThresholds&)noexcept;
void adapt_noise(SourceDiagnostics&,const AdaptiveNoisePolicy&,NoiseSignal)noexcept;
}
