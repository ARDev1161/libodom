#pragma once
#include "odom/global_hypotheses.hpp"
#include "odom/source_belief.hpp"
#include "odom/radio_fingerprint.hpp"
namespace odom {
enum class PositionFieldKind {
    gaussian_posterior_density, smoothed_particle_density, source_belief_density,
    radio_relative_likelihood, reliability_support_score
};
inline constexpr std::size_t max_position_grid_cells=16384;
inline constexpr std::size_t max_position_grid_work=2000000;
struct PositionGridSpec {
    Stamp stamp{};
    std::uint64_t timeline_epoch{};
    FrameId frame,subject_frame;
    std::array<double,2> origin{},step{}; // sample centres in metres
    std::size_t width{},height{};
};
struct PositionField {
    PositionGridSpec grid;
    PositionFieldKind kind{PositionFieldKind::gaussian_posterior_density};
    // Row-major samples, x fastest. Gaussian marginal and KDE in m^-2;
    // likelihood is relative to common calibration scale; support is unitless.
    std::vector<double> values;
    std::array<bool,2> observed_xy{}; // posterior may contain prior-only axes
    std::optional<std::array<double,4>> kernel_covariance;
    std::optional<double> yaw_slice; // radio receiver position depends on yaw
};
struct PositionFieldQuery { Status status{Status::unsupported}; std::optional<PositionField> field; };
// No grid allocation or sampling during estimator updates. Particle points
// are smoothed only with an explicitly supplied SPD kernel, not fake component covariance.
PositionFieldQuery sample_global_position_density(const GlobalPosterior&,const PositionGridSpec&,
                                                    std::optional<std::array<double,4>> particle_kernel={});
PositionFieldQuery sample_source_position_density(const SourceBelief&,std::uint64_t timeline_epoch,const PositionGridSpec&);
PositionFieldQuery sample_radio_position_likelihood(const RadioFingerprintObservation&,const PositionGridSpec&,double yaw);
struct PositionSupportInput { const PositionField* field{}; double reliability{}; };
// Sum of sampled-peak-normalized densities times heuristic reliability.
// Not a posterior, likelihood, or evidence vote; no independence inference.
PositionFieldQuery sample_position_support(const PositionGridSpec&,const std::vector<PositionSupportInput>&);
struct PositionFieldDiagnostics {
    std::vector<std::array<double,2>> gradients; // field units / metre, finite differences
    std::vector<std::size_t> peak_indices; // bounded local maxima, highest first
};
struct PositionDiagnosticsQuery { Status status{Status::unsupported}; std::optional<PositionFieldDiagnostics> diagnostics; };
PositionDiagnosticsQuery diagnose_position_field(const PositionField&,std::size_t max_peaks);
}
