#pragma once
#include "odom/spatial_observation.hpp"
namespace odom {
// Full local Gaussian, right-SE(3) pose and additive body-twist error.
// Numerical primitive only: time, source generation, gating policy and validity
// lifecycle are owned by a future IEstimatorBackend, not inferred here.
struct SpatialGaussianPosterior {
    SpatialState mean;
    SpatialCovariance covariance{SpatialCovariance::Identity()};
};
struct SpatialGaussianQuery {
    Status status{Status::unsupported};
    std::optional<SpatialGaussianPosterior> posterior;
    std::optional<double> nis; // correction only, including rejected innovation
};
SpatialGaussianQuery predict_spatial_gaussian(const SpatialGaussianPosterior&,
    double dt,SpatialMotionNoise={});
struct SpatialCorrectionOptions {
    std::optional<double> innovation_gate_nis;
    double max_rotation_correction_rad{.5}; // explicit local chart validity bound
};
// Observation must be linearized at this exact prior. The covariance must be
// expressed in its residual chart. This function does not apply source policies.
SpatialGaussianQuery correct_spatial_gaussian(const SpatialGaussianPosterior&,
    const SpatialLinearizedObservation&,SpatialCorrectionOptions={});
}
