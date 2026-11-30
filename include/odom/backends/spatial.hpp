#pragma once
#include "odom/backend_registry.hpp"
#include "odom/spatial_gaussian.hpp"
namespace odom {
struct SpatialEstimatorOptions {
    FrameId reference_frame{"odom"};
    SpatialMotionNoise motion_noise;
    double initial_pose_variance{1e-9},initial_twist_variance{10.};
    Stamp freshness_ns{500000000},coast_ns{1000000000};
    double observability_relative_threshold{1e-8};
    double max_rotation_correction_rad{.5};
    std::size_t max_sources{64};
};
// Noninertial local 6DoF, no mandatory IMU. No planar global alignment,
// replay/checkpoint, interval model, forecast, or adaptive policy advertised.
std::unique_ptr<IEstimatorBackend> make_spatial_gaussian_backend(SpatialEstimatorOptions={});
Status register_spatial_gaussian(BackendRegistry&,SpatialEstimatorOptions={});
}
