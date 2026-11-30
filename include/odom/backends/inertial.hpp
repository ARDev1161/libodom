#pragma once
#include "odom/backend_registry.hpp"
#include "odom/inertial_session.hpp"
namespace odom {
struct InertialBackendOptions {
    FrameId reference_frame{"odom"};
    InertialSessionOptions session;
    InertialPosterior initial; // explicit calibrated prior and clock origin
};
// Core IMU remains co-located; calibrated fixed sensor rotation is supported. Rigid calibrated mounts supported
// for position, attitude and pose; reference velocity requires zero lever arm.
// IMU value = specific force xyz, angular velocity xyz; covariance is
// continuous density in sensor axes, rotated to match configured body-axis
// blockdiag(accelerometer,gyro), not sample covariance.
// Exact contiguous process intervals only. No graph joint interval or forecast.
std::unique_ptr<IEstimatorBackend> make_inertial_backend(InertialBackendOptions);
Status register_inertial_backend(BackendRegistry&,InertialBackendOptions);
}
