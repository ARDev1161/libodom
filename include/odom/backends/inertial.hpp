#pragma once
#include "odom/backend_registry.hpp"
#include "odom/inertial_session.hpp"
namespace odom {
struct InertialBackendOptions {
    FrameId reference_frame{"odom"};
    InertialSessionOptions session;
    InertialPosterior initial; // explicit calibrated prior and clock origin
};
// Initial scope: calibrated co-located body-aligned IMU and corrections.
// IMU value = specific force xyz, angular velocity xyz; covariance is
// configured continuous density blockdiag(accelerometer,gyro), not sample covariance.
// Exact contiguous process intervals only. No graph joint interval or forecast.
std::unique_ptr<IEstimatorBackend> make_inertial_backend(InertialBackendOptions);
Status register_inertial_backend(BackendRegistry&,InertialBackendOptions);
}
