#pragma once
#include <Eigen/Core>
#include <memory>
namespace odom {
using PlanarState=Eigen::Matrix<double,6,1>; // odom x,y,yaw; body vx,vy,wz
using PlanarCovariance=Eigen::Matrix<double,6,6>;
struct MotionPrediction {
    PlanarState state;
    PlanarCovariance jacobian;
};
// Stateless, deterministic planar transition and process covariance in the
// same local chart as PlanarState. dt is finite, nonnegative seconds.
// Transition must work at arbitrary candidate states (e.g. UKF sigma points).
// Noise is evaluated at the current nominal state, finite symmetric PSD;
// zero dt must give identity transition and zero process noise.
// No compulsory sensor or hardware dependency.
class IMotionModel {
public:
    virtual ~IMotionModel()=default;
    virtual MotionPrediction transition(const PlanarState&,double dt) const=0;
    virtual PlanarCovariance process_noise(const PlanarState&,double dt) const=0;
};
// Midpoint integration of constant body-frame planar velocity / yaw rate;
// white linear and angular acceleration noise densities (existing semantics).
std::unique_ptr<const IMotionModel> make_constant_body_velocity_model(
    double linear_accel_noise=0.3,double angular_accel_noise=0.3);
}
