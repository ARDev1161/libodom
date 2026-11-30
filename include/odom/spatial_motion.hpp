#pragma once
#include "odom/types.hpp"
#include <Eigen/Core>

namespace odom {
inline constexpr const char* spatial_state_layout="spatial12.body_twist.right_se3.v1";
using SpatialTangent=Eigen::Matrix<double,6,1>; // rho (m), phi (rad), body axes
using SpatialError=Eigen::Matrix<double,12,1>; // right pose, additive body twist
using SpatialCovariance=Eigen::Matrix<double,12,12>;
struct SpatialState {
    Transform reference_from_base;
    SpatialTangent body_twist{SpatialTangent::Zero()}; // m/s, rad/s
};
// Right pose perturbation T'=T Exp(error.head<6>()); twist additive.
// The log is only a local chart: at the pi cut it is unsupported.
// Invalid input or unsupported chart returns no value; never mutates arguments.
struct SpatialStateQuery {Status status{Status::unsupported};std::optional<SpatialState> state;};
struct SpatialErrorQuery {Status status{Status::unsupported};std::optional<SpatialError> error;};
SpatialStateQuery spatial_boxplus(const SpatialState&,const SpatialError&);
SpatialErrorQuery spatial_boxminus(const SpatialState& value,const SpatialState& reference);
// Jacobian transporting covariance from old additive tangent centred at
// correction to the new right tangent after injecting that correction.
struct SpatialResetJacobianQuery {Status status{Status::unsupported};std::optional<SpatialCovariance> jacobian;};
SpatialResetJacobianQuery spatial_reset_jacobian(const SpatialError& correction);
struct SpatialMotionNoise {
    Eigen::Matrix<double,6,1> acceleration_density{Eigen::Matrix<double,6,1>::Constant(.3)};
    // Continuous white acceleration standard deviation density in body axes.
    // Squared entries have units (m/s)^2/s and (rad/s)^2/s.
};
struct SpatialMotionPrediction {
    SpatialState state;
    SpatialCovariance jacobian{SpatialCovariance::Identity()};
    SpatialCovariance process_covariance{SpatialCovariance::Zero()};
};
struct SpatialMotionQuery {Status status{Status::unsupported};std::optional<SpatialMotionPrediction> prediction;};
// Noninertial constant body twist, no gravity or IMU dependency.
// One step <=1 s and angular excursion <=pi/2; callers split longer intervals.
// Q uses fixed five-point Gauss-Legendre integration of continuous noise.
// This is a numerical motion primitive, not an estimator or validity guarantee.
SpatialMotionQuery predict_spatial_constant_twist(const SpatialState&,double dt,SpatialMotionNoise={});
}
