#pragma once
#include "odom/spatial_motion.hpp"

namespace odom {
// Numerical models for already resolved, instantaneous local observations.
// No registration in Fusion yet. Model IDs/payloads:
// spatial_twist_se3: sensor vx,vy,vz,wx,wy,wz (m/s, rad/s);
// spatial_gyro_xyz: sensor wx,wy,wz (rad/s);
// spatial_pose_se3: T_reference_sensor translation xyz and unit quaternion xyzw;
// pose covariance 6x6 in the measured sensor's right SE(3) tangent, rho,phi.
// The result has r=z-h (pose: Log(T_pred^-1 T_measured)), H=-dr/dx,
// and native measurement covariance transported to the residual chart.
// No adaptive scaling, uncertainty policy or innovation gate is applied here.
struct SpatialLinearizedObservation {
    Eigen::VectorXd residual;
    Eigen::Matrix<double,Eigen::Dynamic,12> jacobian;
    Eigen::MatrixXd covariance;
};
struct SpatialObservationQuery {
    Status status{Status::unsupported};
    std::optional<SpatialLinearizedObservation> observation;
};
SpatialObservationQuery linearize_spatial_observation(const SpatialState&,
    const FrameId& reference_frame,const ResolvedMeasurement&);
}
