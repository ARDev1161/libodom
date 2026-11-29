#pragma once
#include "odom/types.hpp"
#include <Eigen/Core>
namespace odom {
// GTSAM Pose3 native right chart (rotation, translation), then additive
// reference-frame velocity, accelerometer bias, gyro bias in body axes.
// Not interchangeable with spatial12 or an arbitrary SE(3) covariance.
inline constexpr const char* inertial_state_layout="inertial15.gtsam_pose3.world_velocity.bias.v1";
using InertialError=Eigen::Matrix<double,15,1>;
using InertialCovariance=Eigen::Matrix<double,15,15>;
struct InertialState {
    Transform reference_from_base;
    Eigen::Vector3d reference_velocity{Eigen::Vector3d::Zero()};
    Eigen::Vector3d accelerometer_bias{Eigen::Vector3d::Zero()};
    Eigen::Vector3d gyro_bias{Eigen::Vector3d::Zero()};
};
struct InertialPosterior {
    Stamp stamp{};
    InertialState mean;
    InertialCovariance covariance{InertialCovariance::Identity()};
};
struct InertialInterval {
    Stamp start{},end{};
    // Calibrated, co-located body-aligned IMU, constant over [start,end].
    Eigen::Vector3d specific_force{Eigen::Vector3d::Zero()};
    Eigen::Vector3d angular_velocity{Eigen::Vector3d::Zero()};
};
struct InertialNoise {
    Eigen::Vector3d gravity{0,0,-9.81};
    // Continuous-time covariance densities, strictly SPD; not sample variance.
    Eigen::Matrix3d accelerometer{Eigen::Matrix3d::Identity()*.01};
    Eigen::Matrix3d gyro{Eigen::Matrix3d::Identity()*.0001};
    Eigen::Matrix3d integration{Eigen::Matrix3d::Identity()*1e-8};
    Eigen::Matrix3d accelerometer_bias{Eigen::Matrix3d::Identity()*1e-6};
    Eigen::Matrix3d gyro_bias{Eigen::Matrix3d::Identity()*1e-8};
};
struct InertialPrediction {
    InertialPosterior posterior;
    InertialCovariance jacobian,process_covariance;
};
struct InertialPredictionQuery {Status status{Status::unsupported};std::optional<InertialPrediction> prediction;};
struct InertialStateQuery {Status status{Status::unsupported};std::optional<InertialState> state;};
struct InertialErrorQuery {Status status{Status::unsupported};std::optional<InertialError> error;};
InertialStateQuery inertial_boxplus(const InertialState&,const InertialError&);
InertialErrorQuery inertial_boxminus(const InertialState& value,const InertialState& reference);
// One explicit interval <=100 ms. No implicit sample hold, no raw acceleration
// treated as world acceleration, no automatic initialization or motion validity.
InertialPredictionQuery predict_inertial_combined(const InertialPosterior&,const InertialInterval&,const InertialNoise&);
}
