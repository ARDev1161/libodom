#pragma once
#include "odom/inertial_motion.hpp"
namespace odom {
// Resolved rigid sensor mount. Position/pose/attitude refer to the sensor;
// world velocity requires its origin to coincide with the base origin.
// A direct pose observation uses
// GTSAM native right Pose3 covariance (rotation, translation). AHRS is only
// admissible as independent orientation evidence, not a reused core IMU.
enum class InertialObservationKind {reference_position, reference_velocity, body_attitude, reference_pose};
struct InertialObservation {
    Stamp stamp{};
    InertialObservationKind kind{InertialObservationKind::reference_position};
    // For position/velocity: xyz; attitude: xyzw; pose: xyz,xyzw.
    std::vector<double> value;
    std::vector<double> covariance; // row-major 3x3 or 6x6 native residual noise
    Transform base_from_sensor; // calibrated acquisition-time rigid transform
};
struct InertialLinearizedObservation {
    Eigen::VectorXd residual;
    Eigen::Matrix<double,Eigen::Dynamic,15> jacobian;
    Eigen::MatrixXd covariance;
};
struct InertialObservationQuery {Status status{Status::unsupported};std::optional<InertialLinearizedObservation> observation;};
InertialObservationQuery linearize_inertial_observation(const InertialPosterior&,const InertialObservation&);
struct InertialResetQuery {Status status{Status::unsupported};std::optional<InertialCovariance> jacobian;};
InertialResetQuery inertial_reset_jacobian(const InertialError&);
struct InertialCorrectionOptions {
    std::optional<double> innovation_gate_nis;
    double max_rotation_correction_rad{.5};
};
struct InertialCorrectionQuery {
    Status status{Status::unsupported};
    std::optional<InertialPosterior> posterior;
    std::optional<double> nis;
};
// Independent exact-time observation only. No transport, evidence ledger or
// automatic admission; these must be enforced by a future estimator lifecycle.
InertialCorrectionQuery correct_inertial_gaussian(const InertialPosterior&,const InertialObservation&,InertialCorrectionOptions={});
}
