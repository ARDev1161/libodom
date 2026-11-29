#pragma once
#include <Eigen/Core>
#include <memory>
#include <functional>
#include <map>
#include "odom/types.hpp"
namespace odom {
using PlanarState=Eigen::Matrix<double,6,1>; // odom x,y,yaw; body vx,vy,wz
using PlanarCovariance=Eigen::Matrix<double,6,6>;
inline constexpr const char* planar_state_layout="planar6";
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
    // Exact semantic layout, not merely vector dimension.
    virtual const char* state_layout() const noexcept {return planar_state_layout;}
    virtual MotionPrediction transition(const PlanarState&,double dt) const=0;
    virtual PlanarCovariance process_noise(const PlanarState&,double dt) const=0;
};
struct MotionModelInfo {
    std::string id;
    std::string state_layout;
};
using MotionModelFactory=std::function<std::unique_ptr<const IMotionModel>()>;
// Application-owned catalog. Unknown or incompatible selections return null;
// a factory's actual layout must match its declared metadata.
class MotionModelRegistry {
public:
    Status add(MotionModelInfo,MotionModelFactory);
    std::vector<MotionModelInfo> available() const;
    std::unique_ptr<const IMotionModel> create(const std::string& id,
        const std::string& required_layout=planar_state_layout) const;
private:
    struct Entry {MotionModelInfo info;MotionModelFactory factory;};
    std::map<std::string,Entry> entries_;
};
// Independent body-axis white acceleration densities. All positive, SI.
struct PlanarMotionNoise {
    double longitudinal{.3},lateral{.3},angular{.3};
};
struct AckermannMotionOptions {
    double wheelbase_m{}; // required calibrated geometry
    double rear_axle_distance_m{}; // rear axle at x=-distance in the base frame
    double max_steer_rad{};
    double lateral_relaxation_s{.5},yaw_relaxation_s{.5};
    PlanarMotionNoise noise;
};
// No steering input/state: soft kinematic prediction, not steering control.
// Lateral and yaw slip remain finite states, with nonzero process uncertainty.
std::unique_ptr<const IMotionModel> make_omnidirectional_model(PlanarMotionNoise={});
std::unique_ptr<const IMotionModel> make_ackermann_model(AckermannMotionOptions);
MotionModelRegistry default_motion_models(double linear_accel_noise=0.3,
    double angular_accel_noise=0.3,std::optional<AckermannMotionOptions> ackermann={});
// Midpoint integration of constant body-frame planar velocity / yaw rate;
// white linear and angular acceleration noise densities (existing semantics).
std::unique_ptr<const IMotionModel> make_constant_body_velocity_model(
    double linear_accel_noise=0.3,double angular_accel_noise=0.3);
}
