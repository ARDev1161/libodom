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
MotionModelRegistry default_motion_models(double linear_accel_noise=0.3,
    double angular_accel_noise=0.3);
// Midpoint integration of constant body-frame planar velocity / yaw rate;
// white linear and angular acceleration noise densities (existing semantics).
std::unique_ptr<const IMotionModel> make_constant_body_velocity_model(
    double linear_accel_noise=0.3,double angular_accel_noise=0.3);
}
