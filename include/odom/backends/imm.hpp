#pragma once
#include "odom/backend_registry.hpp"
#include "odom/planar_estimator.hpp"
#include <array>
namespace odom {
enum class ImmMotionKind { constant_body_velocity, omnidirectional, ackermann };
struct ImmMotionMode {
    std::string id;
    ImmMotionKind kind{ImmMotionKind::omnidirectional};
    PlanarMotionNoise noise;
    std::optional<AckermannMotionOptions> ackermann;
};
struct ImmOptions {
    std::array<ImmMotionMode,2> modes{{
        {"steady",ImmMotionKind::constant_body_velocity,{.03,.03,.03},{}},
        {"maneuver",ImmMotionKind::omnidirectional,{.8,.8,.8},{}}}};
    // Continuous-time transition rates in 1/s; start probability of modes[0].
    // These are example tuning defaults, not calibrated robot parameters.
    double rate_01{.2},rate_10{.5},initial_probability_0{.8};
};
Status register_boxplus_imm(BackendRegistry&,ImmOptions={},PlanarOptions={},PlanarModelRegistry=default_planar_models());
}
