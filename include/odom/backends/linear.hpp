#pragma once
#include "odom/backend_registry.hpp"
#include "odom/planar_estimator.hpp"
namespace odom {
// Strict reference-frame affine profile. No caller-supplied nonlinear models.
Status register_linear_kf(BackendRegistry&,FrameId base_frame,PlanarOptions={});
}
