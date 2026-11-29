#pragma once
#include "odom/backend_registry.hpp"
#include "odom/planar_estimator.hpp"
namespace odom {
// Optional installed MRPT Bayes 3.6.2, no upstream types in the public API.
std::unique_ptr<const IPlanarFilter> make_mrpt_iekf(unsigned iterations=5);
std::unique_ptr<const IPlanarFilter> make_mrpt_ekf();
Status register_mrpt_iekf(BackendRegistry&,unsigned iterations=5,PlanarOptions={},PlanarModelRegistry=default_planar_models());
Status register_mrpt_ekf(BackendRegistry&,PlanarOptions={},PlanarModelRegistry=default_planar_models());
}
