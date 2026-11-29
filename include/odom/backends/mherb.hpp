#pragma once
#include "odom/backend_registry.hpp"
#include "odom/planar_estimator.hpp"
namespace odom {
// Link odom::mherb for EKF or odom::mherb_ukf for UKF. Register only selected modules.
std::unique_ptr<const IPlanarFilter> make_mherb_ukf();
std::unique_ptr<const IPlanarFilter> make_cubature_ckf();
Status register_cubature_ckf(BackendRegistry&,PlanarOptions={},PlanarModelRegistry=default_planar_models());
std::unique_ptr<const IPlanarFilter> make_mherb_sr_ekf();
std::unique_ptr<const IPlanarFilter> make_mherb_sr_ukf();
Status register_mherb_sr_ekf(BackendRegistry&,PlanarOptions={},PlanarModelRegistry=default_planar_models());
Status register_mherb_sr_ukf(BackendRegistry&,PlanarOptions={},PlanarModelRegistry=default_planar_models());
Status register_mherb_ekf(BackendRegistry&,PlanarOptions={},PlanarModelRegistry=default_planar_models());
Status register_mherb_ukf(BackendRegistry&,PlanarOptions={},PlanarModelRegistry=default_planar_models());
}
