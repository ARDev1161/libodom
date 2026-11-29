#pragma once
#include "odom/planar_estimator.hpp"
#include "odom/backend_registry.hpp"
namespace odom {
// Deliberately smaller dense-QR window than iSAM2. All work is bounded;
// old information is represented by an upstream Basalt square-root prior.
struct CeresWindowOptions {
    Stamp lag_ns{1000000000LL};
    Stamp max_step_ns{50000000LL},min_step_ns{100000LL};
    Stamp max_advance_ns{1000000000LL};
    std::size_t max_nodes{64},max_factor_slots{256};
    unsigned max_iterations{25};
    std::size_t max_residual_rows{4096};
};
Status register_ceres_fixed_lag(BackendRegistry&,CeresWindowOptions={},PlanarOptions={});
}
