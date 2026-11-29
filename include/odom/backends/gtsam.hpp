#pragma once
#include "odom/planar_estimator.hpp"
#include "odom/backend_registry.hpp"
namespace odom {
// Fixed lag is acquisition-time based, independent of sensor type. All caps
// are explicit; exceeding them rejects the entire operation.
struct GtsamWindowOptions {
    Stamp lag_ns{1000000000LL};
    Stamp max_step_ns{50000000LL};
    Stamp min_step_ns{100000LL};
    Stamp max_advance_ns{1000000000LL};
    std::size_t max_nodes{256};
    std::size_t max_factor_slots{1024};
};
// Explicit incremental graph backend: instantaneous metric twist/gyro/flow,
// local absolute position/heading and native updates at retained exact stamps.
// Joint relative SE(2) factors use exact retained start/end keys.
Status register_gtsam_fixed_lag(BackendRegistry&,GtsamWindowOptions={},PlanarOptions={});
}
