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
// Explicitly selected incremental graph backend. M7.14 instantaneous
// metric twist/gyro/flow profile; no delayed or interval capability yet.
Status register_gtsam_fixed_lag(BackendRegistry&,GtsamWindowOptions={},PlanarOptions={});
}
