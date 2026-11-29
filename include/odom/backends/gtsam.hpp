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

// Offline reference: full graph, no marginalization and no live estimator
// state. Input is already resolved acquisition-time evidence, including frozen
// source covariance scales and endpoint transforms. No admission/health replay.
struct GtsamBatchOptions {
    FrameId reference_frame{"odom"};
    Stamp max_step_ns{50000000},min_step_ns{100000};
    std::size_t max_nodes{2048},max_observations{8192};
    unsigned max_iterations{50};
    double linear_accel_noise{.3},angular_accel_noise{.3};
    bool marginal_covariances{true};
};
struct GtsamBatchInput {
    Stamp initial_stamp{};
    PlanarState initial_state{PlanarState::Zero()};
    PlanarCovariance initial_covariance{PlanarCovariance::Identity()};
    std::vector<Stamp> sample_stamps; // optional explicit output keys
    std::vector<ResolvedMeasurement> observations;
};
struct GtsamBatchState {
    Stamp stamp{};
    PlanarState state; // odom x,y,unwrapped yaw; body vx,vy,wz
    std::optional<PlanarCovariance> covariance;
};
struct GtsamBatchResult {
    Status status{Status::unsupported};
    std::vector<GtsamBatchState> states;
    double initial_error{},final_error{}; // GTSAM half squared whitened error
    std::size_t iterations{};
};
GtsamBatchResult optimize_gtsam_batch(const GtsamBatchInput&,GtsamBatchOptions={});
}
