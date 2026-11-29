#pragma once
#include "odom/temporal_coordinator.hpp"
namespace odom {
// Supported output contracts, not promises of current validity/observability.
// In particular covariance can become unavailable after a trajectory gap.
enum class BackendOutput { local_pose, body_twist, pose_covariance, twist_covariance,
    planar_observability, forecast, multiple_hypotheses, offline_trajectory, motion_modes, spatial_observability, inertial_status };
struct BackendCapabilities {
    std::string state_layout;
    std::vector<std::string> measurement_models;
    // Each group requires >=1 enabled compatible model; all groups required.
    // Empty means no mandatory sensor. Configuration, not runtime freshness.
    std::vector<std::vector<std::string>> required_model_groups;
    std::vector<BackendOutput> outputs;
    TemporalCapabilities temporal;
    bool innovation_statistics{false};
    bool adaptive_noise{false};
};
struct BackendRequirements {
    std::string state_layout; // empty = no requested layout
    std::vector<std::string> measurement_models;
    std::vector<BackendOutput> outputs;
    TemporalPolicy temporal{TemporalPolicy::reject_late};
    bool joint_intervals{false};
    bool innovation_statistics{false};
    bool adaptive_noise{false};
    bool process_intervals{false};
};
bool valid_backend_capabilities(const BackendCapabilities&);
bool same_backend_capabilities(const BackendCapabilities&,const BackendCapabilities&);
bool supports_backend_requirements(const BackendCapabilities&,const BackendRequirements&);
bool satisfies_backend_sources(const BackendCapabilities&,const std::vector<SourceConfig>&);
}
