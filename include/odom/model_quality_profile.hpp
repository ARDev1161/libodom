#pragma once
#include "odom/adaptive_noise.hpp"
namespace odom {
// Opt-in calibrated intrinsic-noise profiles; not an independent trust vote.
// Only normalized scalar evidence is consumed, never raw sensor processing.
enum class ModelQualityProfile {
    wheel_contact, lidar_valid_fraction, lidar_static_fraction,
    optical_texture, vio_inliers, imu_excess_vibration, uwb_nlos
};
struct ModelQualityProfileInfo {
    const char* metric;
    bool higher_is_worse;
    const char* fixed_producer; // empty means application must identify its producer
};
std::optional<ModelQualityProfileInfo> model_quality_profile_info(ModelQualityProfile)noexcept;
struct ModelQualityOptions {
    std::string producer;
    double good_threshold{},bad_threshold{}; // must be distinct, calibrated in [0,1]
    Stamp max_age_ns{100000000};
    double max_scale{16.},increase_factor{2.},decrease_factor{2.};
    unsigned bad_after{2},good_after{3};
    bool not_accounted_in_covariance{false};
};
// Transactional: preserves other evidence schemas and peer trust policy;
// rejects pre-existing adaptive policy or conflicting same-metric schema.
// The caller applies the resulting SourceConfig through Fusion configuration.
Status configure_model_quality(SourceConfig&,ModelQualityProfile,const ModelQualityOptions&);
}
