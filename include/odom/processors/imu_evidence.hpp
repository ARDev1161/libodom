#pragma once
#include "odom/data_source.hpp"
namespace odom {
// imu.sample.v1: [gyro xyz rad/s, specific force xyz m/s^2, optional temperature C].
// Evidence only: no gyro/acceleration observation, bias estimate or stationary inference.
// Empty covariance, absent/NaN optional temperature = unknown.
inline constexpr const char* imu_sample_schema="imu.sample.v1";
struct ImuEvidenceOptions {
    std::size_t window_samples{32};
    std::size_t min_samples{4};
    Stamp max_gap_ns{100000000};
    Stamp max_age_ns{100000000};
    std::optional<double> gyro_full_scale_rad_s;
    std::optional<double> accel_full_scale_m_s2;
    double saturation_fraction{.98};
};
std::unique_ptr<ISourceProcessor> make_imu_evidence_processor(ImuEvidenceOptions={});
SourceHealthPolicy imu_evidence_schema(Stamp max_age_ns=100000000);
}
