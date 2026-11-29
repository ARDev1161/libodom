#pragma once
#include "odom/data_source.hpp"
namespace odom {
// Optional numerical module, no scan registration. The sample schema is
// lidar.scan.v1: [angle_min_rad, angle_increment_rad, range_min_m,
// range_max_m, ranges_m...], uniformly spaced beam bins, no duplicate
// full-circle endpoint. NaN/Inf are invalid returns, not schema errors.
inline constexpr const char* lidar_scan_schema="lidar.scan.v1";
struct LidarEvidenceOptions {
    std::size_t max_beams{8192};
    Stamp max_age_ns{200000000};
};
std::unique_ptr<ISourceProcessor> make_lidar_evidence_processor(LidarEvidenceOptions={});
SourceHealthPolicy lidar_evidence_schema(Stamp max_age_ns=200000000);
}
