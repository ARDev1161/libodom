#pragma once
#include "odom/data_source.hpp"
namespace odom {
// WGS84 geodetic coordinates, ellipsoidal altitude, fixed ENU datum.
// Attach to an absolute_position_xy source whose reference is this ENU frame;
// map-frame positions must instead use the separate global-alignment API.
// gnss.fix.v1: [latitude_deg,longitude_deg,ellipsoid_height_m,status,
// optional satellite_count,optional hdop]. Status: -1 no fix, 0 fix,
// 1 SBAS, 2 GBAS. NaN optional metadata means unknown, not zero.
// Covariance: known full 3x3 row-major ENU at the fix, m^2; empty = unknown.
inline constexpr const char* gnss_fix_schema="gnss.fix.v1";
struct GnssDatum {
    double latitude_deg{},longitude_deg{},ellipsoid_height_m{};
};
struct GnssOptions {
    GnssDatum datum;
    double max_distance_m{100000.}; // bound local tangent-plane approximation
    Stamp max_age_ns{1000000000};
};
std::unique_ptr<ISourceProcessor> make_gnss_processor(GnssOptions);
SourceHealthPolicy gnss_evidence_schema(Stamp max_age_ns=1000000000);
}
