#pragma once
#include <array>
#include <cstdint>
#include <optional>
#include <memory>
#include <string>
#include <vector>

namespace odom {
using Stamp = std::int64_t; // nanoseconds in a single application clock domain
using SourceId = std::string;
using FrameId = std::string;
struct Transform {
    std::array<double, 3> translation{};
    std::array<double, 4> rotation_xyzw{0,0,0,1};
}; // T_parent_child
enum class Target { local, global, relocalization };
enum class Status {
    ok, invalid_configuration, unknown_source, disabled, stale_generation,
    invalid_measurement, unsupported, missing_transform, out_of_order, duplicate, time_gap, numerical_failure, queue_overflow
};
class IUncertaintyModel;
struct SourceConfig {
    SourceId id;
    std::string model;
    FrameId sensor_frame;
    FrameId reference_frame;
    Target target{Target::local};
    bool enabled{true};
    double noise_scale{1.0};
    bool rigid_mount{true};
    std::shared_ptr<const IUncertaintyModel> uncertainty; // optional immutable configuration, native covariance if absent
};
struct SourceHandle { SourceId id; std::uint64_t generation{}; };
struct Measurement {
    SourceHandle source;
    Stamp stamp{};
    std::optional<Stamp> start_stamp;
    std::uint64_t sequence{};
    std::vector<double> value;
    std::vector<double> covariance; // row-major; model defines dimensions and tangent space
};
struct ResolvedMeasurement {
    Measurement measurement;
    SourceConfig config;
    Transform base_from_sensor;
    std::optional<Transform> start_base_from_sensor;
};
struct Estimate {
    Stamp stamp{};
    Transform odom_from_base;
    std::array<double, 6> body_twist{};
    std::optional<std::array<double, 36>> pose_covariance;
    std::optional<Transform> map_from_odom;
    std::optional<std::array<double,36>> twist_covariance;
    bool local_valid{false};
    bool global_valid{false};
};
struct SourceDiagnostics {
    SourceHandle source;
    bool enabled{};
    std::uint64_t accepted{};
    std::uint64_t rejected{};
    std::optional<Stamp> last_accepted_stamp;
    Status last_status{Status::ok};
};
} // namespace odom
