#pragma once
#include "odom/types.hpp"
#include "odom/quality.hpp"
namespace odom {
// Immutable snapshot of schema-validated, time/sample-associated evidence.
// A model explicitly decides which metrics affect R; missing remains unknown.
struct UncertaintyContext {
    std::vector<QualityEvidence> evidence;
};
// Pure, per-instance configured observation-noise policy. No trust or posterior
// covariance in this interface. Return nullopt for unusable context; no silent fallback.
// Input includes acquisition time, mount geometry, native noise, source configuration and optional validated context.
class IUncertaintyModel {
public:
    virtual ~IUncertaintyModel()=default;
    virtual std::optional<std::vector<double>> observation_covariance(const ResolvedMeasurement&) const=0;
};
}
