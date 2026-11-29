#pragma once
#include "odom/types.hpp"
namespace odom {
// Pure, per-instance configured observation-noise policy. No trust or posterior
// covariance in this interface. Return nullopt for unusable context; no silent fallback.
// Input includes acquisition time, mount geometry, native noise and source configuration.
class IUncertaintyModel {
public:
    virtual ~IUncertaintyModel()=default;
    virtual std::optional<std::vector<double>> observation_covariance(const ResolvedMeasurement&) const=0;
};
}
