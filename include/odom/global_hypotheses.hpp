#pragma once
#include "odom/types.hpp"
#include <cstddef>

namespace odom {
// Global map-relative posterior, never an independent local observation.
// Each pose is map-from-base (x,y metres; yaw radians in [-pi,pi)).
// Do not flatten separated modes to one pose or publish map->odom from
// this diagnostic query; confidence-gated selection is a separate policy.
enum class GlobalPosteriorKind { gaussian_mixture, weighted_particles };
struct GlobalHypothesis {
    double weight{};
    std::array<double,3> map_pose{};
    // Mixture components require row-major x/y/yaw tangent covariance;
    // particles are point samples and must not carry fabricated covariance.
    std::optional<std::array<double,9>> covariance;
};
inline constexpr std::size_t max_global_hypotheses=4096;
struct GlobalHypothesisRequest {
    Stamp stamp{};
    std::uint64_t timeline_epoch{};
    FrameId map_frame,base_frame;
    std::size_t max_hypotheses{256};
};
struct GlobalPosterior {
    Stamp stamp{};
    std::uint64_t timeline_epoch{};
    FrameId map_frame,base_frame;
    GlobalPosteriorKind kind{GlobalPosteriorKind::weighted_particles};
    // Explicit evidence-supported axes, not an assertion that a unique
    // global pose is observable. Unobserved coordinates can retain priors.
    std::array<bool,3> observed_axes{};
    // Complete normalized distribution in the requested representation.
    // No implicit truncation/renormalization, selection or resampling.
    std::vector<GlobalHypothesis> hypotheses;
};
struct GlobalPosteriorQuery {
    Status status{Status::unsupported};
    std::optional<GlobalPosterior> posterior;
};
class IGlobalHypothesisProvider {
public:
    virtual ~IGlobalHypothesisProvider()=default;
    // Read-only exact-time query. Respect the output budget before allocating;
    // if full requested representation cannot fit, return queue_overflow.
    virtual GlobalPosteriorQuery posterior_at(const GlobalHypothesisRequest&)const=0;
};
Status validate_global_posterior(const GlobalHypothesisRequest&,const GlobalPosterior&);
GlobalPosteriorQuery query_global_hypotheses(const IGlobalHypothesisProvider&,const GlobalHypothesisRequest&);
}
