#pragma once
#include "odom/types.hpp"
namespace odom {
// All inputs must be conditionally independent of previously admitted evidence
// given the state, with calibrated noise. Evidence IDs prevent exact reuse,
// not arbitrary correlation. Motion covariance is interval uncertainty, not
// the difference of two marginal pose covariances.
struct GlobalRelativeMotion {
    Stamp start{},end{};
    std::uint64_t timeline_epoch{};
    FrameId base_frame;
    EvidenceId evidence;
    std::array<double,3> delta{}; // additive x/y/yaw in start base frame
    std::array<double,9> covariance{};
    std::vector<EvidenceId> upstream_evidence;
};
struct GlobalObservationKey {
    Stamp stamp{};
    std::uint64_t timeline_epoch{};
    FrameId map_frame,base_frame;
    EvidenceId evidence;
    std::vector<EvidenceId> upstream_evidence;
};
}
