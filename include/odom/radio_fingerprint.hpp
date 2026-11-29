#pragma once
#include "odom/types.hpp"
namespace odom {
enum class RadioTechnology { wifi, ble, jointly_calibrated };
struct RadioFingerprintRegion {
    std::array<double,2> min_xy{},max_xy{}; // half-open rectangle in map coordinates
    double likelihood{}; // calibrated relative p(scan | receiver in region), not p(region | scan)
};
inline constexpr std::size_t max_radio_fingerprint_regions=64;
// Calibrated fault likelihood for the same observed scan and common scale
// as every region likelihood. This is not a source reliability policy score.
struct RadioFaultLikelihood {
    double good_probability{};
    double fault_likelihood{}; // state-independent p(scan | fault), same relative scale
};
struct RadioFingerprintObservation {
    Stamp stamp{};
    std::uint64_t timeline_epoch{};
    FrameId map_frame,base_frame;
    EvidenceId evidence; // original scan identity, not classifier output sequence
    RadioTechnology technology{RadioTechnology::wifi};
    std::string calibration_revision;
    std::array<double,2> base_receiver_xy{}; // known rigid receiver origin
    double outside_likelihood{}; // calibrated likelihood outside listed regions; never implicit zero
    std::vector<RadioFingerprintRegion> regions; // disjoint; multiple separated matches allowed
    std::vector<EvidenceId> upstream_evidence; // distinct original contributors, not independent votes
    std::optional<RadioFaultLikelihood> fault;
};
// All likelihoods positive <=1 and share one arbitrary common scale for the
// same observation. Do not pass classifier posterior scores as likelihoods.
// Calibration and raw RSSI extraction are external; no independence assumed
// between overlapping scans, Wi-Fi/BLE derived from the same evidence, or map priors.
Status validate_radio_fingerprint(const RadioFingerprintObservation&);
// Validates observation and canonical planar map-from-base pose before evaluation.
struct RadioLikelihoodQuery { Status status{Status::unsupported}; std::optional<double> log_likelihood; };
RadioLikelihoodQuery radio_fingerprint_log_likelihood(const RadioFingerprintObservation&,const std::array<double,3>& map_pose);
// Caller must have validated the immutable observation once. Bounded O(regions).
RadioLikelihoodQuery evaluate_validated_radio_fingerprint(const RadioFingerprintObservation&,const std::array<double,3>& map_pose);
}
