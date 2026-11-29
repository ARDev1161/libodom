#pragma once
#include "odom/provenance.hpp"
namespace odom {
// Explicit comparable quantities and peer set. No universal fault thresholds.
// Scores are bounded policy weights, NOT calibrated fault probabilities.
struct CrossValidationPolicy {
    std::vector<SourceId> peers;
    std::vector<ObservationComponent> components;
    double agreement_nis{3.},disagreement_nis{9.};
    double minimum_peer_trust{.7},minimum_trust{.1};
    double decrease_factor{.5},recovery_step{.1};
    unsigned bad_after{2},good_after{3};
};
bool valid_cross_validation(const SourceConfig&);
struct IndependentReference {
    SourceId source;
    std::vector<SourceId> peers;
    Stamp stamp{};
    CrossState state{CrossState::insufficient};
};
void apply_cross_validation(SourceDiagnostics&,const CrossValidationPolicy&,CrossState);
}
