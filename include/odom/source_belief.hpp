#pragma once
#include "odom/provenance.hpp"
namespace odom {
struct GaussianHypothesis {
    double weight{1.};
    std::vector<double> mean;
    std::vector<double> covariance; // row-major tangent covariance
};
// All components use SI units in the explicitly named expression frame.
// Only listed components are represented; no manufactured full pose.
struct SourceBelief {
    SourceHandle source;
    Stamp acquisition_stamp{},estimate_stamp{};
    FrameId frame,subject_frame;
    std::vector<ObservationComponent> components;
    std::vector<GaussianHypothesis> hypotheses; // one Gaussian or normalized mixture
    SourceProvenance provenance;
    std::vector<EvidenceId> evidence_ids;
};
struct SourceBeliefQuery {
    Status status{Status::unsupported};
    std::optional<SourceBelief> belief;
};
class ISourceBeliefProvider {
public:
    virtual ~ISourceBeliefProvider()=default;
    // Read-only; propagate from source-local evidence only. The provider
    // declares lineage including any shared priors. No implicit fusion.
    virtual SourceBeliefQuery belief_at(const SourceHandle&,Stamp)const=0;
};
bool valid_source_belief(const SourceBelief&);
}
