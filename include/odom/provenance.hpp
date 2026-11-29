#pragma once
#include "odom/measurement_descriptor.hpp"
#include <map>
namespace odom {
struct SourceProvenance {
    std::vector<std::string> physical_sources, correlation_groups, failure_groups;
    std::vector<SourceId> dependencies; // contributing upstream source IDs (including past priors)
    bool complete{false}; // integrator declaration, never inferred from different topic names
};
enum class ProvenanceRelation { same_source, correlated, shared_failure, unknown, declared_independent };
bool valid_provenance(const SourceConfig&);
bool valid_evidence_ids(const std::vector<EvidenceId>&);
// Recursively expand known registered dependencies; reject cycles and excessive expansion.
std::optional<SourceProvenance> expand_provenance(const SourceConfig&,const std::vector<SourceConfig>&);
ProvenanceRelation provenance_relation(const SourceId&,const SourceProvenance&,const SourceId&,const SourceProvenance&);
enum class PairState { insufficient, incompatible, not_independent, agreement, ambiguous_disagreement };
struct PairConsistency {
    PairState state{PairState::insufficient};
    ProvenanceRelation relation{ProvenanceRelation::unknown};
    std::optional<Stamp> stamp;
    std::vector<ObservationComponent> common_components;
    std::optional<double> nis;
};
PairConsistency compare_pair(const ResolvedMeasurement&,const MeasurementDescriptor&,
    const ResolvedMeasurement&,const MeasurementDescriptor&,ProvenanceRelation,double threshold,
    const std::vector<ObservationComponent>& selected={});
class EvidenceLedger {
public:
    static constexpr std::size_t max_streams=256;
    // Caller checks current source ownership before committing; old epochs and
    // nonincreasing sequence are conservatively rejected, even for late data.
    Status check(const Measurement&)const;
    std::optional<SourceId> owner(const std::string&)const;
    void commit(const Measurement&);
private:
    struct Watermark {std::uint64_t epoch{},sequence{};SourceId owner;};
    std::map<std::string,Watermark> streams_;
};
}
