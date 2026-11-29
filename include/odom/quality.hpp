#pragma once
#include "odom/types.hpp"
#include <variant>
namespace odom {
enum class EvidenceKind { quality, context };
enum class EvidenceType { scalar, boolean, integer, enumeration };
using EvidenceValue=std::variant<double,bool,std::int64_t,std::string>;
struct QualityEvidence {
    SourceHandle source;
    Stamp stamp{};
    std::optional<std::uint64_t> sequence;
    std::optional<Stamp> valid_for;
    std::string producer,metric,unit;
    std::uint32_t schema_version{1};
    EvidenceKind kind{EvidenceKind::quality};
    EvidenceValue value{0.};
    std::vector<std::string> provenance; // opaque producer/evidence IDs; no independence inferred
};
struct EvidenceSchema {
    std::string producer,metric,unit;
    EvidenceKind kind{EvidenceKind::quality};
    EvidenceType type{EvidenceType::scalar};
    std::uint32_t version{1};
    Stamp max_age_ns{1000000000};
    bool required{false};
    std::optional<double> minimum,maximum;
    std::vector<std::string> enum_values;
};
enum class EvidenceState { missing, valid, stale, future, mismatched };
struct EvidenceDiagnostic {
    std::string metric;
    EvidenceState state{EvidenceState::missing};
    bool required{false};
    std::optional<QualityEvidence> evidence;
};
// Configured thresholds describe transport/acceptance health, NOT trust or
// independent fault attribution. Default sources need no quality metrics.
struct SourceHealthPolicy {
    unsigned reject_after{3};
    unsigned recover_after{2};
    std::vector<EvidenceSchema> schemas;
};
bool valid_health_policy(const SourceHealthPolicy&);
bool valid_evidence_envelope(const QualityEvidence&);
bool matches_schema(const QualityEvidence&,const EvidenceSchema&);
EvidenceState evidence_state(const QualityEvidence&,const EvidenceSchema&,Stamp now,
    std::optional<std::uint64_t> sequence,std::optional<Stamp> acquisition);
}
