#pragma once
#include "odom/inertial_gaussian.hpp"
#include "odom/provenance.hpp"
namespace odom {
struct InertialSessionOptions {
    // Integrator explicitly declares independent correction streams. Every
    // producer must list contributing upstream evidence; different names
    // alone are not proof of independence.
    std::string core_imu_stream;
    std::vector<std::string> independent_correction_streams;
    InertialNoise noise;
    Stamp freshness_ns{100000000};
};
struct InertialSessionSnapshot {
    Status status{Status::uninitialized};
    std::optional<InertialPosterior> posterior;
    std::uint64_t timeline_epoch{};
    bool imu_fresh{},trajectory_gap{};
};
// Serialized standalone draft; no hidden sample hold, no extrapolation,
// no assertion of global observability. Not an IEstimatorBackend yet.
class InertialSession {
public:
    explicit InertialSession(InertialSessionOptions);
    Status initialize(const InertialPosterior&,std::uint64_t timeline_epoch);
    // Explicit new epoch with caller-provided prior, never infer stationarity.
    // Preserve upstream evidence watermarks across epochs.
    Status reset(const InertialPosterior&,std::uint64_t timeline_epoch);
    Status predict(const InertialInterval&,std::uint64_t timeline_epoch,const EvidenceId& core_sample);
    InertialCorrectionQuery correct(const InertialObservation&,std::uint64_t timeline_epoch,
        const EvidenceId& primary,const std::vector<EvidenceId>& upstream,InertialCorrectionOptions={});
    Status declare_gap(Stamp now,std::uint64_t timeline_epoch);
    void invalidate_core_imu()noexcept{gap_=true;last_imu_.reset();}
    InertialSessionSnapshot snapshot(Stamp now)const;
private:
    InertialSessionOptions options_;
    std::optional<InertialPosterior> posterior_;
    std::optional<Stamp> last_imu_;
    std::uint64_t epoch_{};
    bool gap_{false};
    EvidenceLedger ledger_;
};
}
