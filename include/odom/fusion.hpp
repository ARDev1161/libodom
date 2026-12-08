#pragma once
#include "odom/types.hpp"
#include "odom/measurement_descriptor.hpp"
#include "odom/data_source.hpp"
#include "odom/temporal_coordinator.hpp"
#include "odom/backend_capabilities.hpp"
#include "odom/adaptive_noise.hpp"
#include "odom/provenance.hpp"
#include "odom/cross_validation.hpp"
#include "odom/source_belief.hpp"
#include "odom/local_global.hpp"
#include <map>
#include <memory>

namespace odom {
class ITransformProvider {
public:
    virtual ~ITransformProvider() = default;
    virtual std::optional<Transform> lookup(const FrameId& parent,
        const FrameId& child, Stamp stamp) const = 0;
    // Optional acquisition-time mount velocity. No differencing or zero fallback.
    virtual std::optional<MountTwist> lookup_mount_twist(const FrameId&,const FrameId&,Stamp)const{return std::nullopt;}
};
// Opaque, immutable checkpoint belonging to the creating backend instance.
// A backend advertising delayed replay must restore its own checkpoints reliably.
class IBackendCheckpoint {
public:
    virtual ~IBackendCheckpoint()=default;
};
class IEstimatorBackend {
public:
    virtual ~IEstimatorBackend() = default;
    virtual bool supports(const SourceConfig&) const = 0;
    // Legacy external backends may omit this; explicit negotiation then fails closed.
    virtual std::optional<BackendCapabilities> capabilities()const{return std::nullopt;}
    virtual bool supports_adaptive_noise()const noexcept{return false;}
    virtual FrameId local_reference_frame()const{return {};}
    // Legacy backends may omit descriptors: payload and covariance dimensions then coincide.
    virtual std::optional<MeasurementDescriptor> descriptor(const SourceConfig&) const {return std::nullopt;}
    // A failed update must leave the estimator unchanged.
    virtual Status update(const ResolvedMeasurement&) = 0;
    // Optional statistics. Never silently bypass an explicitly requested gate.
    virtual UpdateReport update_report(const ResolvedMeasurement& m){
        if(m.config.innovation_gate_nis||m.config.adaptive_noise||m.config.cross_validation||m.adaptive_noise_scale!=1.)return {Status::unsupported,{},{}};
        return {update(m),{},{}};
    }
    // Native graph update at a retained historical acquisition stamp.
    // Must leave the live snapshot stamp and state unchanged on failure,
    // and leave the live stamp unchanged on success. No replay/checkpoint
    // requirement or implicit fallback to a current-time correction.
    virtual UpdateReport update_late_report(const ResolvedMeasurement&){return {};}
    virtual Status advance(Stamp) = 0;
    virtual Estimate snapshot() const = 0;
    virtual TemporalCapabilities temporal_capabilities()const noexcept{return {};}
    virtual std::shared_ptr<const IBackendCheckpoint> checkpoint()const{return {};}
    virtual Status restore(const IBackendCheckpoint&){return Status::unsupported;}
    // Failure must preserve state and checkpoint ownership.
    virtual Status reset(ResetMode){return Status::unsupported;}
    // Remove recent observability evidence, not historical posterior contributions.
    virtual void forget_source(const SourceHandle&)noexcept{}
    // Add a symmetric PSD 2x2 block (row-major, m^2) to the covariance of the planar position
    // (x, y in the local reference frame) of the current posterior. Used for explicitly
    // modelled, otherwise unrepresented position risk (e.g. unknown persistent lateral drift
    // while only a model supports vy). Backends without a planar position state: unsupported.
    virtual Status add_position_variance(const std::array<double,4>&){return Status::unsupported;}
    // Add a symmetric (possibly indefinite) 2x2 change to the planar position covariance; the
    // backend rejects it unless the full covariance stays positive semidefinite.
    virtual Status adjust_position_covariance(const std::array<double,4>&){return Status::unsupported;}
    virtual EstimateQuery predict_at(Stamp)const{return {};}
    virtual TrajectoryQuery predict_trajectory(Stamp,Stamp)const{return {};}
};
class IPlanarFilter;
class Fusion {
public:
    // Serialized caller contract: no concurrent calls in M1.
    Fusion(FrameId base, std::unique_ptr<IEstimatorBackend> backend,
           std::shared_ptr<const ITransformProvider> transforms);
    // Replace the entire source configuration atomically. Identical entries retain
    // identity/diagnostics; changed entries get a new generation and fresh sequence.
    Status configure_sources(const std::vector<SourceConfig>&);
    // Serialized, compatible stateless planar Gaussian strategy replacement.
    // Reject queued input; successful switch establishes a replay boundary.
    Status switch_planar_filter(std::unique_ptr<const IPlanarFilter>);
    std::optional<BackendCapabilities> backend_capabilities()const{return backend_->capabilities();}
    // Validate a proposed profile before using it; no backend replacement/fallback.
    Status check_backend_requirements(const BackendRequirements&)const;
    Status reset_source(const SourceId&);
    // Unknown persistent lateral motion of the base (axle) during a model-only interval:
    // adds variance_m2 (m^2) along the current body-lateral axis of the estimate, expressed in
    // the local reference frame. Not stored in replay history, so it is unsupported with
    // rewind_and_replay / fixed_lag. It only adds uncertainty; it never moves the estimate.
    Status add_lateral_position_variance(double variance_m2);
    double lateral_position_variance_added()const noexcept{return lateral_variance_added_;}
    // Rotation-aware model-drift budget. An unknown lateral axle speed b ~ N(0, sigma^2), constant
    // over one model-only interval, displaces the base by b*m with m = integral of the body-lateral
    // axis n(t) (reference frame) over model time. The covariance of that displacement is
    // sigma^2*m*m^T, NOT a sum of per-step lateral terms: after a 180 deg turn m points along
    // the INITIAL heading. Each call adds n(current heading)*dtau_s to m and moves the interval's
    // block in the position covariance to sigma^2*m*m^T. Blocks of closed intervals stay.
    // Unsupported with replay/fixed_lag. Never moves the mean.
    Status accumulate_lateral_drift(double sigma_m_s,double dtau_s);
    void begin_lateral_drift_interval()noexcept{drift_m_={0.,0.};drift_block_={0.,0.,0.,0.};}
    std::array<double,4> lateral_drift_block()const noexcept{return drift_block_;}   // current interval, m^2
    std::array<double,2> lateral_drift_vector()const noexcept{return drift_m_;}       // m (s), reference frame
    // Explicit new clock epoch. Stops transports, discards pending measurements,
    // rotates all handles, and invalidates checkpoints; no implicit time rewind.
    Status reset_timeline(ResetMode);
    std::uint64_t timeline_epoch()const noexcept{return timeline_epoch_;}
    // Attachment ownership is explicit; changed/removed/reset sources are stopped
    // and must be reattached for their new generation. Direct submit remains valid.
    Status attach_source(const SourceId&,std::unique_ptr<IDataSource>,std::size_t capacity=64,
                         std::unique_ptr<ISourceProcessor> = {});
    Status detach_source(const SourceId&);
    // Serialized consumer; accepted observations pass through ordinary submit.
    // Evidence is schema-validated independently; invalid optional evidence
    // never silently modifies motion observations or estimator trust.
    SourceDrain drain_source(const SourceId&,std::size_t max_events=64);
    std::uint64_t config_revision() const noexcept {return config_revision_;}
    Status add_source(const SourceConfig&);
    Status remove_source(const SourceId&);
    Status set_enabled(const SourceId&, bool);
    std::optional<SourceHandle> source(const SourceId&) const;
    Status submit(const Measurement&);
    Status submit_evidence(const QualityEvidence&);
    std::vector<EvidenceDiagnostic> evidence_at(const SourceId&,Stamp now)const;
    Status configure_temporal(const TemporalOptions&);
    // In reject_late mode ingest corrects immediately. In reorder mode a queued
    // status is NOT a successful estimator update. Drain at explicit/ready watermark.
    Status ingest(const Measurement&);
    TemporalDrain flush_until(Stamp);
    TemporalDrain flush_ready();
    std::size_t pending_measurements()const noexcept{return temporal_.size();}
    std::vector<SourceDiagnostics> diagnostics_at(Stamp now)const;
    Status advance(Stamp);
    Estimate snapshot() const;
    Status configure_pose_history(PoseHistoryOptions);
    // Dedicated global input path, separate from local Measurement/SourceConfig.
    Status configure_global_alignment(std::unique_ptr<GlobalAlignment>);
    Status submit_global_pose(AbsolutePlanarPose,bool relocalize=false);
    Status submit_global_position(AbsolutePlanarPosition);
    Status submit_global_posterior(const GlobalPosterior&,const GlobalSelectionOptions&,
                                   const EvidenceId& posterior_revision,bool relocalize=false);
    Status reset_global_alignment();
    AnchorQuery global_anchor_at(Stamp)const;
    GlobalPoseQuery global_pose_at(Stamp)const;
    std::optional<GlobalCorrectionEvent> last_global_correction()const;
    LocalPoseQuery local_pose_at(Stamp stamp)const{return local_pose_history_.at(stamp);}
    std::size_t local_pose_history_size()const noexcept{return local_pose_history_.size();}
    EstimateQuery predict_at(Stamp stamp)const;
    TrajectoryQuery predict_trajectory(Stamp horizon_ns,Stamp step_ns)const;
    std::size_t replay_history_size()const noexcept{return history_.size();}
    std::vector<SourceDiagnostics> diagnostics() const;
    ProvenanceRelation relation(const SourceId&,const SourceId&)const;
    PairConsistency compare_sources(const SourceId&,const SourceId&,double nis_threshold)const;
    // Close an acquisition-time comparison group explicitly, once per stamp.
    // Also automatically closes the prior group on a newer validated observation.
    Status evaluate_trust(Stamp);
    // Diagnostic only. Requested frame/subject must match exactly; no invented
    // conversion, fusion, or promotion of a partial belief to full pose.
    SourceBeliefQuery source_belief_at(const SourceId&,Stamp,const FrameId&,const FrameId&)const;
private:
    Status submit_impl(const Measurement&,bool record_receipt);
    struct Entry {
        SourceConfig config;
        SourceDiagnostics diag;
        std::optional<std::uint64_t> last_sequence;
        std::map<std::string,QualityEvidence> evidence;
        std::optional<std::pair<Stamp,std::optional<std::uint64_t>>> last_noise_evidence;
        std::optional<std::uint64_t> last_noise_sequence;
        SourceProvenance lineage;
        std::optional<ResolvedMeasurement> latest_comparable;
        std::optional<std::uint64_t> cross_sample_sequence;
        std::optional<Stamp> interval_floor; // generation/config activation boundary
    };
    static void note_receipt(Entry&,const Measurement&);
    static Status reject_input(Entry&,Status);
    static void accept_health(Entry&,Stamp,std::optional<Stamp> previous);
    static void initialize_health(Entry&);
    std::optional<Stamp> cross_group_,cross_closed_;
    void close_cross_before(Stamp);
    void cache_cross_sample(Entry&,const ResolvedMeasurement&);
    static void update_adaptive_noise(Entry&,const Measurement&,const UpdateReport&);
    struct HistoryEvent {
        Stamp stamp{};
        std::optional<ResolvedMeasurement> observation;
        std::shared_ptr<const IBackendCheckpoint> before;
    };
    double lateral_variance_added_{};
    std::array<double,2> drift_m_{};
    std::array<double,4> drift_block_{};
    bool replay_enabled()const noexcept{return temporal_.options().policy==TemporalPolicy::rewind_and_replay;}
    bool fixed_lag_enabled()const noexcept{return temporal_.options().policy==TemporalPolicy::fixed_lag;}
    Status graph_late(const ResolvedMeasurement&,UpdateReport&);
    void invalidate_history();
    void trim_history();
    Status replay_late(const ResolvedMeasurement&,UpdateReport&);
    std::vector<HistoryEvent> history_;
    std::optional<Stamp> history_floor_;
    std::map<SourceId,std::optional<std::uint64_t>> history_floor_sequences_;
    FrameId base_;
    std::unique_ptr<IEstimatorBackend> backend_;
    std::shared_ptr<const ITransformProvider> transforms_;
    std::map<SourceId, Entry> sources_;
    std::map<SourceId,std::unique_ptr<SensorInstance>> attached_;
    TemporalCoordinator temporal_;
    LocalPoseHistory local_pose_history_;
    std::unique_ptr<GlobalAlignment> global_alignment_;
    LocalPoseSample local_sample(const Estimate&)const;
    LocalPoseQuery local_for_global(Stamp)const;
    void decorate_global(Estimate&)const;
    void record_local_pose();
    EvidenceLedger evidence_ledger_;
    std::uint64_t next_generation_{1};
    std::uint64_t config_revision_{0};
    std::uint64_t timeline_epoch_{0};
    std::optional<Stamp> cursor_;
};
} // namespace odom
