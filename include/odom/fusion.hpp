#pragma once
#include "odom/types.hpp"
#include "odom/measurement_descriptor.hpp"
#include <map>
#include <memory>

namespace odom {
class ITransformProvider {
public:
    virtual ~ITransformProvider() = default;
    virtual std::optional<Transform> lookup(const FrameId& parent,
        const FrameId& child, Stamp stamp) const = 0;
};
class IEstimatorBackend {
public:
    virtual ~IEstimatorBackend() = default;
    virtual bool supports(const SourceConfig&) const = 0;
    // Legacy backends may omit descriptors: payload and covariance dimensions then coincide.
    virtual std::optional<MeasurementDescriptor> descriptor(const SourceConfig&) const {return std::nullopt;}
    // A failed update must leave the estimator unchanged.
    virtual Status update(const ResolvedMeasurement&) = 0;
    virtual Status advance(Stamp) = 0;
    virtual Estimate snapshot() const = 0;
};
class Fusion {
public:
    // Serialized caller contract: no concurrent calls in M1.
    Fusion(FrameId base, std::unique_ptr<IEstimatorBackend> backend,
           std::shared_ptr<const ITransformProvider> transforms);
    // Replace the entire source configuration atomically. Identical entries retain
    // identity/diagnostics; changed entries get a new generation and fresh sequence.
    Status configure_sources(const std::vector<SourceConfig>&);
    Status reset_source(const SourceId&);
    std::uint64_t config_revision() const noexcept {return config_revision_;}
    Status add_source(const SourceConfig&);
    Status remove_source(const SourceId&);
    Status set_enabled(const SourceId&, bool);
    std::optional<SourceHandle> source(const SourceId&) const;
    Status submit(const Measurement&);
    Status advance(Stamp);
    Estimate snapshot() const;
    std::vector<SourceDiagnostics> diagnostics() const;
private:
    struct Entry {
        SourceConfig config;
        SourceDiagnostics diag;
        std::optional<std::uint64_t> last_sequence;
    };
    FrameId base_;
    std::unique_ptr<IEstimatorBackend> backend_;
    std::shared_ptr<const ITransformProvider> transforms_;
    std::map<SourceId, Entry> sources_;
    std::uint64_t next_generation_{1};
    std::uint64_t config_revision_{0};
    std::optional<Stamp> cursor_;
};
} // namespace odom
