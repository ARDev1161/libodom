#pragma once
#include "odom/types.hpp"
#include <functional>
#include <variant>
#include <cstddef>

namespace odom {
// Transport-neutral, typed numerical samples. A registered processor defines
// the schema, units and dimensions; no opaque driver/ROS object is required.
struct NumericSample {
    SourceHandle source;
    Stamp stamp{};
    std::optional<Stamp> start_stamp;
    std::uint64_t sequence{};
    std::string schema;
    std::vector<double> value;
    std::vector<double> covariance;
    std::optional<Stamp> arrival_stamp;
};
enum class EvidenceKind { quality, context };
// Preliminary transport envelope. M5 defines semantic schema validation and
// trust consumption. Merely receiving evidence does not change the estimator.
struct QualityEvidence {
    SourceHandle source;
    Stamp stamp{};
    std::optional<std::uint64_t> sequence;
    std::optional<Stamp> valid_for;
    std::string producer, metric, unit;
    std::uint32_t schema_version{1};
    EvidenceKind kind{EvidenceKind::quality};
    std::variant<double,bool,std::int64_t,std::string> value{0.};
};
using SourceEvent=std::variant<Measurement,NumericSample,QualityEvidence>;
using SourceSink=std::function<Status(SourceEvent)>;

class IDataSource {
public:
    virtual ~IDataSource()=default;
    // May invoke sink from producer threads, including synchronously during start.
    // Return non-ok if start fails; stop must be safe even after failed start.
    virtual Status start(SourceHandle,SourceSink)=0;
    // Stop and drain producer callbacks; no exception and no calls into Fusion.
    virtual void stop() noexcept=0;
};
struct ProcessedSample {
    std::optional<Measurement> observation;
    std::vector<QualityEvidence> evidence;
};
class ISourceProcessor {
public:
    virtual ~ISourceProcessor()=default;
    // Serialized consumer thread only; processor state belongs to one instance.
    // nullopt rejects this sample. Never change its source generation.
    virtual std::optional<ProcessedSample> process(const NumericSample&)=0;
    virtual void reset() noexcept=0;
};
struct SourceDispatch {
    Status status{Status::ok};
    std::optional<Measurement> observation;
    std::vector<QualityEvidence> evidence;
};
struct SourceDrain {
    Status status{Status::ok};
    std::vector<SourceDispatch> events;
};
class SensorInstance final {
public:
    SensorInstance(SourceHandle,std::unique_ptr<IDataSource>,
        std::size_t capacity,std::unique_ptr<ISourceProcessor> = {});
    ~SensorInstance();
    SensorInstance(const SensorInstance&)=delete;
    SensorInstance& operator=(const SensorInstance&)=delete;
    Status start();
    void stop() noexcept;
    // Take a bounded snapshot of the mailbox; process raw samples on caller thread.
    SourceDrain drain(std::size_t max_events);
private:
    struct Mailbox;
    SourceHandle handle_;
    std::unique_ptr<IDataSource> source_;
    std::unique_ptr<ISourceProcessor> processor_;
    std::shared_ptr<Mailbox> mailbox_;
    bool started_{false};
    bool used_{false}; // one lifecycle per generation
};
}
