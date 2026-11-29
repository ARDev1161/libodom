#pragma once
#include "odom/global_hypotheses.hpp"
#include "odom/global_observation.hpp"
#include "odom/radio_fingerprint.hpp"
namespace odom {
struct GlobalParticleOptions {
    std::size_t max_particles{512};
    Stamp max_step_ns{1000000000};
    double resample_ess_fraction{0.5};
    std::uint32_t seed{1729};
};
using GlobalParticleMotion=GlobalRelativeMotion;
// Calibrated Gaussian good/fault measurement model (on R, metres).
// Bias is additive to predicted range in the fault branch; both component
// PDFs include their own normalization. Caller owns calibration.
struct RangeFaultModel {
    double good_probability{};
    double bias{},variance{};
};
struct GlobalRangeObservation {
    GlobalObservationKey key;
    std::array<double,3> map_anchor{},base_sensor{};
    double range{},variance{}; // fixed surveyed anchor, metres and metres squared
    std::optional<RangeFaultModel> fault;
};
struct GlobalLandmarkCandidate {
    std::array<double,3> map_pose{};
    double probability{}; // association prior, not posterior evidence
};
struct GlobalLandmarkObservation {
    GlobalObservationKey key;
    std::array<double,3> base_from_sensor{},sensor_from_landmark{};
    std::array<double,9> covariance{};
    std::vector<GlobalLandmarkCandidate> candidates; // mutually exclusive, <=16
};
class GlobalParticleEstimator final : public IGlobalHypothesisProvider {
public:
    explicit GlobalParticleEstimator(GlobalParticleOptions={});
    ~GlobalParticleEstimator() override;
    GlobalParticleEstimator(const GlobalParticleEstimator&)=delete;
    GlobalParticleEstimator& operator=(const GlobalParticleEstimator&)=delete;
    // Serialized calls; exact current time only. No local state mutation.
    Status initialize(const GlobalPosterior&);
    Status predict(const GlobalParticleMotion&);
    Status observe(const GlobalRangeObservation&);
    Status observe(const GlobalLandmarkObservation&);
    Status observe(const RadioFingerprintObservation&);
    void reset() noexcept;
    GlobalPosteriorQuery posterior_at(const GlobalHypothesisRequest&)const override;
private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};
}
