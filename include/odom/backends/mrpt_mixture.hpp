#pragma once
#include "odom/global_hypotheses.hpp"
#include "odom/global_observation.hpp"
namespace odom {
struct GlobalMixtureOptions {
    std::size_t max_components{32}; // hard budget; no silent mode reduction
    Stamp max_step_ns{1000000000};
    double max_yaw_std_rad{0.35}; // local angular chart only
};
struct GlobalGaussianLikelihoodComponent {
    double probability{};
    std::array<double,3> map_pose{};
    std::array<double,9> covariance{};
};
// Calibrated conditional map-from-base Gaussian likelihood, NOT an external
// posterior. Alternatives are mutually exclusive; known mount already applied.
struct GlobalGaussianPoseObservation {
    GlobalObservationKey key;
    std::vector<GlobalGaussianLikelihoodComponent> alternatives;
};
class GlobalGaussianMixtureEstimator final : public IGlobalHypothesisProvider {
public:
    explicit GlobalGaussianMixtureEstimator(GlobalMixtureOptions={});
    ~GlobalGaussianMixtureEstimator() override;
    GlobalGaussianMixtureEstimator(const GlobalGaussianMixtureEstimator&)=delete;
    GlobalGaussianMixtureEstimator& operator=(const GlobalGaussianMixtureEstimator&)=delete;
    Status initialize(const GlobalPosterior&);
    Status predict(const GlobalRelativeMotion&);
    Status observe(const GlobalGaussianPoseObservation&);
    void reset() noexcept;
    GlobalPosteriorQuery posterior_at(const GlobalHypothesisRequest&) const override;
private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};
}
