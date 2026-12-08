#pragma once
#include "odom/fusion.hpp"
#include "odom/planar_motion_model.hpp"
#include "odom/uncertainty_model.hpp"
#include <functional>
namespace odom {
struct LinearizedObservation {
    Eigen::VectorXd residual;
    Eigen::MatrixXd jacobian; // derivative of prediction
    std::vector<std::size_t> periodic_rows; // angle innovations in radians, modulo 2*pi
};
struct ObservationPrediction {
    Eigen::VectorXd value; // predicted payload
    Eigen::MatrixXd jacobian; // prediction derivative in residual tangent
};
using PredictionFunction=std::function<std::optional<ObservationPrediction>(
    const ResolvedMeasurement&,const PlanarState&)>;
using ResidualFunction=std::function<std::optional<Eigen::VectorXd>(
    const Measurement&,const Eigen::VectorXd&)>;
struct PlanarModel {
    MeasurementDescriptor descriptor;
    PredictionFunction predict;
    ResidualFunction residual; // optional custom tangent residual; default z-h
};
std::optional<LinearizedObservation> linearize_observation(
    const PlanarModel&,const ResolvedMeasurement&,const PlanarState&,const std::string& layout=planar_state_layout);
bool valid_planar_model(const PlanarModel&,const std::string& layout=planar_state_layout);
inline constexpr const char* reference_linear_state_layout="planar6.reference_velocity";
using PlanarModelRegistry=std::map<std::string,PlanarModel>;
PlanarModelRegistry default_planar_models();
struct PlanarOptions {
    FrameId reference_frame{"odom"};
    double linear_accel_noise{0.3};
    double angular_accel_noise{0.3};
    double initial_velocity_variance{10.0};
    double validity_timeout{0.5};
    double max_time_gap{5.0};
    double initial_pose_variance{1e-9}; // local gauge, strictly positive for sigma-point filters
    Stamp forecast_horizon_ns{1000000000};
    double coast_timeout{1.0}; // max seconds from last physical correction, additionally bounded by max_time_gap
    double observability_relative_threshold{1e-8};
    // false: a pseudo observation (model constraint such as nonholonomic_lateral) may constrain
    // velocities but must not shrink the pose (x, y, yaw) covariance through its correlation
    // with them; the pose block is restored to its pre-update value (a PSD addition).
    bool pseudo_observations_reduce_pose_uncertainty{true};
};
// Nonlinear callbacks are evaluated at arbitrary candidate states, not only at the
// current mean. Angular innovations use explicit periodic rows.
using MotionFunction=std::function<MotionPrediction(const PlanarState&)>;
using ObservationFunction=std::function<std::optional<LinearizedObservation>(const PlanarState&)>;
// Uses a positive-definite solve, not an explicit inverse.
InnovationQuery make_innovation_statistics(const Eigen::VectorXd&,const Eigen::MatrixXd&,InnovationKind);
// Numerical state is immutable after publication. Implementations may copy
// the snapshot into a new bank but must never mutate through a const pointer.
// Null means no initialized bank (initialization/reset/gap).
class IPlanarFilterState {public: virtual ~IPlanarFilterState()=default;};
using PlanarFilterState=std::shared_ptr<const IPlanarFilterState>;
// Full, non-lossy numerical Gaussian posterior in the declared state chart.
// Not a checkpoint: source history and timeline ownership stay with the estimator.
struct GaussianPosterior {
    std::string layout;
    FrameId reference_frame;
    std::optional<Stamp> stamp;
    std::uint64_t timeline_epoch{};
    PlanarState mean;
    PlanarCovariance covariance;
};
class IPlanarFilter {
public:
    virtual ~IPlanarFilter()=default;
    virtual const char* name() const noexcept=0;
    virtual const char* state_layout()const noexcept{return planar_state_layout;}
    virtual bool supports_dimension(std::size_t n) const noexcept=0;
    virtual bool supports_innovation()const noexcept{return false;}
    // Opt-in: no hidden numerical state; accept the complete posterior without mutation.
    virtual Status accept_gaussian_posterior(const GaussianPosterior&)const{return Status::unsupported;}
    virtual InnovationQuery innovation(const PlanarState&,const PlanarCovariance&,
        const ObservationFunction&,const Eigen::MatrixXd&)const{return {};}
    // On failure leave x and p unchanged. No hidden posterior or mutable filter state.
    virtual Status predict(PlanarState& x,PlanarCovariance& p,
        const MotionFunction&,const PlanarCovariance& process_noise) const=0;
    virtual Status correct(PlanarState& x,PlanarCovariance& p,
        const ObservationFunction&,const Eigen::MatrixXd& noise) const=0;
    // Optional stateful mode bank. The estimator owns all published snapshots.
    // Stateful strategies own their motion hypotheses; injected motion is
    // disallowed, dt is elapsed seconds, common fn/Q are available as context.
    // On failure leave x, p and bank unchanged. Existing stateless methods
    // remain the default and need no extra storage/allocation.
    virtual bool supports_mode_bank()const noexcept{return false;}
    virtual Status predict_with_state(PlanarState& x,PlanarCovariance& p,const MotionFunction& fn,
        const PlanarCovariance& q,double,PlanarFilterState& bank)const{
        return bank?Status::invalid_configuration:predict(x,p,fn,q);
    }
    virtual InnovationQuery innovation_with_state(const PlanarState& x,const PlanarCovariance& p,
        const ObservationFunction& fn,const Eigen::MatrixXd& r,const PlanarFilterState& bank)const{
        return bank?InnovationQuery{Status::invalid_configuration,{}}:innovation(x,p,fn,r);
    }
    virtual Status correct_with_state(PlanarState& x,PlanarCovariance& p,const ObservationFunction& fn,
        const Eigen::MatrixXd& r,PlanarFilterState& bank)const{
        return bank?Status::invalid_configuration:correct(x,p,fn,r);
    }
    virtual std::optional<MotionModeDistribution> motion_modes(const PlanarFilterState&)const{return {};}
};
// Provided by the optional mherb EKF backend target.
std::unique_ptr<const IPlanarFilter> make_mherb_ekf();
class PlanarEstimator final : public IEstimatorBackend {
public:
    // Omitted/null motion model selects the existing constant-body-velocity default.
    // Custom motion owns its noise parameters; PlanarOptions noise fields configure the default only.
    explicit PlanarEstimator(std::unique_ptr<const IPlanarFilter>,PlanarOptions={},
        PlanarModelRegistry=default_planar_models(),std::unique_ptr<const IMotionModel> motion=nullptr,
        std::optional<FrameId> reference_linear_base=std::nullopt);
    std::optional<GaussianPosterior> gaussian_posterior()const;
    // Switch only numerical strategy; motion, measurement models, sources and
    // entire estimator state are preserved. Invalidates instance checkpoints.
    Status switch_filter(std::unique_ptr<const IPlanarFilter>);
    const char* filter_name() const noexcept {return filter_->name();}
    FrameId local_reference_frame()const override{return options_.reference_frame;}
    bool supports(const SourceConfig&) const override;
    std::optional<BackendCapabilities> capabilities()const override;
    bool supports_adaptive_noise()const noexcept override{return true;}
    std::optional<MeasurementDescriptor> descriptor(const SourceConfig&) const override;
    Status update(const ResolvedMeasurement&) override;
    UpdateReport update_report(const ResolvedMeasurement&)override;
    Status advance(Stamp) override;
    Estimate snapshot() const override;
    TemporalCapabilities temporal_capabilities()const noexcept override{return {true,false};}
    std::shared_ptr<const IBackendCheckpoint> checkpoint()const override;
    Status restore(const IBackendCheckpoint&)override;
    Status reset(ResetMode)override;
    void forget_source(const SourceHandle&)noexcept override;
    Status add_position_variance(const std::array<double,4>&)override;
    Status adjust_position_covariance(const std::array<double,4>&)override;
    EstimateQuery predict_at(Stamp)const override;
    TrajectoryQuery predict_trajectory(Stamp horizon_ns,Stamp step_ns)const override;
private:
    struct Checkpoint;
    std::shared_ptr<const int> checkpoint_owner_{std::make_shared<const int>(0)};
    struct RecentInformation {std::uint64_t generation{};Stamp stamp{};PlanarCovariance information;bool pseudo{};double timeout{};};
    using RecentMap=std::map<SourceId,RecentInformation>;
    RecentMap recent_;
    bool held_{false},gap_{false};
    Status propagate(std::optional<Stamp>,Stamp,PlanarState&,PlanarCovariance&,PlanarFilterState&,bool&,bool&)const;
    PlanarObservability observability(const PlanarState&,const PlanarCovariance&,std::optional<Stamp>,bool,bool)const;
    Status predict_between(std::optional<Stamp>,Stamp,PlanarState&,PlanarCovariance&,PlanarFilterState&)const;
    Estimate make_estimate(const PlanarState&,const PlanarCovariance&,std::optional<Stamp>,const PlanarFilterState&,bool held,bool gap)const;
    bool valid_bank(const PlanarFilterState&,const PlanarFilterState&,bool measurement_updated)const;
    std::unique_ptr<const IPlanarFilter> filter_;
    PlanarOptions options_;
    std::unique_ptr<const IMotionModel> motion_;
    PlanarModelRegistry models_;
    std::optional<FrameId> reference_linear_base_;
    std::string layout_;
    PlanarState x_{PlanarState::Zero()};
    PlanarCovariance p_{PlanarCovariance::Zero()};
    PlanarFilterState bank_;
    std::optional<Stamp> stamp_,last_update_;
    std::uint64_t epoch_{};
};
}
