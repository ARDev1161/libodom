#pragma once
#include "odom/backends/gtsam.hpp"
#include "odom/metric_motion.hpp"
namespace odom::graph {
struct State {
    Stamp stamp{};
    PlanarState x{PlanarState::Zero()};
    PlanarCovariance p{PlanarCovariance::Zero()};
};
struct Query {
    Status status{Status::uninitialized};
    std::optional<State> state;
};
// Numerical graph primitive, intentionally not a registered estimator.
// Immutable published window; cheap copies share a snapshot, mutation copies
// the actual upstream Bayes tree. All access is serialized by the caller.
// Additive start-base relative pose chart. Derivatives of predicted
// displacement, not of measurement-minus-prediction.
struct RelativePrediction {
    Eigen::Vector3d value;
    Eigen::Matrix<double,3,6> first,second;
};
RelativePrediction relative_prediction(const PlanarState&,const PlanarState&);
class Window {
public:
    explicit Window(GtsamWindowOptions={},std::shared_ptr<const IMotionModel> = {});
    Status initialize(Stamp,const PlanarState&,const PlanarCovariance&);
    Status append(Stamp);
    Status observe(Stamp,ObservationFunction,const Eigen::MatrixXd&);
    Status observe_relative(const RelativeBasePose&);
    Query at(Stamp)const;
    Query latest()const;
    std::optional<Stamp> oldest()const noexcept;
    std::size_t node_count()const noexcept;
    std::size_t factor_slots()const noexcept;
    void clear()noexcept{data_.reset();}
private:
    struct Data;
    GtsamWindowOptions options_;
    std::shared_ptr<const IMotionModel> motion_;
    std::shared_ptr<const Data> data_;
};
}
