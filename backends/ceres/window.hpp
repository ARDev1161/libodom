#pragma once
#include "odom/backends/ceres.hpp"
#include "odom/metric_motion.hpp"
#include "../graph_math.hpp"
namespace odom::ceres_graph {
struct State {
    Stamp stamp{};
    PlanarState x{PlanarState::Zero()};
    PlanarCovariance p{PlanarCovariance::Zero()};
};
struct Query {
    Status status{Status::uninitialized};
    std::optional<State> state;
};
using graph_math::relative_prediction;
class Window {
public:
    explicit Window(CeresWindowOptions={},std::shared_ptr<const IMotionModel> = {});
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
    CeresWindowOptions options_;
    std::shared_ptr<const IMotionModel> motion_;
    std::shared_ptr<const Data> data_;
};
}
