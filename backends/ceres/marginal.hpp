#pragma once
#include "odom/types.hpp"
#include <Eigen/Core>
namespace odom::ceres_graph {
struct MarginalPrior {
    Eigen::MatrixXd jacobian;
    Eigen::VectorXd residual;
};
struct MarginalQuery {
    Status status{Status::unsupported};
    std::optional<MarginalPrior> prior;
};
// Input is one whitened connected blanket, at a fixed reference state.
// Columns 0..removed-1 are eliminated; remaining columns kept in order.
// The upstream QR routine is called only for a checked full-rank partition.
MarginalQuery marginalize(Eigen::MatrixXd,Eigen::VectorXd,Eigen::Index removed);
}
