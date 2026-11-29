#include "marginal.hpp"
#include <basalt/vi_estimator/marg_helper.h>
#include <Eigen/QR>
#include <cmath>
#include <limits>
#include <set>
namespace odom::ceres_graph {
MarginalQuery marginalize(Eigen::MatrixXd j,Eigen::VectorXd r,Eigen::Index removed){
    const auto n=j.cols();
    if(removed<=0||removed>=n||n>1536||j.rows()<n||j.rows()>16384||
       r.size()!=j.rows()||!j.allFinite()||!r.allFinite())return {Status::invalid_measurement,{}};
    // Basalt QR uses a fixed absolute rank threshold. Reject ill-conditioned
    // and rank-deficient input before entering the assertion-based helper.
    // The same column order is used by the helper; no column pivoting here.
    Eigen::HouseholderQR<Eigen::MatrixXd> rank(j);
    Eigen::VectorXd d=rank.matrixQR().topLeftCorner(n,n).diagonal().cwiseAbs();
    const double threshold=std::max(64.*std::sqrt(std::numeric_limits<double>::epsilon()),d.maxCoeff()*1e-12);
    if(!d.allFinite()||d.minCoeff()<=threshold)return {Status::numerical_failure,{}};
    std::set<int> keep,drop;
    for(int i=0;i<n;++i)(i<removed?drop:keep).insert(i);
    MarginalPrior prior;
    basalt::MargHelper<double>::marginalizeHelperSqrtToSqrt(j,r,keep,drop,prior.jacobian,prior.residual);
    const auto k=n-removed;
    if(prior.jacobian.rows()!=k||prior.jacobian.cols()!=k||prior.residual.size()!=k||
       !prior.jacobian.allFinite()||!prior.residual.allFinite())return {Status::numerical_failure,{}};
    Eigen::HouseholderQR<Eigen::MatrixXd> check(prior.jacobian);
    if(check.matrixQR().diagonal().cwiseAbs().minCoeff()<=threshold)return {Status::numerical_failure,{}};
    return {Status::ok,std::move(prior)};
}
}
