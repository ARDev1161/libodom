#pragma once
#include "odom/fusion.hpp"
#include <Eigen/Core>
#include <functional>
namespace odom {
using PlanarState=Eigen::Matrix<double,6,1>; // odom x,y,yaw; body vx,vy,wz
using PlanarCovariance=Eigen::Matrix<double,6,6>;
struct LinearizedObservation {
    Eigen::VectorXd residual;
    Eigen::MatrixXd jacobian; // derivative of prediction
};
using PlanarModel=std::function<std::optional<LinearizedObservation>(
    const ResolvedMeasurement&,const PlanarState&)>;
using PlanarModelRegistry=std::map<std::string,PlanarModel>;
PlanarModelRegistry default_planar_models();
struct PlanarOptions {
    FrameId reference_frame{"odom"};
    double linear_accel_noise{0.3};
    double angular_accel_noise{0.3};
    double initial_velocity_variance{10.0};
    double validity_timeout{0.5};
    double max_time_gap{5.0};
};
class PlanarEkf final : public IEstimatorBackend {
public:
    explicit PlanarEkf(PlanarOptions={},PlanarModelRegistry=default_planar_models());
    bool supports(const SourceConfig&) const override;
    Status update(const ResolvedMeasurement&) override;
    Status advance(Stamp) override;
    Estimate snapshot() const override;
private:
    Status predict(Stamp,PlanarState&,PlanarCovariance&) const;
    PlanarOptions options_;
    PlanarModelRegistry models_;
    PlanarState x_{PlanarState::Zero()};
    PlanarCovariance p_{PlanarCovariance::Zero()};
    std::optional<Stamp> stamp_,last_update_;
};
}
