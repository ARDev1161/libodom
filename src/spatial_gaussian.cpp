#include "odom/spatial_gaussian.hpp"
#include <kalman/linear_filter.hpp>
#include <Eigen/Cholesky>
#include <cmath>
#include <utility>
namespace odom {
namespace {
template<class Mat>bool spd(const Mat& p){
    return p.allFinite()&&p.isApprox(p.transpose(),1e-10)&&Eigen::LLT<Mat>(p).info()==Eigen::Success;
}
bool valid_prior(const SpatialGaussianPosterior& p){
    return spd(p.covariance)&&spatial_boxplus(p.mean,SpatialError::Zero()).status==Status::ok;
}
template<int N>SpatialGaussianQuery correction(const SpatialGaussianPosterior& p,
        const SpatialLinearizedObservation& o,const SpatialCorrectionOptions& options){
    using KF=kalman::LinearFilter<12,N,double>;
    const typename KF::Observation H=o.jacobian;
    const typename KF::MeasCov R=o.covariance;
    const typename KF::Measurement z=o.residual;
    // The upstream filter operates on a zero-mean Euclidean local error,
    // never on quaternion coefficients or Euler angles.
    KF kf(SpatialCovariance::Identity(),H,SpatialCovariance::Zero(),R,SpatialError::Zero(),p.covariance);
    if(!kf.update(z))return {Status::numerical_failure,{},{}};
    const double nis=kf.nis();
    if(!std::isfinite(nis)||nis<0||!kf.state().allFinite()||!spd(kf.covariance()))
        return {Status::numerical_failure,{},{}};
    if(options.innovation_gate_nis&&nis>*options.innovation_gate_nis)
        return {Status::outlier,{},nis};
    if(kf.state().template segment<3>(3).norm()>options.max_rotation_correction_rad)
        return {Status::unsupported,{},nis};
    auto next=spatial_boxplus(p.mean,kf.state());
    if(next.status!=Status::ok)return {next.status,{},nis};
    auto reset=spatial_reset_jacobian(kf.state());
    if(reset.status!=Status::ok)return {reset.status,{},nis};
    SpatialCovariance cov=*reset.jacobian*kf.covariance()*reset.jacobian->transpose();
    cov=(.5*(cov+cov.transpose())).eval();
    if(!spd(cov))return {Status::numerical_failure,{},nis};
    return {Status::ok,SpatialGaussianPosterior{*next.state,cov},nis};
}
}
SpatialGaussianQuery predict_spatial_gaussian(const SpatialGaussianPosterior& p,
        double dt,SpatialMotionNoise noise){
    if(!valid_prior(p))return {Status::invalid_measurement,{},{}};
    auto motion=predict_spatial_constant_twist(p.mean,dt,noise);
    if(motion.status!=Status::ok)return {motion.status,{},{}};
    using KF=kalman::LinearFilter<12,3,double>;
    KF kf(motion.prediction->jacobian,KF::Observation::Zero(),motion.prediction->process_covariance,
          KF::MeasCov::Identity(),SpatialError::Zero(),p.covariance);
    kf.predict();
    if(!spd(kf.covariance()))return {Status::numerical_failure,{},{}};
    return {Status::ok,SpatialGaussianPosterior{motion.prediction->state,kf.covariance()},{}};
}
SpatialGaussianQuery correct_spatial_gaussian(const SpatialGaussianPosterior& p,
        const SpatialLinearizedObservation& o,SpatialCorrectionOptions options){
    if(!std::isfinite(options.max_rotation_correction_rad)||options.max_rotation_correction_rad<=0||
       options.max_rotation_correction_rad>1.||
       (options.innovation_gate_nis&&(!std::isfinite(*options.innovation_gate_nis)||*options.innovation_gate_nis<=0)))
        return {Status::invalid_configuration,{},{}};
    const auto n=o.residual.size();
    if(n!=3&&n!=6)return {Status::unsupported,{},{}};
    if(o.jacobian.rows()!=n||o.covariance.rows()!=n||o.covariance.cols()!=n||
       !o.residual.allFinite()||!o.jacobian.allFinite()||!spd(o.covariance)||!valid_prior(p))
        return {Status::invalid_measurement,{},{}};
    return n==3?correction<3>(p,o,options):correction<6>(p,o,options);
}
}
