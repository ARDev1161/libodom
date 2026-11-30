#include "odom/inertial_gaussian.hpp"
#include <kalman/linear_filter.hpp>
#include <Eigen/Cholesky>
#include <cmath>
namespace odom {
namespace {
template<class M>bool spd(const M& p){return p.allFinite()&&p.isApprox(p.transpose(),1e-10)&&Eigen::LLT<M>(p).info()==Eigen::Success;}
template<int N>InertialCorrectionQuery correction(const InertialPosterior& p,const InertialLinearizedObservation& z,
        const InertialCorrectionOptions& o){
    using KF=kalman::LinearFilter<15,N,double>;
    KF kf(InertialCovariance::Identity(),typename KF::Observation(z.jacobian),InertialCovariance::Zero(),
          typename KF::MeasCov(z.covariance),InertialError::Zero(),p.covariance);
    if(!kf.update(typename KF::Measurement(z.residual)))return {Status::numerical_failure,{},{}};
    const auto nis=kf.nis();
    if(!std::isfinite(nis)||nis<0||!kf.state().allFinite()||!spd(kf.covariance()))return {Status::numerical_failure,{},{}};
    if(o.innovation_gate_nis&&nis>*o.innovation_gate_nis)return {Status::outlier,{},nis};
    if(kf.state().template head<3>().norm()>o.max_rotation_correction_rad)return {Status::unsupported,{},nis};
    auto state=inertial_boxplus(p.mean,kf.state());
    if(state.status!=Status::ok)return {state.status,{},nis};
    auto g=inertial_reset_jacobian(kf.state());
    if(g.status!=Status::ok)return {g.status,{},nis};
    InertialCovariance cov=*g.jacobian*kf.covariance()*g.jacobian->transpose();
    cov=(.5*(cov+cov.transpose())).eval();
    if(!spd(cov))return {Status::numerical_failure,{},nis};
    return {Status::ok,InertialPosterior{p.stamp,*state.state,cov},nis};
}
}
InertialCorrectionQuery correct_inertial_gaussian(const InertialPosterior& p,const InertialObservation& z,InertialCorrectionOptions o){
    if(!std::isfinite(o.max_rotation_correction_rad)||o.max_rotation_correction_rad<=0||o.max_rotation_correction_rad>1||
       (o.innovation_gate_nis&&(!std::isfinite(*o.innovation_gate_nis)||*o.innovation_gate_nis<=0)))
        return {Status::invalid_configuration,{},{}};
    const auto q=linearize_inertial_observation(p,z);
    if(q.status!=Status::ok)return {q.status,{},{}};
    return q.observation->residual.size()==3?correction<3>(p,*q.observation,o):correction<6>(p,*q.observation,o);
}
}
