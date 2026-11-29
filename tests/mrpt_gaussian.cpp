#include "filter_selection.hpp"
#include <Eigen/Cholesky>
#include <cmath>
#include <stdexcept>
#include <iostream>
using namespace odom;
void checked(bool b,int line){if(!b)throw std::runtime_error("MRPT Gaussian test line "+std::to_string(line));}
#define check(x) checked((x),__LINE__)
int main(){
    BackendRegistry registry;
#ifdef TEST_MRPT_IEKF
    check(register_mrpt_iekf(registry,1)==Status::invalid_configuration);
    check(register_mrpt_iekf(registry,5)==Status::ok);const char* id="mrpt.iekf";
#else
    check(register_mrpt_ekf(registry)==Status::ok);const char* id="mrpt.ekf";
#endif
    BackendRequirements req;req.state_layout=planar_state_layout;req.outputs={BackendOutput::pose_covariance,BackendOutput::forecast};
    req.innovation_statistics=true;check(bool(registry.create(id,req)));check(!registry.create("mrpt.ukf"));
    auto f=odom::test::make_filter();
    PlanarState x=PlanarState::Zero();x(3)=1.;PlanarCovariance p=PlanarCovariance::Identity();
    int calls=0;
    ObservationFunction nonlinear=[&](const PlanarState& s){
        ++calls;LinearizedObservation o;o.residual=Eigen::VectorXd::Constant(1,4.-s(3)*s(3));
        o.jacobian=Eigen::MatrixXd::Zero(1,6);o.jacobian(0,3)=2.*s(3);return std::optional<LinearizedObservation>(o);
    };
    Eigen::MatrixXd r=Eigen::MatrixXd::Constant(1,1,.01);
    auto innovation=f->innovation(x,p,nonlinear,r);check(innovation.status==Status::ok&&std::abs(innovation.statistics->nis-9./4.01)<1e-10);
    check(f->correct(x,p,nonlinear,r)==Status::ok);
#ifdef TEST_MRPT_IEKF
    check(std::abs(x(3)-2.)<.01&&calls>6);
#else
    check(std::abs(x(3)-(1.+6./4.01))<1e-10);
#endif
    check(Eigen::LLT<PlanarCovariance>(p).info()==Eigen::Success);
    std::cout<<id<<" nonlinear_posterior="<<x(3)<<" callbacks="<<calls<<"\n";
    // Full correlated 2x2 noise. A linear measurement has the same posterior
    // for EKF and IEKF; compare against independent analytical reference.
    x.setZero();p.setIdentity();
    Eigen::Matrix<double,2,6> H=Eigen::Matrix<double,2,6>::Zero();H(0,3)=1.;H(1,4)=1.;H(1,3)=.2;
    Eigen::Vector2d z(1.,.5);Eigen::Matrix2d R;R<<.3,.1,.1,.4;
    const Eigen::Matrix2d S=H*p*H.transpose()+R;
    const Eigen::Matrix<double,6,2> K=Eigen::LLT<Eigen::Matrix2d>(S).solve((H*p).eval()).transpose();
    const PlanarState expected=K*z;const PlanarCovariance A=PlanarCovariance::Identity()-K*H;
    const PlanarCovariance P=A*p*A.transpose()+K*R*K.transpose();
    ObservationFunction linear=[&](const PlanarState& s){return std::optional<LinearizedObservation>({z-H*s,H,{}});};
    check(f->correct(x,p,linear,R)==Status::ok&&(x-expected).norm()<1e-8&&(p-P).norm()<1e-8);
    const auto before=x;const auto cov=p;
    ObservationFunction invalid=[](const PlanarState&)->std::optional<LinearizedObservation>{return std::nullopt;};
    check(f->correct(x,p,invalid,R)!=Status::ok&&x==before&&p==cov);
    MotionFunction identity=[](const PlanarState& x){return MotionPrediction{x,PlanarCovariance::Identity()};};
    check(f->predict(x,p,identity,PlanarCovariance::Zero())==Status::ok&&x==before&&p==cov);
    // Verify prediction-only has no hidden measurement update.
    const auto Q=PlanarCovariance::Identity()*.01;
    check(f->predict(x,p,identity,Q)==Status::ok&&(x-before).norm()<1e-12&&(p-cov-Q).norm()<1e-10);
}
