#include "odom/backends/mherb.hpp"
#include <Eigen/Cholesky>
#include <cmath>
#include <iostream>
#include <stdexcept>
using namespace odom;
void checked(bool b,int line){if(!b)throw std::runtime_error("CKF line "+std::to_string(line));}
#define check(x) checked((x),__LINE__)
int main(){
    BackendRegistry reg;check(register_cubature_ckf(reg)==Status::ok);
    BackendRequirements req;req.state_layout=planar_state_layout;req.innovation_statistics=true;
    req.temporal=TemporalPolicy::rewind_and_replay;req.measurement_models={"anchor_range","camera_twist_se2"};
    check(bool(reg.create("cubature.ckf",req))&&!reg.create("mherb.ukf"));
    auto f=make_cubature_ckf();check(std::string(f->name())=="cubature_ckf");
    PlanarState x=PlanarState::Zero();x(3)=.2;PlanarCovariance p=PlanarCovariance::Identity()*.1;
    ObservationFunction nonlinear=[](const PlanarState& x)->std::optional<LinearizedObservation>{
        LinearizedObservation o;o.residual=Eigen::VectorXd::Constant(1,1.-x(3)*x(3));
        o.jacobian=Eigen::MatrixXd::Zero(1,6);o.jacobian(0,3)=2.*x(3);return o;
    };
    Eigen::MatrixXd r=Eigen::MatrixXd::Constant(1,1,.02);
    auto stats=f->innovation(x,p,nonlinear,r);
    // Independent 2n point reference: E[x_j^2]=.14, Var_cubature=.066.
    // Default UKF beta=2 adds .02 central covariance weight contribution.
    check(stats.status==Status::ok&&stats.statistics);
    check(std::abs(stats.statistics->residual[0]-.86)<1e-12);
    check(std::abs(stats.statistics->covariance[0]-.086)<1e-12);
    check(std::abs(stats.statistics->nis-.86*.86/.086)<1e-10);
    check(f->correct(x,p,nonlinear,r)==Status::ok);
    check(std::abs(x(3)-(.2+.04/.086*.86))<1e-12);
    check(std::abs(p(3,3)-(.1-.04*.04/.086))<1e-12);
    const auto saved=x;const auto cov=p;
    check(f->correct(x,p,nonlinear,-r)==Status::invalid_measurement&&x==saved&&p==cov);
    // Local angular chart crosses the wrap boundary without averaging opposite angles.
    const double pi=std::acos(-1.);
    x.setZero();x(2)=pi-.02;p.setIdentity();p*=.001;
    ObservationFunction heading=[pi](const PlanarState& x)->std::optional<LinearizedObservation>{
        LinearizedObservation o;o.residual=Eigen::VectorXd::Constant(1,std::remainder(-pi+.02-x(2),2.*pi));
        o.jacobian=Eigen::MatrixXd::Zero(1,6);o.jacobian(0,2)=1.;o.periodic_rows={0};return o;
    };
    r(0,0)=.0001;
    check(f->correct(x,p,heading,r)==Status::ok);
    check(std::abs(std::remainder(x(2)-(-pi+.02),2.*pi))<.005);
    check(f->correct(x,p,heading,r)==Status::ok&&Eigen::LLT<PlanarCovariance>(p).info()==Eigen::Success);
    std::cout<<"CKF cubature variance=.086 posterior=.6 angle_wrap=ok\n";
}
