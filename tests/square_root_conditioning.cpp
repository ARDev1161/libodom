#include "filter_selection.hpp"
#include <Eigen/Cholesky>
#include <cmath>
#include <stdexcept>
using namespace odom;
void checked(bool b,int line){if(!b)throw std::runtime_error("square root conditioning line "+std::to_string(line));}
#define check(x) checked((x),__LINE__)
int main(){
    BackendRegistry registry;
#ifdef TEST_UKF
    check(register_mherb_sr_ukf(registry)==Status::ok);const char* id="mherb.sr_ukf";
#else
    check(register_mherb_sr_ekf(registry)==Status::ok);const char* id="mherb.sr_ekf";
#endif
    BackendRequirements req;req.state_layout=planar_state_layout;req.innovation_statistics=true;
    req.outputs={BackendOutput::pose_covariance,BackendOutput::forecast};req.temporal=TemporalPolicy::rewind_and_replay;
    auto backend=registry.create(id,req);check(bool(backend));check(!registry.create("unknown"));
    check(backend->advance(0)==Status::ok&&backend->advance(0)==Status::ok);
    auto f=odom::test::make_filter();
    PlanarState x=PlanarState::Zero();PlanarCovariance p=PlanarCovariance::Identity();
    p.diagonal()<<1e-10,1e-8,1e-4,1.,1e-2,1e-3;
    const auto initial=p;const auto initial_x=x;
    MotionFunction identity=[](const PlanarState& s){return MotionPrediction{s,PlanarCovariance::Identity()};};
    check(f->predict(x,p,identity,PlanarCovariance::Zero())==Status::ok&&x==initial_x&&p==initial);
    PlanarCovariance invalid=PlanarCovariance::Identity();invalid(0,0)=-1.;
    check(f->predict(x,p,identity,invalid)==Status::numerical_failure&&x==initial_x&&p==initial);
    ObservationFunction obs=[](const PlanarState& s){
        LinearizedObservation o;o.residual=Eigen::VectorXd::Constant(1,.1-s(3));
        o.jacobian=Eigen::MatrixXd::Zero(1,6);o.jacobian(0,3)=1.;return std::optional<LinearizedObservation>(o);
    };
    Eigen::MatrixXd r=Eigen::MatrixXd::Constant(1,1,1e-8);
    auto invalid_r=-r;
    check(f->correct(x,p,obs,invalid_r)==Status::invalid_measurement&&x==initial_x&&p==initial);
    auto motion=make_omnidirectional_model();
    for(int i=0;i<100;++i){
        const double dt=.01;MotionFunction step=[&](const PlanarState& s){return motion->transition(s,dt);};
        check(f->predict(x,p,step,motion->process_noise(x,dt))==Status::ok);
        check(f->innovation(x,p,obs,r).status==Status::ok);
        check(f->correct(x,p,obs,r)==Status::ok);
        check(f->correct(x,p,obs,r)==Status::ok); // refresh posterior sigma points at same stamp
        check(x.allFinite()&&p.allFinite()&&Eigen::LLT<PlanarCovariance>(p).info()==Eigen::Success);
    }
    check(std::abs(x(3)-.1)<1e-5&&p(3,3)<1e-7);
    const auto before=x;const auto cov=p;
    ObservationFunction bad=[](const PlanarState&)->std::optional<LinearizedObservation>{return std::nullopt;};
    check(f->correct(x,p,bad,r)!=Status::ok&&x==before&&p==cov);
}
