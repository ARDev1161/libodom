#include "odom/planar_motion_model.hpp"
#include <Eigen/Cholesky>
#include <cmath>
#include <stdexcept>
using namespace odom;
void check(bool b){if(!b)throw std::runtime_error("motion model regression");}
void validate(const IMotionModel& model,const PlanarState& x,double dt){
    const auto p=model.transition(x,dt);
    check(p.state.allFinite()&&p.jacobian.allFinite());
    for(int i=0;i<6;++i){
        auto a=x,b=x;a(i)+=1e-6;b(i)-=1e-6;
        const PlanarState numeric=(model.transition(a,dt).state-model.transition(b,dt).state)/(2e-6);
        check((numeric-p.jacobian.col(i)).norm()<2e-7);
    }
    auto q=model.process_noise(x,dt);
    check(q.allFinite()&&q.isApprox(q.transpose(),1e-12));
    Eigen::LLT<PlanarCovariance> llt(q);check(llt.info()==Eigen::Success);
    const auto zero=model.transition(x,0.);
    check(zero.state.isApprox(x,1e-12)&&zero.jacobian.isIdentity(1e-12)&&model.process_noise(x,0.).isZero());
}
int main(){
    auto omni=make_omnidirectional_model({.2,.7,.1});
    PlanarState x=PlanarState::Zero();x(3)=1.;x(4)=.3;x(5)=.8;
    validate(*omni,x,.2);
    auto arc=omni->transition(x,.2);const double u=.16;
    check(std::abs(arc.state(0)-(std::sin(u)-.3*(1.-std::cos(u)))/.8)<1e-12);
    check(std::abs(arc.state(1)-((1.-std::cos(u))+.3*std::sin(u))/.8)<1e-12);
    x(5)=0.;validate(*omni,x,.2);
    auto q=omni->process_noise(x,.2);check(q(4,4)>q(3,3));
    AckermannMotionOptions o;o.wheelbase_m=.6;o.rear_axle_distance_m=.3;o.max_steer_rad=.5;
    o.noise={.2,.7,.1};
    auto ack=make_ackermann_model(o);
    x<<1.,2.,.4,1.,.3,.2;validate(*ack,x,.2);
    auto slip=ack->transition(x,.2);check(slip.state(4)>.06&&slip.state(4)<.3&&slip.state(5)==x(5));
    x(4)=.3*x(5);auto nominal=ack->transition(x,.2);check(std::abs(nominal.state(4)-x(4))<1e-12);
    x(5)=2.;validate(*ack,x,.2);auto turn=ack->transition(x,.2);
    check(turn.state(5)>std::tan(.5)/.6&&turn.state(5)<2.);
    x(3)=-1.;validate(*ack,x,.2);
    x(3)=0.;x(5)=.5;auto stopped=ack->transition(x,.2);check(stopped.state(5)>0.&&stopped.state(5)<.5);
    auto catalog=default_motion_models(.3,.3,o);
    check(catalog.create("planar.ackermann")&&catalog.create("planar.omnidirectional"));
    check(!default_motion_models().create("planar.ackermann"));
    bool rejected=false;try{make_ackermann_model({});}catch(const std::invalid_argument&){rejected=true;}check(rejected);
}
