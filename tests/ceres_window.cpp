#include "window.hpp"
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
using namespace odom;
using namespace odom::ceres_graph;
void checked(bool b,int line){if(!b)throw std::runtime_error("CERES window line "+std::to_string(line));}
#define check(x) checked((x),__LINE__)
void compare(const State& a,const State& b){
    check(a.stamp==b.stamp&&(a.x-b.x).norm()<1e-9&&(a.p-b.p).norm()<1e-8);
}
void jacobians(){
    PlanarState a,b;a<<.2,-.3,3.13,.4,.1,.8;b<<.7,.3,3.18,.5,.2,.9;
    const auto o=relative_prediction(a,b);
    constexpr double step=1e-6;
    for(int i=0;i<6;++i){
        auto ap=a,am=a,bp=b,bm=b;ap(i)+=step;am(i)-=step;bp(i)+=step;bm(i)-=step;
        check(((relative_prediction(ap,b).value-relative_prediction(am,b).value)/(2.*step)-o.first.col(i)).norm()<1e-8);
        check(((relative_prediction(a,bp).value-relative_prediction(a,bm).value)/(2.*step)-o.second.col(i)).norm()<1e-8);
    }
}
void delayed_relative(){
    CeresWindowOptions o;o.lag_ns=200000000;o.max_nodes=16;
    Window w(o);
    PlanarState x=PlanarState::Zero();x(3)=.5;
    check(w.initialize(0,x,PlanarCovariance::Identity()*.001)==Status::ok);
    for(int i=1;i<=4;++i)check(w.append(i*50000000LL)==Status::ok);
    auto before=*w.latest().state;
    RelativeBasePose z;z.start=0;z.end=100000000;z.start_base_from_end_base.translation={.06,0.,0.};
    z.covariance={.0001,.00002,0.,.00002,.0001,0.,0.,0.,.0001};
    check(w.observe_relative(z)==Status::ok);
    auto corrected=*w.latest().state;check(corrected.stamp==before.stamp&&corrected.x(0)>before.x(0)+1e-5);
    ObservationFunction position=[](const PlanarState& v)->std::optional<LinearizedObservation>{
        LinearizedObservation o;o.residual=Eigen::VectorXd::Constant(1,.18-v(0));
        o.jacobian=Eigen::MatrixXd::Zero(1,6);o.jacobian(0,0)=1.;return o;
    };
    check(w.observe(150000000,position,Eigen::MatrixXd::Constant(1,1,.001))==Status::ok);
    auto previous=*w.latest().state;
    check(w.observe(151000000,position,Eigen::MatrixXd::Constant(1,1,.001))==Status::history_unavailable);
    compare(previous,*w.latest().state);
    check(w.append(250000000)==Status::ok&&w.at(0).status==Status::history_unavailable);
    check(w.observe_relative(z)==Status::history_unavailable);
    auto current=*w.latest().state;
    check(w.observe(250000000,position,Eigen::MatrixXd::Constant(1,1,-1.))==Status::invalid_measurement);
    compare(current,*w.latest().state);
}
int main(){
    delayed_relative();
    jacobians();
    CeresWindowOptions o;o.lag_ns=200000000;o.max_nodes=16;o.max_factor_slots=64;
    std::shared_ptr<const IMotionModel> motion=make_omnidirectional_model();
    Window window(o,motion);
    check(window.latest().status==Status::uninitialized&&window.append(0)==Status::uninitialized);
    PlanarState x=PlanarState::Zero();x(2)=3.;x(3)=.4;x(4)=.1;x(5)=.9;
    PlanarCovariance p=PlanarCovariance::Identity()*.01;
    const Stamp start=std::numeric_limits<Stamp>::max()-10000000000LL;
    check(window.initialize(start,x,p)==Status::ok&&window.node_count()==1);
    check(window.initialize(start,x,p)==Status::invalid_configuration);
    for(int i=1;i<=100;++i){
        const Stamp t=start+i*50000000LL;
        const auto m=motion->transition(x,.05);
        p=m.jacobian*p*m.jacobian.transpose()+motion->process_noise(x,.05);
        x=m.state;
        check(window.append(t)==Status::ok);
        auto q=window.latest();check(q.status==Status::ok&&q.state);
        // Motion-only chain, frozen Q at predicted nominal state. The linear
        // marginal is the same first-order result as covariance propagation.
        check((q.state->x-x).norm()<1e-7&&(q.state->p-p).norm()<1e-5);
        check(window.node_count()<=6&&window.factor_slots()<=o.max_factor_slots);
        if(i>5)check(window.at(t-300000000).status==Status::history_unavailable);
    }
    auto committed=*window.latest().state;
    auto clone=window;
    check(clone.append(committed.stamp+100000000)==Status::ok);
    check(clone.latest().state->stamp==committed.stamp+100000000);
    compare(committed,*window.latest().state);
    check(window.append(committed.stamp-1)==Status::out_of_order);
    check(window.append(committed.stamp+1)==Status::unsupported);
    check(window.append(committed.stamp+2000000000)==Status::time_gap);
    compare(committed,*window.latest().state);
    check(window.at(*window.oldest()).status==Status::ok);
    auto small=o;small.max_nodes=2;
    Window bounded(small,motion);
    check(bounded.initialize(0,PlanarState::Zero(),PlanarCovariance::Identity()*.01)==Status::ok);
    auto before=*bounded.latest().state;
    // A multi-step operation that would overflow on the second step must
    // preserve the initial window, not commit the first intermediate key.
    check(bounded.append(100000000)==Status::queue_overflow);
    compare(before,*bounded.latest().state);check(bounded.node_count()==1);
    window.clear();check(window.latest().status==Status::uninitialized&&window.node_count()==0);
    std::cout<<"CERES_WINDOW motion, covariance, marginalization, copy isolation, overflow rollback passed\n";
}
