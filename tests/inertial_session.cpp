#include "odom/inertial_session.hpp"
#include <cmath>
#include <stdexcept>
using namespace odom;
void check(bool v){if(!v)throw std::runtime_error("inertial lifecycle contract");}
int main(){
    InertialSession s({"imu",{"velocity","ahrs","pose"}});
    InertialPosterior p;
    check(s.initialize(p,3)==Status::ok);
    check(!s.snapshot(0).imu_fresh);
    InertialInterval m{0,10000000,{0,0,9.81},{0,0,0}};
    check(s.predict(m,3,{"imu",1,1})==Status::ok);
    check(s.snapshot(m.end).imu_fresh);
    check(s.predict(m,3,{"imu",1,1})==Status::duplicate);
    InertialObservation attitude{m.end,InertialObservationKind::body_attitude,{0,0,0,1},{.01,0,0,0,.01,0,0,0,.01}};
    check(s.correct(attitude,3,{"ahrs",1,1},{{"imu",1,1}}).status==Status::correlated_evidence);
    check(s.correct(attitude,3,{"ahrs",1,1},{{"imu",1,999}}).status==Status::correlated_evidence);
    check(s.correct(attitude,3,{"ahrs",1,1},{{"independent-camera",1,1}}).status==Status::ok);
    check(s.correct(attitude,3,{"ahrs",1,2},{{"independent-camera",1,1}}).status==Status::duplicate);
    InertialObservation v{m.end,InertialObservationKind::reference_velocity,{100,0,0},{.01,0,0,0,.01,0,0,0,.01}};
    const auto before=s.snapshot(m.end);
    check(s.correct(v,3,{"velocity",1,1},{},{.01,.5}).status==Status::outlier);
    check(s.snapshot(m.end).posterior->covariance.isApprox(before.posterior->covariance,0));
    v.value={0,0,0};check(s.correct(v,3,{"velocity",1,1},{}).status==Status::ok);
    m.start+=20000000;m.end+=20000000;
    check(s.predict(m,3,{"imu",1,2})==Status::out_of_order);
    check(s.snapshot(200000000).status==Status::time_gap);
    check(s.declare_gap(200000000,3)==Status::ok);
    check(s.snapshot(200000000).trajectory_gap);
    m.start=10000000;m.end=20000000;
    check(s.predict(m,3,{"imu",1,2})==Status::history_unavailable);
    check(s.reset(p,4)==Status::ok);
    m.start=0;m.end=10000000;
    check(s.predict(m,3,{"imu",2,1})==Status::stale_generation);
    check(s.predict(m,4,{"imu",1,1})==Status::duplicate);
    check(s.predict(m,4,{"imu",2,1})==Status::ok);
    check(s.snapshot(m.end).imu_fresh&&!s.snapshot(m.end).trajectory_gap);
}
