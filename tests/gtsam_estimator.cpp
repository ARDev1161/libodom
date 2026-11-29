#include "odom/backends/gtsam.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>
using namespace odom;
void checked(bool b,int line){if(!b)throw std::runtime_error("GTSAM estimator line "+std::to_string(line));}
#define check(x) checked((x),__LINE__)
struct TF final:ITransformProvider{
    std::optional<Transform> lookup(const FrameId&,const FrameId& child,Stamp)const override{
        Transform t;if(child=="flow")t.translation={.2,-.1,0.};return t;
    }
};
std::unique_ptr<IEstimatorBackend> create(){
    BackendRegistry r;GtsamWindowOptions w;w.lag_ns=200000000;
    PlanarOptions p;p.coast_timeout=.3;p.validity_timeout=.15;
    check(register_gtsam_fixed_lag(r,w,p)==Status::ok);
    BackendRequirements req;req.state_layout=planar_state_layout;req.measurement_models={"wheel_twist","flow_xy","gyro_z"};
    req.outputs={BackendOutput::local_pose,BackendOutput::planar_observability};
    auto b=r.create("gtsam.fixed_lag",req);check(bool(b));
    req.temporal=TemporalPolicy::fixed_lag;check(!r.create("gtsam.fixed_lag",req));return b;
}
int main(){
    Fusion f("base",create(),std::make_shared<TF>());
    SourceConfig w{"w","wheel_twist","base","odom"},g{"g","gyro_z","base","odom"},fl{"f","flow_xy","flow","odom"};
    fl.noise_scale=2.;fl.report_uncertainty=true;
    auto bad=g;bad.innovation_gate_nis=9.;check(f.configure_sources({w,bad,fl})==Status::unsupported);
    bad=g;bad.model="absolute_position_xy";check(f.configure_sources({w,bad,fl})==Status::unsupported);
    check(f.configure_sources({w,g,fl})==Status::ok);
    auto send=[&](const char* id,Stamp t,unsigned seq,std::vector<double> z){
        std::vector<double> r(z.size()*z.size());for(std::size_t i=0;i<z.size();++i)r[i*z.size()+i]=.0001;
        const auto s=f.submit({*f.source(id),t,{},seq,std::move(z),std::move(r)});
        if(s!=Status::ok)std::cerr<<"GTSAM submit "<<id<<" stamp="<<t<<" seq="<<seq<<" status="<<static_cast<int>(s)<<" live="<<f.snapshot().stamp<<'\n';
        return s;
    };
    check(send("g",0,0,{.5})==Status::ok&&!f.snapshot().local_valid);
    check(std::abs(f.snapshot().body_twist[5]-.5)<.001);
    check(send("w",0,0,{.6,.5})==Status::ok&&!f.snapshot().local_valid);
    // Sensor offset v_sensor = v_base + omega x lever arm.
    check(send("f",0,0,{.65,.2})==Status::ok&&f.snapshot().local_valid);
    check(std::abs(f.snapshot().body_twist[0]-.6)<.001&&std::abs(f.snapshot().body_twist[1]-.1)<.001);
    for(unsigned i=1;i<=60;++i){
        const Stamp t=i*20000000LL;
        check(send("w",t,i,{.6,.5})==Status::ok&&send("g",t,i,{.5})==Status::ok&&send("f",t,i,{.65,.2})==Status::ok);
    }
    auto e=f.snapshot();check(e.local_valid&&e.pose_covariance&&e.twist_covariance);
    check(std::abs(e.body_twist[0]-.6)<.002&&std::abs(e.body_twist[1]-.1)<.002&&std::abs(e.body_twist[5]-.5)<.002);
    const double angle=.6,ex=1.2*std::sin(angle)-.2*(1.-std::cos(angle)),ey=1.2*(1.-std::cos(angle))+.2*std::sin(angle);
    check(std::hypot(e.odom_from_base.translation[0]-ex,e.odom_from_base.translation[1]-ey)<.015);
    auto d=f.diagnostics();bool noise=false;for(auto& s:d)if(s.source.id=="f"){check(s.last_observation_noise.has_value());noise=std::abs(s.last_observation_noise->effective_covariance[0]-.0002)<1e-12;}
    check(noise);
    check(f.set_enabled("f",false)==Status::ok&&!f.snapshot().local_valid);
    check(f.advance(e.stamp+500000000)==Status::ok);
    auto held=f.snapshot();check(held.prediction_held&&held.trajectory_gap&&!held.local_valid&&!held.pose_covariance);
    check(held.odom_from_base.translation==e.odom_from_base.translation);
    check(f.reset_timeline(ResetMode::reset_local_origin)==Status::ok&&!f.snapshot().trajectory_gap);
    std::cout<<"GTSAM_ESTIMATOR metric wheel/gyro/offset flow, observability, covariance scale, gap passed\n";
}
