#include "odom/backends/ceres.hpp"
#include "odom/metric_motion.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>
using namespace odom;
void checked(bool b,int line){if(!b)throw std::runtime_error("CERES estimator line "+std::to_string(line));}
#define check(x) checked((x),__LINE__)
struct TF final:ITransformProvider{
    std::optional<Transform> lookup(const FrameId&,const FrameId& child,Stamp)const override{
        Transform t;if(child=="flow")t.translation={.2,-.1,0.};return t;
    }
};
std::unique_ptr<IEstimatorBackend> create(){
    BackendRegistry r;CeresWindowOptions w;w.lag_ns=200000000;
    PlanarOptions p;p.coast_timeout=.3;p.validity_timeout=.15;
    check(register_ceres_fixed_lag(r,w,p)==Status::ok);
    BackendRequirements req;req.state_layout=planar_state_layout;req.measurement_models={"wheel_twist","flow_xy","gyro_z"};
    req.outputs={BackendOutput::local_pose,BackendOutput::planar_observability};
    auto b=r.create("ceres.fixed_lag",req);check(bool(b));
    req.temporal=TemporalPolicy::fixed_lag;check(bool(r.create("ceres.fixed_lag",req)));return b;
}
void delayed(){
    Fusion f("base",create(),std::make_shared<TF>());
    SourceConfig vel{"v","wheel_planar_twist","base","odom"},pos{"p","absolute_position_xy","base","odom"},
        yaw{"h","ahrs_yaw","base","odom"};
    check(f.configure_sources({vel,pos,yaw})==Status::ok);
    check(f.configure_temporal({TemporalPolicy::fixed_lag,64,0,200000000})==Status::ok);
    auto velocity=[&](unsigned i){return f.submit({*f.source("v"),Stamp(i)*20000000,{},i,{.6,0.,0.},{.001,0.,0.,0.,.001,0.,0.,0.,.001}});};
    auto position=[&](Stamp t,unsigned seq,double x){return f.submit({*f.source("p"),t,{},seq,{x,0.},{.000001,0.,0.,.000001}});};
    for(unsigned i=0;i<=5;++i)check(velocity(i)==Status::ok);
    auto before=f.snapshot();
    check(position(40000000,0,.04)==Status::ok);
    auto after=f.snapshot();check(after.stamp==before.stamp&&after.odom_from_base.translation[0]>before.odom_from_base.translation[0]+1e-5);
    check(position(50000000,1,.05)==Status::history_unavailable);
    check(f.snapshot().odom_from_base.translation==after.odom_from_base.translation);
    check(position(60000000,1,.06)==Status::ok);
    check(position(80000000,1,.08)==Status::duplicate);
    check(f.submit({*f.source("h"),80000000,{},0,{.01},{.0001}})==Status::ok&&f.snapshot().stamp==100000000);
    for(unsigned i=6;i<=20;++i)check(velocity(i)==Status::ok);
    check(position(60000000,2,.06)==Status::history_unavailable);
    auto live=f.snapshot();
    check(f.advance(live.stamp+500000000)==Status::ok&&f.snapshot().trajectory_gap);
    check(position(live.stamp,3,.2)==Status::history_unavailable);
    check(position(live.stamp+500000000,3,.2)==Status::history_unavailable);
    check(f.reset_timeline(ResetMode::reset_local_origin)==Status::ok);
}
void relative(){
    BackendRegistry registry;CeresWindowOptions w;w.lag_ns=200000000;
    PlanarOptions p;p.coast_timeout=.3;p.initial_pose_variance=.001;
    check(register_ceres_fixed_lag(registry,w,p)==Status::ok);
    BackendRequirements req;req.temporal=TemporalPolicy::fixed_lag;req.joint_intervals=true;req.measurement_models={relative_pose_model};
    auto b=registry.create("ceres.fixed_lag",req);check(bool(b));
    Fusion f("base",std::move(b),std::make_shared<TF>());
    SourceConfig rel{"r",relative_pose_model,"flow","odom"};rel.report_uncertainty=true;rel.noise_scale=2.;
    check(f.configure_sources({rel})==Status::ok&&f.configure_temporal({TemporalPolicy::fixed_lag,64,0,200000000})==Status::ok);
    // Only interval observations, no compulsory wheel or IMU. Sensor mount
    // (0.2,-0.1) rotates about the base: use actual sensor displacement.
    const double a=.04,dx=.06,dy=.002;
    const double sx=dx+.2*(std::cos(a)-1.)+.1*std::sin(a);
    const double sy=dy+.2*std::sin(a)-.1*(std::cos(a)-1.);
    auto delta=[&](Stamp start,Stamp end,unsigned seq){
        return f.submit({*f.source("r"),end,start,seq,{sx,sy,a},{.00001,0.,0.,0.,.00001,0.,0.,0.,.00001}});
    };
    check(delta(0,100000000,0)==Status::ok);
    auto first=f.snapshot();
    check(first.stamp==100000000&&first.pose_covariance&&!first.local_valid);
    check(std::hypot(first.odom_from_base.translation[0]-dx,first.odom_from_base.translation[1]-dy)<.004);
    check(std::abs(2.*std::atan2(first.odom_from_base.rotation_xyzw[2],first.odom_from_base.rotation_xyzw[3])-a)<.004);
    check(first.planar_observability&&first.planar_observability->physical_rank==0);
    check(f.advance(150000000)==Status::ok);
    auto live=f.snapshot();
    // Missing endpoint is not an interpolated state or independent prior.
    check(delta(10000000,100000000,1)==Status::history_unavailable);
    check(f.snapshot().odom_from_base.translation==live.odom_from_base.translation);
    check(delta(50000000,100000000,1)==Status::ok);
    check(f.snapshot().stamp==150000000);
    check(delta(50000000,100000000,1)==Status::duplicate);
    check(f.advance(250000000)==Status::ok);
    check(delta(0,100000000,2)==Status::history_unavailable);
    check(f.advance(600000000)==Status::ok&&f.snapshot().trajectory_gap);
    check(delta(250000000,600000000,2)==Status::time_gap);
    check(delta(550000000,600000000,2)==Status::history_unavailable);
    check(f.reset_timeline(ResetMode::reset_local_origin)==Status::ok);
    check(delta(0,100000000,0)==Status::ok);
    // Disjoint live pairs: exact future start key, no shared scan. Reset
    // retains posterior and rotates source generation, not graph history.
    check(f.reset_source("r")==Status::ok);
    check(delta(140000000,200000000,1)==Status::ok);
    check(f.snapshot().stamp==200000000&&!f.snapshot().local_valid);
    auto before_gap=f.snapshot();
    check(delta(300000000,600000000,2)==Status::time_gap);
    check(f.snapshot().stamp==before_gap.stamp&&f.snapshot().odom_from_base.translation==before_gap.odom_from_base.translation);
    check(delta(225000000,275000000,2)==Status::ok);
    check(f.snapshot().stamp==275000000&&f.snapshot().planar_observability->physical_rank==0);
    std::cout<<"CERES_RELATIVE joint endpoint, offset, delayed, expiry and relative-only passed\n";
}
int main(){
    delayed();relative();
    Fusion f("base",create(),std::make_shared<TF>());
    SourceConfig w{"w","wheel_twist","base","odom"},g{"g","gyro_z","base","odom"},fl{"f","flow_xy","flow","odom"};
    fl.noise_scale=2.;fl.report_uncertainty=true;
    auto bad=g;bad.innovation_gate_nis=9.;check(f.configure_sources({w,bad,fl})==Status::unsupported);
    bad=g;bad.model="anchor_range";check(f.configure_sources({w,bad,fl})==Status::unsupported);
    check(f.configure_sources({w,g,fl})==Status::ok);
    auto send=[&](const char* id,Stamp t,unsigned seq,std::vector<double> z){
        std::vector<double> r(z.size()*z.size());for(std::size_t i=0;i<z.size();++i)r[i*z.size()+i]=.0001;
        const auto s=f.submit({*f.source(id),t,{},seq,std::move(z),std::move(r)});
        if(s!=Status::ok)std::cerr<<"CERES submit "<<id<<" stamp="<<t<<" seq="<<seq<<" status="<<static_cast<int>(s)<<" live="<<f.snapshot().stamp<<'\n';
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
    std::cout<<"CERES_ESTIMATOR metric wheel/gyro/offset flow, observability, covariance scale, gap passed\n";
}
