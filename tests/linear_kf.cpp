#include "odom/backends/linear.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>
using namespace odom;
void checked(bool b,int line){if(!b)throw std::runtime_error("linear KF line "+std::to_string(line));}
#define check(x) checked((x),__LINE__)
struct TF final:ITransformProvider{
    std::optional<Transform> lookup(const FrameId&,const FrameId&,Stamp)const override{return Transform{};}
};
int main(){
    BackendRegistry r;PlanarOptions o;o.initial_pose_variance=1.;o.initial_velocity_variance=10.;
    check(register_linear_kf(r,"base",o)==Status::ok);
    BackendRequirements req;req.state_layout=reference_linear_state_layout;req.measurement_models={"reference_velocity_xy"};req.temporal=TemporalPolicy::rewind_and_replay;
    check(bool(r.create("linear.kf",req)));req.state_layout=planar_state_layout;check(!r.create("linear.kf",req));
    Fusion f("base",r.create("linear.kf"),std::make_shared<TF>());
    SourceConfig p{"p","reference_position_xy","base","odom"},v{"v","reference_velocity_xy","base","odom"},
        h{"h","reference_heading","base","odom"},w{"w","reference_yaw_rate","base","odom"};
    v.report_innovation=true;
    check(f.configure_sources({p,v,h,w})==Status::ok);
    auto bad=v;bad.model="wheel_twist";check(f.configure_sources({p,bad,h,w})==Status::unsupported);
    bad=v;bad.sensor_frame="offset";check(f.configure_sources({p,bad,h,w})==Status::unsupported);
    check(f.configure_temporal({TemporalPolicy::rewind_and_replay,16,0,1000000000LL})==Status::ok);
    auto send=[&](const char* id,Stamp t,unsigned seq,std::vector<double> z){
        std::vector<double> cov(z.size()*z.size());for(std::size_t i=0;i<z.size();++i)cov[i*z.size()+i]=.0001;
        return f.submit({*f.source(id),t,{},seq,std::move(z),std::move(cov)});
    };
    const double pi=std::acos(-1.);
    for(unsigned i=0;i<=100;++i){
        Stamp t=i*10000000LL;double a=3.+.4*i*.01;
        check(send("p",t,i,{.01*i,.005*i})==Status::ok);
        check(send("v",t,i,{1.,.5})==Status::ok);
        check(send("w",t,i,{.4})==Status::ok);
        if(i!=99)check(send("h",t,i,{std::remainder(a,2.*pi)})==Status::ok);
    }
    check(send("h",990000000LL,99,{std::remainder(3.+.4*.99,2.*pi)})==Status::ok);
    auto e=f.snapshot();check(e.local_valid&&e.pose_covariance&&e.twist_covariance&&e.planar_observability->motion_valid);
    check(std::hypot(e.odom_from_base.translation[0]-1.,e.odom_from_base.translation[1]-.5)<.01);
    check(std::abs(e.body_twist[0]-(std::cos(3.4)+.5*std::sin(3.4)))<.02);
    check(std::abs(e.body_twist[1]-(-std::sin(3.4)+.5*std::cos(3.4)))<.02);
    check(std::abs(e.body_twist[5]-.4)<.01);
    check(f.advance(3000000000LL)==Status::ok);
    e=f.snapshot();check(e.trajectory_gap&&!e.local_valid&&!e.pose_covariance);
    check(f.reset_timeline(ResetMode::reset_local_origin)==Status::ok);
    check(!f.snapshot().local_valid);
    std::cout<<"LINEAR_KF reference trajectory, heading wrap, delayed replay, body output, gap passed\n";
}
