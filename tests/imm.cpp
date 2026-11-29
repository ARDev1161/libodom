#include "odom/backends/imm.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>
using namespace odom;
void checked(bool b,int line){if(!b)throw std::runtime_error("IMM line "+std::to_string(line));}
#define check(x) checked((x),__LINE__)
struct TF final:ITransformProvider{
    std::optional<Transform> lookup(const FrameId&,const FrameId&,Stamp)const override{return Transform{};}
};
double w(const Estimate& e){
    check(e.motion_modes&&e.motion_modes->modes.size()==2);
    auto& m=e.motion_modes->modes;
    check(std::isfinite(m[0].probability)&&std::isfinite(m[1].probability)&&std::abs(m[0].probability+m[1].probability-1.)<1e-9);
    return m[0].probability;
}
int main(){
    BackendRegistry r;ImmOptions o;o.rate_01=.4;o.rate_10=.2;
    auto bad=o;bad.rate_01=-1.;check(register_boxplus_imm(r,bad)==Status::invalid_configuration);
    bad=o;bad.modes[1].id=bad.modes[0].id;check(register_boxplus_imm(r,bad)==Status::invalid_configuration);
    check(register_boxplus_imm(r,o)==Status::ok);
    BackendRequirements req;req.state_layout=planar_state_layout;req.outputs={BackendOutput::motion_modes,BackendOutput::pose_covariance};
    req.temporal=TemporalPolicy::rewind_and_replay;
    auto b=r.create("imm.boxplus",req);check(bool(b));req.innovation_statistics=true;check(!r.create("imm.boxplus",req));
    Fusion f("base",std::move(b),std::make_shared<TF>());
    SourceConfig c{"w","wheel_planar_twist","base","odom"};
    auto gate=c;gate.innovation_gate_nis=9.;check(f.configure_sources({gate})==Status::unsupported);
    check(f.configure_sources({c})==Status::ok);
    auto send=[&](Stamp t,unsigned seq,double vx){return f.submit({*f.source("w"),t,{},seq,{vx,0.,0.},{.001,0.,0.,0.,.001,0.,0.,0.,.001}});};
    check(send(0,0,.4)==Status::ok);check(std::abs(w(f.snapshot())-.8)<1e-9&&f.snapshot().motion_modes->measurement_updated);
    check(send(0,1,.4)==Status::ok&&std::abs(w(f.snapshot())-.8)<1e-9);
    check(f.advance(200000000)==Status::ok);
    const double expected=1./3.+(.8-1./3.)*std::exp(-.6*.2);
    check(std::abs(w(f.snapshot())-expected)<1e-9&&!f.snapshot().motion_modes->measurement_updated);
    check(send(200000000,2,1.8)==Status::ok);auto e=f.snapshot();
    check(w(e)<.2&&e.motion_modes->measurement_updated&&e.twist_covariance&&e.local_valid);
    std::cout<<"IMM prediction_prior="<<expected<<" steady_after_maneuver="<<w(e)<<"\n";
    check(f.advance(2000000000)==Status::ok&&f.snapshot().trajectory_gap&&!f.snapshot().motion_modes);
    check(send(2000000000,3,.4)==Status::ok&&std::abs(w(f.snapshot())-.8)<1e-9);
}
