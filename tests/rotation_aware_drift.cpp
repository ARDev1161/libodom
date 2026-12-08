// Rotation-aware model-drift covariance: constant unknown lateral speed during a turn.
#include "odom/backends/mherb.hpp"
#include "odom/yaw_fallback.hpp"
#include <cmath>
#include <cstdio>
#include <stdexcept>
using namespace odom;
void check(bool b,const char* what){if(!b)throw std::runtime_error(what);}
struct TF final:ITransformProvider{
    std::optional<Transform> lookup(const FrameId& p,const FrameId& c,Stamp)const override{
        if(p!="base"||c!="base")return std::nullopt;return Transform{};
    }
};
constexpr Stamp ms=1000000;
int main(){
    const double pi=std::acos(-1.),T=2.,w=pi/T,sigma=.1,dt=.02;
    Fusion f("base",std::make_unique<PlanarEstimator>(make_mherb_ekf()),std::make_shared<TF>());
    check(f.add_source({"wheel","wheel_twist","base","odom"})==Status::ok,"wheel");
    check(f.add_source({"flow","floor_flow_xy","base","odom"})==Status::ok,"flow");
    Stamp t=0;unsigned seq=1;
    auto step=[&](double wz,bool flow){
        t+=20*ms;
        check(f.submit({*f.source("wheel"),t,{},seq,{.3,wz},{1e-6,0.,0.,1e-6}})==Status::ok,"w");
        if(flow)check(f.submit({*f.source("flow"),t,{},seq,{.3,0.},{1e-4,0.,0.,1e-4}})==Status::ok,"f");
        ++seq;
    };
    for(int i=0;i<25;++i)step(0.,true);
    const auto c0=*f.snapshot().pose_covariance;
    f.begin_lateral_drift_interval();
    double old_sum[3]={0,0,0},tau=0;             // stage-2 straight-line form, for comparison
    for(int i=0;i<int(T/dt);++i){
        step(w,false);
        const auto& q=f.snapshot().odom_from_base.rotation_xyzw;
        const double yaw=2.*std::atan2(q[2],q[3]),nx=-std::sin(yaw),ny=std::cos(yaw);
        check(f.accumulate_lateral_drift(sigma,dt)==Status::ok,"accumulate");
        const double dv=sigma*sigma*((tau+dt)*(tau+dt)-tau*tau);tau+=dt;
        old_sum[0]+=dv*nx*nx;old_sum[1]+=dv*nx*ny;old_sum[2]+=dv*ny*ny;
    }
    const auto& q=f.snapshot().odom_from_base.rotation_xyzw;
    check(std::abs(2.*std::atan2(q[2],q[3])-pi)<.05||std::abs(2.*std::atan2(q[2],q[3])+pi)<.05,"turned 180 deg");
    const auto b=f.lateral_drift_block();
    // analytic: m = ((cos(pi)-1)/w, sin(pi)/w) = (-2/w, 0)
    const double mx=-2./w,expected_xx=sigma*sigma*mx*mx;
    std::printf("block xx %.5f xy %.5f yy %.5f | analytic xx %.5f | old sum xx %.5f xy %.5f yy %.5f\n",
                b[0],b[1],b[3],expected_xx,old_sum[0],old_sum[1],old_sum[2]);
    check(std::abs(b[0]-expected_xx)<.03*expected_xx,"variance along the initial heading = sigma^2*(2T/pi)^2");
    check(std::abs(b[3])<.03*expected_xx&&std::abs(b[1])<.03*expected_xx,"almost nothing along the initial lateral axis");
    check(old_sum[2]>.2*expected_xx,"the per-step lateral sum spreads into y (wrong for a constant body-lateral speed)");
    // the block is really in the published covariance, on top of the filter's own growth
    const auto c1=*f.snapshot().pose_covariance;
    check(c1[0]-c0[0]>=b[0]-1e-9,"xx contains the block");
    // closing the interval keeps it; flow returning does not erase it
    const auto closed=b;
    f.begin_lateral_drift_interval();
    for(int i=0;i<25;++i)step(0.,true);
    const auto c2=*f.snapshot().pose_covariance;
    check(c2[0]-c0[0]>=closed[0]-1e-9,"closed interval stays after flow returns");
    check(f.lateral_drift_block()[0]==0.,"new interval starts empty");
    // budget timing
    YawFallbackOptions o;o.max_model_duration_ns=200*ms;YawFallback y(o);
    y.flow(100*ms);
    for(Stamp s=560;s<=600;s+=20){y.wheel(s*ms,.1);y.gyro((s+2)*ms,.1);}
    check(y.variance(602*ms).has_value(),"active");
    bool fresh=false;double sum=y.drift_time_increment(602*ms,&fresh);check(fresh&&sum==0.,"new interval");
    for(Stamp s=650;s<=1000;s+=50){sum+=y.drift_time_increment(s*ms,&fresh);check(!fresh,"same interval");}
    check(std::abs(sum-.2)<1e-12,"model time capped by the budget");
    YawFallbackOptions longer;longer.max_model_duration_ns=600000000000LL;
    bool threw=false;try{YawFallback bad(longer);}catch(const std::invalid_argument&){threw=true;}
    check(threw,"> 30 s requires the explicit model-only profile");
    longer.require_flow_before_model=false;YawFallback ok(longer);
    std::puts("ROTATION_AWARE_DRIFT_PASS");
}
