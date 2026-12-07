// Lateral position uncertainty budget for model-only vy (YawFallback + Fusion).
#include "odom/backends/mherb.hpp"
#include "odom/yaw_fallback.hpp"
#include <cmath>
#include <stdexcept>
using namespace odom;
void check(bool b,const char* what){if(!b)throw std::runtime_error(what);}
struct TF final:ITransformProvider{
    std::optional<Transform> lookup(const FrameId& p,const FrameId& c,Stamp)const override{
        if(p!="base"||c!="base")return std::nullopt;return Transform{};
    }
};
constexpr Stamp ms=1000000;
double lateral_variance(const Estimate& e){
    const auto& q=e.odom_from_base.rotation_xyzw;
    const double yaw=std::atan2(2.*(q[3]*q[2]+q[0]*q[1]),1.-2.*(q[1]*q[1]+q[2]*q[2]));
    const double nx=-std::sin(yaw),ny=std::cos(yaw);const auto& c=*e.pose_covariance;
    return nx*nx*c[0]+2.*nx*ny*c[1]+ny*ny*c[7];
}
double longitudinal_variance(const Estimate& e){
    const auto& q=e.odom_from_base.rotation_xyzw;
    const double yaw=std::atan2(2.*(q[3]*q[2]+q[0]*q[1]),1.-2.*(q[1]*q[1]+q[2]*q[2]));
    const double nx=std::cos(yaw),ny=std::sin(yaw);const auto& c=*e.pose_covariance;
    return nx*nx*c[0]+2.*nx*ny*c[1]+ny*ny*c[7];
}
void budget(){
    YawFallbackOptions o;o.max_model_duration_ns=1000*ms;o.lateral_drift_std_m_s=.2;
    YawFallback f(o);
    check(f.drift_variance_increment(100*ms)==0.,"no budget while inactive");
    f.flow(100*ms);
    for(Stamp t=560;t<=600;t+=20){f.wheel(t*ms,.1);f.gyro((t+2)*ms,.1);}
    check(f.variance(602*ms).has_value(),"model active");
    double sum=0.;
    for(Stamp t=602;t<=902;t+=50){f.wheel(t*ms,.1);f.gyro((t+1)*ms,.1);f.variance((t+1)*ms);sum+=f.drift_variance_increment((t+1)*ms);}
    const double tau=(903.-602.)*1e-3;   // last call at 903 ms (t=902 + 1)
    check(std::abs(sum-.04*tau*tau)<1e-12,"sum is sigma^2*tau^2");
    check(f.drift_variance_increment(903*ms)==0.,"no double counting at the same time");
    double capped=0.;for(Stamp t=950;t<=2000;t+=50)capped+=f.drift_variance_increment(t*ms);
    check(std::abs(sum+capped-.04*1.*1.)<1e-12,"capped by the model budget (1 s)");
    f.flow(2100*ms);
    check(f.drift_variance_increment(2200*ms)==0.,"returning flow ends the outage budget");
    YawFallbackOptions d;YawFallback g(d);
    check(std::abs(g.drift_std()-std::sqrt(d.base_lateral_variance))<1e-15,"default sigma = sqrt(base variance)");
}
void fusion(){
    Fusion f("base",std::make_unique<PlanarEstimator>(make_mherb_ekf()),std::make_shared<TF>());
    check(f.add_source({"wheel","wheel_twist","base","odom"})==Status::ok,"wheel");
    check(f.add_source({"flow","floor_flow_xy","base","odom"})==Status::ok,"flow");
    check(f.add_lateral_position_variance(.01)==Status::uninitialized,"needs an estimate");
    Stamp t=0;unsigned seq=1;
    auto step=[&](bool flow){
        t+=20*ms;
        check(f.submit({*f.source("wheel"),t,{},seq,{.3,0.},{1e-4,0.,0.,1e-4}})==Status::ok,"wheel ok");
        if(flow)check(f.submit({*f.source("flow"),t,{},seq,{.3,0.},{1e-4,0.,0.,1e-4}})==Status::ok,"flow ok");
        ++seq;
    };
    for(int i=0;i<50;++i)step(true);
    auto a=f.snapshot();check(a.local_valid&&a.pose_covariance.has_value(),"valid");
    const double lat0=lateral_variance(a),lon0=longitudinal_variance(a);
    check(f.add_lateral_position_variance(-1.)==Status::invalid_measurement,"negative rejected");
    check(f.add_lateral_position_variance(.04)==Status::ok,"added");
    auto b=f.snapshot();
    check(std::abs(lateral_variance(b)-lat0-.04)<1e-9,"lateral grows by exactly the increment");
    check(std::abs(longitudinal_variance(b)-lon0)<1e-9,"longitudinal unchanged");
    check(std::abs(f.lateral_position_variance_added()-.04)<1e-15,"accounted");
    // Returning velocity measurements refine the twist, not the already accumulated offset.
    for(int i=0;i<50;++i)step(true);
    auto c=f.snapshot();
    check(lateral_variance(c)>=lat0+.04-1e-9,"accumulated lateral uncertainty is not erased by flow");
    // Not representable in a replay history.
    Fusion r("base",std::make_unique<PlanarEstimator>(make_mherb_ekf()),std::make_shared<TF>());
    check(r.add_source({"wheel","wheel_twist","base","odom"})==Status::ok,"wheel r");
    check(r.configure_temporal({TemporalPolicy::rewind_and_replay,64,50000000,1000000000})==Status::ok,"replay");
    check(r.submit({*r.source("wheel"),20*ms,{},1,{.3,0.},{1e-4,0.,0.,1e-4}})==Status::ok,"wheel r ok");
    check(r.add_lateral_position_variance(.01)==Status::unsupported,"replay unsupported");
}
void pseudo_keeps_pose(){
    for(bool reduce:{true,false}){
        PlanarOptions options;options.pseudo_observations_reduce_pose_uncertainty=reduce;
        Fusion f("base",std::make_unique<PlanarEstimator>(make_mherb_ekf(),options),std::make_shared<TF>());
        check(f.add_source({"wheel","wheel_twist","base","odom"})==Status::ok,"wheel");
        check(f.add_source({"flow","floor_flow_xy","base","odom"})==Status::ok,"flow");
        check(f.add_source({"prior","nonholonomic_lateral","base","odom"})==Status::ok,"prior");
        Stamp t=0;unsigned seq=1,ps=1;
        for(int i=0;i<30;++i){t+=20*ms;
            check(f.submit({*f.source("wheel"),t,{},seq,{.3,0.},{1e-4,0.,0.,1e-4}})==Status::ok,"w");
            check(f.submit({*f.source("flow"),t,{},seq,{.3,0.},{1e-4,0.,0.,1e-4}})==Status::ok,"f");++seq;}
        // flow lost: wheel only for 0.3 s (vy free, lateral uncertainty grows), then the prior
        for(int i=0;i<15;++i){t+=20*ms;check(f.submit({*f.source("wheel"),t,{},seq++,{.3,0.},{1e-4,0.,0.,1e-4}})==Status::ok,"w2");}
        const double before=lateral_variance(f.snapshot());
        check(f.submit({*f.source("prior"),t,{},ps++,{0.},{.01}})==Status::ok,"prior ok");
        const double after=lateral_variance(f.snapshot());
        if(reduce)check(after<before,"default: the constraint shrinks lateral pose variance");
        else check(after>=before-1e-12,"model constraint must not shrink lateral pose variance");
        check(f.snapshot().local_valid,"still valid with the prior");
    }
}
int main(){budget();fusion();pseudo_keeps_pose();}
