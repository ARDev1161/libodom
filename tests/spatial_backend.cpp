#include "odom/backends/spatial.hpp"
#include <cmath>
#include <stdexcept>
using namespace odom;
void check(bool b){if(!b)throw std::runtime_error("spatial backend contract");}
struct TF final:ITransformProvider{
    std::optional<Transform> lookup(const FrameId&,const FrameId&,Stamp)const override{return Transform{};}
};
Measurement measurement(SourceHandle h,Stamp t,std::uint64_t seq,std::vector<double> v,std::size_t n){
    Measurement m;m.source=std::move(h);m.stamp=t;m.sequence=seq;m.value=std::move(v);
    m.covariance.assign(n*n,0);for(std::size_t i=0;i<n;++i)m.covariance[i*n+i]=.0001;return m;
}
int main(){
    BackendRegistry r;check(register_spatial_gaussian(r)==Status::ok);
    auto b=r.create("spatial.gaussian");check(bool(b)&&!b->snapshot().local_valid);
    BackendRequirements req;req.state_layout=spatial_state_layout;req.outputs={BackendOutput::spatial_observability};
    check(bool(r.create("spatial.gaussian",req)));
    req.joint_intervals=true;check(!r.create("spatial.gaussian",req));
    Fusion f("base",std::move(b),std::make_shared<TF>());
    SourceConfig gyro{"gyro","spatial_gyro_xyz","base","odom"};
    SourceConfig twist{"twist","spatial_twist_se3","base","odom"};
    twist.report_innovation=true;
    check(f.configure_sources({gyro,twist})==Status::ok);
    check(f.submit(measurement(*f.source("gyro"),0,1,{0,0,0},3))==Status::ok);
    check(!f.snapshot().local_valid&&f.snapshot().spatial_observability->physical_twist_rank==3);
    auto m=measurement(*f.source("twist"),0,1,{.5,.1,.2,0,0,0},6);
    check(f.submit(m)==Status::ok&&f.snapshot().local_valid);
    check(f.advance(100000000)==Status::ok);
    auto e=f.snapshot();check(e.local_valid&&std::abs(e.odom_from_base.translation[2]-.02)<.001);
    check(e.pose_covariance&&e.twist_covariance&&!e.planar_observability);
    m.stamp=50000000;m.sequence=2;check(f.submit(m)==Status::out_of_order);
    check(f.snapshot().stamp==100000000);
    check(f.set_enabled("twist",false)==Status::ok&&!f.snapshot().local_valid);
    check(f.advance(1200000000)==Status::ok);
    e=f.snapshot();check(!e.local_valid&&e.prediction_held&&e.trajectory_gap&&!e.pose_covariance);
    check(f.set_enabled("twist",true)==Status::ok);
    m=measurement(*f.source("twist"),1200000000,1,{.5,.1,.2,0,0,0},6);
    check(f.submit(m)==Status::ok&&!f.snapshot().local_valid&&f.snapshot().trajectory_gap);
    check(f.reset_timeline(ResetMode::reset_local_origin)==Status::ok);
    m=measurement(*f.source("twist"),0,1,{.5,.1,.2,0,0,0},6);
    check(f.submit(m)==Status::ok&&f.snapshot().local_valid);
    check(f.predict_at(100000000).status==Status::unsupported);
    check(f.configure_temporal({TemporalPolicy::fixed_lag})==Status::unsupported);
}
