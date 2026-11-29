#include "odom/backends/mherb.hpp"
#include <iostream>
#include <stdexcept>
#include <cmath>
using namespace odom;
void checked(bool b,int line){if(!b)throw std::runtime_error("global fusion example line "+std::to_string(line));}
#define check(x) checked((x),__LINE__)
std::unique_ptr<const IPlanarFilter> filter(){
#ifdef TEST_UKF
return make_mherb_ukf();
#else
return make_mherb_ekf();
#endif
}
struct TF final:ITransformProvider{
    std::optional<Transform> lookup(const FrameId&,const FrameId& c,Stamp)const override{
        Transform t;if(c=="gps")t.translation[0]=.4;else if(c!="base")return std::nullopt;return t;
    }
};
int main(){
    Fusion f("base",std::make_unique<PlanarEstimator>(filter()),std::make_shared<TF>());
    check(f.add_source({"wheel","wheel_planar_twist","base","odom"})==Status::ok);
    check(f.configure_pose_history({16,1000000000,100000000})==Status::ok);
    check(f.configure_temporal({TemporalPolicy::rewind_and_replay,16,0,1000000000})==Status::ok);
    auto send=[&](Stamp t,unsigned seq){return f.submit({*f.source("wheel"),t,{},seq,{.5,0.,0.},{.001,0.,0.,0.,.001,0.,0.,0.,.001}});};
    check(send(0,0)==Status::ok&&send(20000000,2)==Status::ok);
    check(f.configure_global_alignment(std::make_unique<GlobalAlignment>(filter(),AlignmentOptions{100000000}))==Status::ok);
    check(!f.snapshot().global_valid&&!f.snapshot().map_from_odom);
    AbsolutePlanarPose z;z.stamp=0;z.map_frame="map";z.sensor_frame="gps";z.map_from_sensor.translation={10.4,5.,0.};
    z.covariance={.01,0.,0.,0.,.01,0.,0.,0.,.001};z.evidence={"slam",1,0};
    auto local=f.snapshot();
    check(f.submit_global_pose(z)==Status::ok);
    auto e=f.snapshot();check(e.global_valid&&e.map_from_odom&&std::abs(e.map_from_odom->translation[0]-10.)<1e-8);
    check(e.odom_from_base.translation==local.odom_from_base.translation&&e.pose_covariance==local.pose_covariance);
    check(f.global_pose_at(20000000).pose->valid);
    check(f.submit_global_pose(z)==Status::duplicate);
    z.evidence.sequence=1;z.stamp=10000000;check(f.submit_global_pose(z)==Status::history_unavailable); // no interpolated covariance
    z.stamp=20000000;z.map_from_sensor.translation[0]=20.4+local.odom_from_base.translation[0];
    check(f.submit_global_pose(z,true)==Status::ok&&f.last_global_correction()->kind==GlobalCorrectionKind::relocalized);
    check(std::abs(f.snapshot().map_from_odom->translation[0]-20.)<1e-8&&f.snapshot().odom_from_base.translation==local.odom_from_base.translation);
    check(send(10000000,1)==Status::ok&&!f.snapshot().global_valid);
    check(f.last_global_correction()->kind==GlobalCorrectionKind::local_history_invalidated);
    z.evidence.sequence=2;check(f.submit_global_pose(z)==Status::ok);
    check(send(200000000,3)==Status::ok&&!f.snapshot().global_valid&&f.snapshot().local_valid);
    check(f.reset_global_alignment()==Status::ok&&f.last_global_correction()->kind==GlobalCorrectionKind::reset);
    check(f.reset_timeline(ResetMode::preserve_local_pose)==Status::ok);
    check(f.submit_global_pose(z)==Status::stale_generation);
    std::cout<<"Global alignment/relocalization replay PASS (local odometry unchanged)\n";
}
