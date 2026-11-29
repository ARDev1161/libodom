#include "odom/backends/mherb.hpp"
#include <stdexcept>
using namespace odom;
void check(bool b){if(!b)throw std::runtime_error("pose history integration failure");}
struct TF final:ITransformProvider{
    std::optional<Transform> lookup(const FrameId&,const FrameId&,Stamp)const override{return Transform{};}
};
int main(){
#ifdef TEST_UKF
    auto filter=make_mherb_ukf();
#else
    auto filter=make_mherb_ekf();
#endif
    Fusion f("base",std::make_unique<PlanarEstimator>(std::move(filter)),std::make_shared<TF>());
    check(f.add_source({"t","wheel_planar_twist","base","odom"})==Status::ok);
    auto send=[&](Stamp t,unsigned seq){return f.submit({*f.source("t"),t,{},seq,{.5,0.,0.},{.001,0.,0.,0.,.001,0.,0.,0.,.001}});};
    check(f.local_pose_at(0).status==Status::unsupported);
    check(f.configure_pose_history({4,1000000000,100000000})==Status::ok);
    check(f.configure_temporal({TemporalPolicy::rewind_and_replay,8,0,1000000000})==Status::ok);
    check(send(0,0)==Status::ok&&send(20000000,2)==Status::ok);
    check(f.local_pose_history_size()==2&&f.local_pose_at(10000000).pose->interpolated);
    check(send(10000000,1)==Status::ok); // replay clears superseded snapshots
    check(f.local_pose_history_size()==1&&f.local_pose_at(0).status==Status::history_unavailable);
    check(f.local_pose_at(20000000).pose->local_valid);
    check(f.set_enabled("t",false)==Status::ok);
    check(!f.local_pose_at(20000000).pose->local_valid);
    check(f.reset_timeline(ResetMode::preserve_local_pose)==Status::ok&&f.local_pose_history_size()==0);
}
