#include "odom/backends/mherb.hpp"
#include <cmath>
#include <stdexcept>
using namespace odom;
void check(bool b){if(!b)throw std::runtime_error("checkpoint/replay/forecast failure");}
std::unique_ptr<const IPlanarFilter> filter(){
#ifdef TEST_UKF
    return make_mherb_ukf();
#else
    return make_mherb_ekf();
#endif
}
struct TF final:ITransformProvider{
    std::optional<Transform> lookup(const FrameId&,const FrameId&,Stamp)const override{return Transform{};}
};
struct MovingTF final:ITransformProvider{
    bool available=true;
    std::optional<Transform> lookup(const FrameId&,const FrameId&,Stamp)const override{
        Transform t;t.translation={.4,0.,0.};return t;
    }
    std::optional<MountTwist> lookup_mount_twist(const FrameId&,const FrameId&,Stamp stamp)const override{
        if(!available)return std::nullopt;
        return MountTwist{stamp,{.3,-.2,0.},{0.,0.,.1}};
    }
};
struct RejectNoise final:IUncertaintyModel{
    std::optional<std::vector<double>> observation_covariance(const ResolvedMeasurement& m)const override{
        if(m.measurement.value[0]>10.)return std::nullopt;
        return m.measurement.covariance;
    }
};
void compare(const Estimate& a,const Estimate& b){
    check(a.stamp==b.stamp&&a.local_valid==b.local_valid);
    for(int i=0;i<3;++i)check(std::abs(a.odom_from_base.translation[i]-b.odom_from_base.translation[i])<1e-10);
    for(int i=0;i<6;++i)check(std::abs(a.body_twist[i]-b.body_twist[i])<1e-10);
    for(int i=0;i<36;++i)check(std::abs((*a.pose_covariance)[i]-(*b.pose_covariance)[i])<1e-10);
}
int main(){
    PlanarEstimator x(filter()),y(filter());
    check(x.predict_at(0).status==Status::uninitialized);
    auto cp=x.checkpoint();
    check(y.restore(*cp)==Status::invalid_configuration);
    SourceConfig c{"t","wheel_planar_twist","base","odom"};
    ResolvedMeasurement m{{{"t",1},0,{},0,{.5,0.,0.},{.001,0.,0.,0.,.001,0.,0.,0.,.001}},c,{},{}};
    check(x.update(m)==Status::ok);
    auto s=x.snapshot();auto saved=x.checkpoint();
    check(x.advance(100000000LL)==Status::ok&&x.restore(*saved)==Status::ok);compare(x.snapshot(),s);
    auto pred=x.predict_at(100000000LL);check(pred.status==Status::ok&&pred.estimate&&pred.estimate->stamp==100000000LL);
    auto trajectory=x.predict_trajectory(1000000000LL,300000000LL);
    check(trajectory.status==Status::ok&&trajectory.estimates.size()==4&&trajectory.estimates.back().stamp==1000000000LL);
    check(!trajectory.estimates.back().local_valid);
    check(x.predict_at(1000000001LL).status==Status::time_gap);
    check(x.predict_at(-1).status==Status::out_of_order);
    check(x.predict_trajectory(1000000000LL,1).status==Status::invalid_configuration);
    compare(x.snapshot(),s);
    check(x.advance(100000000LL)==Status::ok);compare(x.snapshot(),*pred.estimate);
    check(x.restore(*cp)==Status::ok&&!x.snapshot().local_valid);
    check(x.update(m)==Status::ok&&x.advance(100000000LL)==Status::ok);
    auto pose=x.snapshot().odom_from_base.translation;auto old=x.checkpoint();
    check(x.reset(ResetMode::preserve_local_pose)==Status::ok);
    check(x.snapshot().odom_from_base.translation==pose&&!x.snapshot().local_valid&&x.snapshot().timeline_epoch==1);
    check(x.restore(*old)==Status::invalid_configuration);
    check(x.reset(ResetMode::reset_local_origin)==Status::ok&&x.snapshot().odom_from_base.translation[0]==0.&&x.snapshot().timeline_epoch==2);
    Fusion ordered("base",std::make_unique<PlanarEstimator>(filter()),std::make_shared<TF>());
    Fusion late("base",std::make_unique<PlanarEstimator>(filter()),std::make_shared<TF>());
    c.uncertainty=std::make_shared<RejectNoise>();
    SourceConfig gyro{"g","gyro_z","base","odom"};
    for(auto* f:{&ordered,&late})check(f->configure_sources({c,gyro})==Status::ok);
    check(late.configure_temporal({TemporalPolicy::rewind_and_replay,8,0,1000000000LL})==Status::ok);
    auto twist=[](Fusion& f,Stamp t,unsigned seq,double vx){
        return f.ingest({*f.source("t"),t,{},seq,{vx,0.,.1},{.001,0.,0.,0.,.001,0.,0.,0.,.001}});
    };
    auto angular=[](Fusion& f,Stamp t,unsigned seq){return f.ingest({*f.source("g"),t,{},seq,{.2},{.001}});};
    check(twist(ordered,0,0,.5)==Status::ok);
    check(twist(ordered,100000000LL,1,.7)==Status::ok);
    check(angular(ordered,200000000LL,0)==Status::ok);
    check(twist(ordered,300000000LL,2,.4)==Status::ok);
    check(ordered.advance(400000000LL)==Status::ok);
    check(twist(late,0,0,.5)==Status::ok);
    check(angular(late,200000000LL,0)==Status::ok);
    check(twist(late,300000000LL,2,.4)==Status::ok);
    check(late.advance(400000000LL)==Status::ok);
    check(twist(late,100000000LL,1,.7)==Status::ok);
    compare(ordered.snapshot(),late.snapshot());
    check(late.diagnostics()[1].accepted==3);
    auto before=late.snapshot();auto size=late.replay_history_size();
    check(twist(late,100000000LL,1,.7)==Status::duplicate);
    check(twist(late,350000000LL,3,99.)==Status::invalid_measurement);
    compare(late.snapshot(),before);check(late.replay_history_size()==size);
    check(late.reset_source("g")==Status::ok&&late.replay_history_size()==0);
    check(twist(late,350000000LL,3,.1)==Status::history_unavailable);
    check(twist(late,500000000LL,3,.1)==Status::ok);
    compare(late.snapshot(),late.snapshot());
    // Exercise all new models through real Fusion and the selected numerical backend.
    PlanarOptions geometry_options;geometry_options.initial_pose_variance=.02;
    Fusion geometry("base",std::make_unique<PlanarEstimator>(filter(),geometry_options),std::make_shared<TF>());
    SourceConfig landmark{"tag","landmark_pose_se2","base","odom"};
    check(geometry.add_source(landmark)==Status::unsupported);
    landmark.fixed_anchor=FixedAnchor{"tag42",{4.,2.,0.},.3};
    SourceConfig range{"radio","anchor_range","base","odom"};range.fixed_anchor=FixedAnchor{"a1",{3.,4.,1.},0.};
    SourceConfig bearing{"direction","anchor_bearing","base","odom"};bearing.fixed_anchor=FixedAnchor{"a2",{3.,-4.,0.},0.};
    SourceConfig position{"position","absolute_position_xy","base","odom"};
    check(geometry.configure_sources({landmark,range,bearing,position})==Status::ok);
    auto tag=*geometry.source("tag");
    Measurement observation{tag,0,{},0,{3.9,2.,.3},{.01,0.,0.,0.,.01,0.,0.,0.,.001}};
    observation.ambiguous=true;check(geometry.submit(observation)==Status::invalid_measurement);
    observation.ambiguous=false;check(geometry.submit(observation)==Status::ok);
    check(geometry.submit({*geometry.source("position"),0,{},0,{.1,0.},{.002,0.,0.,.002}})==Status::ok);
    check(geometry.submit({*geometry.source("radio"),0,{},0,{std::sqrt(2.9*2.9+17.)},{.02}})==Status::ok);
    check(geometry.submit({*geometry.source("direction"),0,{},0,{std::atan2(-4.,2.9)},{.02}})==Status::ok);
    auto geo=geometry.snapshot();
    check(geo.odom_from_base.translation[0]>.03&&geo.odom_from_base.translation[0]<.2&&!geo.local_valid);
    check(geo.planar_observability&&geo.planar_observability->physical_rank>=2);
    landmark.fixed_anchor->position[0]+=1.;
    check(geometry.configure_sources({landmark,range,bearing,position})==Status::ok);
    check(geometry.source("tag")->generation!=tag.generation);
    check(geometry.submit(observation)==Status::stale_generation);
    auto moving=std::make_shared<MovingTF>();
    Fusion dynamic("base",std::make_unique<PlanarEstimator>(filter()),moving);
    SourceConfig dyn{"moving","dynamic_twist_se2","head","odom"};
    check(dynamic.add_source(dyn)==Status::unsupported);
    dyn.rigid_mount=false;check(dynamic.add_source(dyn)==Status::ok);
    auto sample=Measurement{*dynamic.source("moving"),0,{},0,{.9,-.04,.5},{.001,0.,0.,0.,.001,0.,0.,0.,.001}};
    moving->available=false;check(dynamic.submit(sample)==Status::missing_transform);
    moving->available=true;check(dynamic.submit(sample)==Status::ok);
    auto dv=dynamic.snapshot();check(dv.local_valid);
    check(std::abs(dv.body_twist[0]-.6)<.002&&std::abs(dv.body_twist[1])<.002&&std::abs(dv.body_twist[5]-.4)<.002);
    sample.stamp=100000000;sample.sequence=1;check(dynamic.submit(sample)==Status::ok);
    auto before_missing=dynamic.snapshot();moving->available=false;
    sample.stamp=200000000;sample.sequence=2;check(dynamic.submit(sample)==Status::missing_transform);
    compare(dynamic.snapshot(),before_missing);
    check(late.configure_temporal({TemporalPolicy::rewind_and_replay,2,0,1000000000LL})==Status::ok);
    check(twist(late,600000000LL,4,.1)==Status::ok);
    check(twist(late,700000000LL,5,.1)==Status::ok);
    check(twist(late,800000000LL,6,.1)==Status::ok);
    check(late.replay_history_size()==2);
    check(angular(late,600000000LL,0)==Status::history_unavailable);
    // Recover with a new clock epoch, without unannounced local-pose reset.
    auto previous=late.snapshot();auto old_t=*late.source("t");
    auto revision=late.config_revision();
    check(late.reset_timeline(ResetMode::preserve_local_pose)==Status::ok);
    check(late.timeline_epoch()==1&&late.config_revision()==revision+1&&late.replay_history_size()==0);
    check(late.snapshot().odom_from_base.translation==previous.odom_from_base.translation&&!late.snapshot().local_valid);
    check(late.predict_at(1).status==Status::uninitialized);
    check(late.ingest({old_t,0,{},0,{.1,0.,0.},{.1,0.,0.,0.,.1,0.,0.,0.,.1}})==Status::stale_generation);
    check(twist(late,0,0,.5)==Status::ok&&late.snapshot().timeline_epoch==1);
    check(late.predict_at(100000000LL).estimate->timeline_epoch==1);
    check(late.configure_temporal({TemporalPolicy::reorder,8,0})==Status::ok);
    auto old_g=*late.source("g");auto before_reset=late.snapshot();
    check(angular(late,200000000LL,0)==Status::queued);
    check(late.pending_measurements()==1&&late.reset_source("g")==Status::ok);
    check(late.pending_measurements()==0&&late.snapshot().odom_from_base.translation==before_reset.odom_from_base.translation);
    check(late.ingest({old_g,200000000LL,{},0,{.2},{.01}})==Status::stale_generation);
    check(angular(late,200000000LL,0)==Status::queued);
    check(late.set_enabled("g",false)==Status::ok&&late.pending_measurements()==0);
    check(late.set_enabled("g",true)==Status::ok);
    check(angular(late,300000000LL,0)==Status::queued);
    check(late.remove_source("g")==Status::ok&&late.pending_measurements()==0);
    check(late.add_source(gyro)==Status::ok);
    check(angular(late,300000000LL,0)==Status::queued);
    check(twist(late,400000000LL,1,.4)==Status::queued);
    auto drained=late.flush_until(400000000LL);
    check(drained.outcomes.size()==2&&drained.outcomes[0].status==Status::ok&&drained.outcomes[1].status==Status::ok);
    check(late.advance(1100000000LL)==Status::ok&&!late.snapshot().local_valid);
    check(twist(late,1200000000LL,2,.4)==Status::queued);
    check(late.flush_until(1200000000LL).outcomes[0].status==Status::ok&&late.snapshot().local_valid);
    check(angular(late,1300000000LL,1)==Status::queued);
    check(late.reset_timeline(ResetMode::reset_local_origin)==Status::ok&&late.pending_measurements()==0);
    check(late.snapshot().odom_from_base.translation[0]==0.&&late.snapshot().timeline_epoch==2);
    check(twist(late,0,0,.5)==Status::queued);
    check(late.flush_until(0).outcomes[0].status==Status::ok);
}
