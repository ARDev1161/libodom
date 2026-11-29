#include "odom/backends/mherb.hpp"
#include "odom/local_global.hpp"
#include <cmath>
#include <stdexcept>
using namespace odom;
void checked(bool b,int line){if(!b)throw std::runtime_error("alignment regression "+std::to_string(line));}
#define check(x) checked((x),__LINE__)
std::unique_ptr<const IPlanarFilter> filter(){
#ifdef TEST_UKF
return make_mherb_ukf();
#else
return make_mherb_ekf();
#endif
}
Transform pose(double x,double y,double yaw){return {{x,y,0.},{0.,0.,std::sin(yaw/2),std::cos(yaw/2)}};}
int main(){
    GlobalAlignment g(filter(),{100});
    LocalPoseSample l{0,1,"odom","base",pose(2.,1.,.3),std::array<double,36>{},true,false,false};
    (*l.covariance)[0]=(*l.covariance)[7]=.01;(*l.covariance)[35]=.001;
    AbsolutePlanarPose z;z.timeline_epoch=1;z.map_frame="map";z.sensor_frame="gps";
    z.base_from_sensor=pose(.4,-.2,.1);z.base_from_sensor.translation[2]=.3;
    const double a=.7;
    const double ox=2.+.4*std::cos(.3)+.2*std::sin(.3),oy=1.+.4*std::sin(.3)-.2*std::cos(.3);
    z.map_from_sensor=pose(10.+std::cos(a)*ox-std::sin(a)*oy,5.+std::sin(a)*ox+std::cos(a)*oy,a+.4);
    z.covariance={.01,0.,0.,0.,.01,0.,0.,0.,.001};z.evidence={"absolute",1,0};
    check(g.compose(l).status==Status::uninitialized);
    auto n=normalize_absolute_pose(z,l);check(n.status==Status::ok&&n.anchor->covariance);
    auto expected=*n.anchor->map_from_odom;
    check(std::abs(expected.translation[0]-10.)<1e-9&&std::abs(expected.translation[1]-5.)<1e-9);
    check(std::abs(expected.rotation_xyzw[2]-std::sin(a/2))<1e-9);
    check(g.update(z,l)==Status::ok&&g.compose(l).pose->valid);
    check(g.update(z,l)==Status::duplicate);
    const auto initial=*g.anchor_at(0,1).anchor->covariance;
    for(unsigned i=1;i<20;++i){z.evidence.sequence=i;check(g.update(z,l)==Status::ok);}
    auto final=*g.anchor_at(0,1).anchor->covariance;
    for(int i=0;i<9;++i)check(std::abs(initial[i]-final[i])<1e-8); // no false certainty on correlated copies
    check(g.anchor_at(101,1).status==Status::time_gap);
    check(g.anchor_at(0,2).status==Status::history_unavailable);
    z.evidence.sequence=20;z.stamp=1;check(g.update(z,l)==Status::history_unavailable);
    z.stamp=0;z.covariance[0]=-1.;check(g.update(z,l)==Status::invalid_measurement);
    check(g.anchor_at(0,1).anchor->map_from_odom->translation==expected.translation||
          std::abs(g.anchor_at(0,1).anchor->map_from_odom->translation[0]-10.)<1e-8);
    z.covariance[0]=.01;z.map_from_sensor.translation[0]+=1.;
    check(g.update(z,l)==Status::ok);
    check(g.anchor_at(0,1).anchor->map_from_odom->translation[0]>10.4);
    check(l.odom_from_base.translation[0]==2.);
    GlobalAlignment partial(filter(),{100});
    AbsolutePlanarPosition pos;pos.timeline_epoch=1;pos.map_frame="map";pos.sensor_frame="gps";
    pos.base_from_sensor=z.base_from_sensor;pos.map_sensor_xy={z.map_from_sensor.translation[0],z.map_from_sensor.translation[1]};
    pos.covariance={.01,0.,0.,.01};pos.evidence={"fix",1,0};
    check(partial.update(pos,l)==Status::ok);
    auto pa=partial.anchor_at(0,1);check(pa.anchor&&pa.anchor->position_constraint&&!pa.anchor->map_from_odom&&!pa.anchor->observed_axes[2]);
    check(std::abs(pa.anchor->position_constraint->odom_sensor_xy[0]-ox)<1e-9);
    check(partial.compose(l).status==Status::unsupported);
    check(partial.update(z,l)==Status::ok);
    z.evidence.sequence=21;
    check(partial.relocalize(z,l)==Status::ok&&partial.last_event()->kind==GlobalCorrectionKind::relocalized);
    pos.stamp=l.stamp=80;pos.evidence.sequence=1;
    check(partial.update(pos,l)==Status::ok);
    check(partial.anchor_at(80,1).anchor->heading_stamp==0);
    check(partial.anchor_at(101,1).anchor->position_constraint&&!partial.anchor_at(101,1).anchor->map_from_odom);
    GlobalSelectionOptions o{.9,.5,.3,.5,.3,2,{.01,0,0,0,.01,0,0,0,.01},1,.3};
    GlobalAlignment selected(filter(),{100});
    GlobalPosterior p{80,1,"map","base",GlobalPosteriorKind::weighted_particles,{true,true,true},
        {{.5,{4.,1.,.3},{}},{.5,{4.1,1.,.3},{}}}};
    check(selected.update(p,l,o,{"posterior",1,0})==Status::ok);
    check(selected.update(p,l,o,{"posterior",1,0})==Status::duplicate);
    const auto old=selected.last_event()->revision;
    p.hypotheses[0].map_pose[0]+=10;p.hypotheses[1].map_pose[0]+=10;
    check(selected.update(p,l,o,{"posterior",1,1})==Status::outlier);
    check(selected.last_event()->revision==old);
    check(selected.update(p,l,o,{"posterior",1,1},true)==Status::ok);
    check(selected.last_event()->kind==GlobalCorrectionKind::relocalized&&l.odom_from_base.translation[0]==2.);
    partial.reset(80,1);check(partial.anchor_at(80,1).status==Status::uninitialized);
    check(partial.update(pos,l)==Status::duplicate);
}
