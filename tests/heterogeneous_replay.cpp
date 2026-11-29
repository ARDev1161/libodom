#include "odom/backends/mherb.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>
using namespace odom;
void checked(bool b,int line){if(!b)throw std::runtime_error("heterogeneous replay regression at line "+std::to_string(line));}
#define check(x) checked((x),__LINE__)
std::unique_ptr<const IPlanarFilter> filter(){
#ifdef TEST_UKF
    return make_mherb_ukf();
#else
    return make_mherb_ekf();
#endif
}
struct TF final:ITransformProvider{
    std::optional<Transform> lookup(const FrameId& parent,const FrameId& child,Stamp)const override{
        if(parent!="base")return std::nullopt;
        Transform t;
        if(child=="camera_b"){t.translation={.2,-.1,.3};t.rotation_xyzw={0.,0.,std::sin(.2),std::cos(.2)};}
        else if(child=="tag"){t.translation={.1,.15,.3};t.rotation_xyzw={0.,0.,std::sin(-.15),std::cos(-.15)};}
        else if(child=="radio"){t.translation={-.2,.1,.4};}
        else if(child!="base")return std::nullopt;
        return t;
    }
};
SourceConfig config(const std::string& id,const std::string& model,const std::string& frame="base"){
    SourceConfig c{id,model,frame,"odom"};
    auto p=std::make_shared<SourceProvenance>();p->physical_sources={id};p->complete=true;c.provenance=p;
    return c;
}
int main(){
    const double vx=.4,vy=.08,w=.2;
    auto tf=std::make_shared<TF>();
    PlanarOptions o;o.initial_pose_variance=.001;
    Fusion f("base",std::make_unique<PlanarEstimator>(filter(),o,default_planar_models(),make_omnidirectional_model()),tf);
    auto a=config("camera_a","camera_twist_se2"),b=config("camera_b","camera_twist_se2","camera_b");
    auto wheel=config("wheel","wheel_twist"),gyro=config("gyro","gyro_z");
    auto tag=config("tag","landmark_pose_se2","tag");tag.fixed_anchor=FixedAnchor{"marker",{3.,2.,.3},.7};
    auto radio=config("radio","anchor_range","radio");radio.fixed_anchor=FixedAnchor{"uwb",{2.,-3.,1.},0.};
    auto bearing=config("bearing","anchor_bearing");bearing.fixed_anchor=FixedAnchor{"bearing",{4.,-2.,0.},0.};
    auto position=config("position","absolute_position_xy");
    std::vector<SourceConfig> cfg={a,b,wheel,gyro,tag,radio,bearing,position};
    check(f.configure_sources(cfg)==Status::ok);
    check(f.relation("camera_a","camera_b")==ProvenanceRelation::declared_independent);
    auto correlated=b;correlated.provenance=a.provenance;
    auto invalid=cfg;invalid[1]=correlated;
    check(f.configure_sources(invalid)==Status::correlated_evidence);
    check(f.add_source(config("relative","relative_pose_se2"))==Status::unsupported);
    auto send=[&](const SourceId& id,Stamp stamp,unsigned seq,std::vector<double> value){
        std::vector<double> cov(value.size()*value.size());for(std::size_t i=0;i<value.size();++i)cov[i*value.size()+i]=.002;
        return f.submit({*f.source(id),stamp,{},seq,std::move(value),std::move(cov)});
    };
    unsigned bseq=0;double worst=0.;
    for(unsigned i=0;i<=100;++i){
        const Stamp t=i*20000000LL;const double sec=i*.02,theta=w*sec;
        const double x=(vx*std::sin(theta)-vy*(1.-std::cos(theta)))/w;
        const double y=(vx*(1.-std::cos(theta))+vy*std::sin(theta))/w;
        const double c=std::cos(theta),s=std::sin(theta);
        if(i==40){
            const auto old=*f.source("camera_b");check(f.reset_source("camera_b")==Status::ok);bseq=0;
            check(f.submit({old,t,{},0,{0.,0.,0.},{.01,0.,0.,0.,.01,0.,0.,0.,.01}})==Status::stale_generation);
        }
        if(i==60)check(f.set_enabled("camera_b",false)==Status::ok);
        if(i==80){check(f.set_enabled("camera_b",true)==Status::ok);bseq=0;}
        check(send("camera_a",t,i,{vx,vy,w})==Status::ok);
        if(i<60||i>=80){
            const double sx=vx+w*.1,sy=vy+w*.2;
            check(send("camera_b",t,bseq++,{std::cos(.4)*sx+std::sin(.4)*sy,-std::sin(.4)*sx+std::cos(.4)*sy,w})==Status::ok);
        }
        check(send("wheel",t,i,{vx,w})==Status::ok);
        check(send("gyro",t,i,{w})==Status::ok);
        const double tx=x+c*.1-s*.15,ty=y+s*.1+c*.15,heading=theta-.3;
        const double dx=3.-tx,dy=2.-ty;
        check(send("tag",t,i,{std::cos(heading)*dx+std::sin(heading)*dy,-std::sin(heading)*dx+std::cos(heading)*dy,.7-heading})==Status::ok);
        const double rx=x-c*.2-s*.1,ry=y-s*.2+c*.1;
        check(send("radio",t,i,{std::hypot(std::hypot(2.-rx,-3.-ry),.6)})==Status::ok);
        check(send("bearing",t,i,{std::atan2(-2.-y,4.-x)-theta})==Status::ok);
        check(send("position",t,i,{x,y})==Status::ok);
        const auto est=f.snapshot();check(est.local_valid&&!est.trajectory_gap&&est.pose_covariance);
        check(est.planar_observability&&est.planar_observability->physical_rank==6);
        worst=std::max(worst,std::hypot(est.odom_from_base.translation[0]-x,est.odom_from_base.translation[1]-y));
        check(std::abs(est.body_twist[0]-vx)<.01&&std::abs(est.body_twist[1]-vy)<.01&&std::abs(est.body_twist[5]-w)<.01);
        check(std::abs(std::remainder(2.*std::atan2(est.odom_from_base.rotation_xyzw[2],est.odom_from_base.rotation_xyzw[3])-theta,2.*std::acos(-1.)))<.02);
    }
    check(worst<.03);
    auto before=f.snapshot();auto old=*f.source("camera_a");
    check(f.reset_timeline(ResetMode::preserve_local_pose)==Status::ok);
    check(f.snapshot().odom_from_base.translation==before.odom_from_base.translation&&!f.snapshot().local_valid);
    check(f.submit({old,0,{},0,{vx,vy,w},{.01,0.,0.,0.,.01,0.,0.,0.,.01}})==Status::stale_generation);
    check(send("camera_a",0,0,{vx,vy,w})==Status::ok);
    check(f.snapshot().local_valid);
    std::cout<<"HETEROGENEOUS_REPLAY worst_xy_error_m="<<worst<<"\n";
}
