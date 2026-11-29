#include "odom/backends/mherb.hpp"
#include <cmath>
#include <stdexcept>
using namespace odom;
void checked(bool b,int line){if(!b)throw std::runtime_error("observability/outage scenario line "+std::to_string(line));}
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
        Transform t;if(c=="left")t.translation[1]=.2;else if(c=="right")t.translation[1]=-.2;return t;
    }
};
std::unique_ptr<Fusion> make(){return std::make_unique<Fusion>("base",std::make_unique<PlanarEstimator>(filter()),std::make_shared<TF>());}
Status send(Fusion& f,const SourceId& id,Stamp t,unsigned seq,std::vector<double> value){
    auto n=value.size();std::vector<double> r(n*n);for(std::size_t i=0;i<n;++i)r[i*n+i]=.001;
    return f.submit({*f.source(id),t,{},seq,std::move(value),std::move(r)});
}
int main(){
    auto f=make();
    check(f->add_source({"gyro","gyro_z","base","odom"})==Status::ok);
    check(send(*f,"gyro",0,0,{.2})==Status::ok);
    auto e=f->snapshot();auto o=*e.planar_observability;
    check(!e.local_valid&&!o.motion_valid&&o.physical_axes[5]&&!o.physical_axes[3]&&!o.physical_axes[4]);
    check(o.physical_rank==1&&!o.physical_axes[2]);
    check(f->add_source({"wheel","wheel_twist","base","odom"})==Status::ok);
    check(send(*f,"wheel",0,0,{.5,.2})==Status::ok);
    check(!f->snapshot().local_valid&&f->snapshot().planar_observability->physical_axes[3]);
    check(f->add_source({"constraint","nonholonomic_lateral","base","odom"})==Status::ok);
    check(send(*f,"constraint",0,0,{0.})==Status::ok);
    o=*f->snapshot().planar_observability;
    check(o.motion_valid&&f->snapshot().local_valid&&o.supported_axes[4]&&!o.physical_axes[4]);
    check(f->set_enabled("constraint",false)==Status::ok&&!f->snapshot().local_valid);
    auto flow=make();check(flow->add_source({"left","flow_xy","left","odom"})==Status::ok);
    check(flow->add_source({"right","flow_xy","right","odom"})==Status::ok);
    check(send(*flow,"left",0,0,{.3,0.})==Status::ok);
    o=*flow->snapshot().planar_observability;
    check(!o.physical_axes[3]&&!o.physical_axes[5]&&o.physical_axes[4]&&o.physical_rank==2);
    check(send(*flow,"right",0,0,{.7,0.})==Status::ok&&flow->snapshot().local_valid);
    check(flow->remove_source("right")==Status::ok&&!flow->snapshot().local_valid);
    for(const auto& name:{std::string("wheel"),std::string("camera")}){
        auto a=make();check(a->add_source({name,"wheel_planar_twist","base","odom"})==Status::ok);
        for(unsigned i=0;i<=100;++i)check(send(*a,name,i*10000000LL,i,{.5,0.,0.})==Status::ok);
        auto before=a->snapshot();check(before.local_valid&&std::abs(before.odom_from_base.translation[0]-.5)<.01);
        check(a->advance(1300000000LL)==Status::ok);
        auto coast=a->snapshot();check(coast.pose_covariance&&(*coast.pose_covariance)[0]>(*before.pose_covariance)[0]);
        check(a->advance(10000000000LL)==Status::ok);
        auto gap=a->snapshot();check(gap.prediction_held&&gap.trajectory_gap&&!gap.pose_covariance&&!gap.local_valid);
        check(gap.odom_from_base.translation==coast.odom_from_base.translation);
        check(a->advance(20000000000LL)==Status::ok&&a->snapshot().odom_from_base.translation==gap.odom_from_base.translation);
        check(send(*a,name,21000000000LL,101,{.5,0.,0.})==Status::ok);
        auto recovered=a->snapshot();check(!recovered.prediction_held&&recovered.trajectory_gap&&recovered.planar_observability->motion_valid&&!recovered.local_valid&&!recovered.pose_covariance);
        check(send(*a,name,21010000000LL,102,{.5,0.,0.})==Status::ok);
        check(a->snapshot().odom_from_base.translation[0]>gap.odom_from_base.translation[0]);
        check(a->reset_timeline(ResetMode::reset_local_origin)==Status::ok);
        check(send(*a,name,0,0,{.5,0.,0.})==Status::ok&&a->snapshot().local_valid&&!a->snapshot().trajectory_gap);
    }
}
