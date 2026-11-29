#include "odom/local_global.hpp"
#include <stdexcept>
#include <cmath>
using namespace odom;
void check(bool b){if(!b)throw std::runtime_error("local/global contract failure");}
Transform pose(double x,double y,double yaw){return {{x,y,0.},{0.,0.,std::sin(yaw/2),std::cos(yaw/2)}};}
int main(){
    LocalPoseHistory h;
    check(h.at(0).status==Status::unsupported);
    check(h.configure({3,100,50})==Status::ok);
    LocalPoseSample a{0,1,"odom","base",pose(0.,0.,3.1),std::array<double,36>{},true,false,false};
    (*a.covariance)[0]=(*a.covariance)[7]=(*a.covariance)[35]=.1;
    auto b=a;b.stamp=20;b.odom_from_base=pose(2.,0.,-3.1);
    check(h.append(a)==Status::ok&&h.append(b)==Status::ok);
    auto mid=h.at(10);check(mid.status==Status::ok&&mid.pose&&mid.pose->interpolated&&!mid.pose->covariance);
    check(std::abs(mid.pose->odom_from_base.translation[0]-1.)<1e-9);
    check(std::abs(mid.pose->odom_from_base.rotation_xyzw[3])<1e-6);
    check(h.at(-1).status==Status::history_unavailable&&h.at(21).status==Status::history_unavailable);
    check(h.append(a)==Status::out_of_order);
    GlobalAnchor anchor;anchor.stamp=0;anchor.timeline_epoch=1;anchor.map_frame="map";anchor.odom_frame="odom";anchor.base_frame="base";
    check(compose_global_pose({},a).status==Status::uninitialized);
    check(compose_global_pose(anchor,a).status==Status::unsupported);
    anchor.map_from_odom=pose(10.,5.,std::acos(-1.)/2.);anchor.observed_axes={true,true,true};
    anchor.covariance=std::array<double,9>{.1,0.,0.,0.,.1,0.,0.,0.,.1};
    auto out=compose_global_pose(anchor,b);check(out.status==Status::ok&&out.pose->valid&&out.pose->covariance);
    check(std::abs(out.pose->map_from_base.translation[0]-10.)<1e-9&&std::abs(out.pose->map_from_base.translation[1]-7.)<1e-9);
    check((*out.pose->covariance)[0]>.4); // anchor yaw uncertainty and lever arm
    auto geometry=compose_global_pose(anchor,*mid.pose);check(geometry.status==Status::ok&&!geometry.pose->valid&&!geometry.pose->covariance);
    auto wrong=b;wrong.timeline_epoch=2;check(compose_global_pose(anchor,wrong).status==Status::history_unavailable);
    wrong=b;wrong.trajectory_gap=true;check(compose_global_pose(anchor,wrong).status==Status::history_unavailable);
    b.stamp=80;b.local_valid=false;check(h.append(b)==Status::ok);
    check(h.at(40).status==Status::history_unavailable);
    b.stamp=150;check(h.append(b)==Status::ok&&h.size()==2&&h.at(20).status==Status::history_unavailable);
    h.clear();check(h.at(150).status==Status::history_unavailable);
}
