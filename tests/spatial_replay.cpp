#include "odom/backends/spatial.hpp"
#include <Eigen/Geometry>
#include <chrono>
#include <cmath>
#include <iostream>
#include <stdexcept>
#if defined(__linux__)
#include <sys/resource.h>
#endif
using namespace odom;
void check(bool v){if(!v)throw std::runtime_error("spatial 6DoF replay");}
struct TF final:ITransformProvider{
    std::optional<Transform> lookup(const FrameId&,const FrameId&,Stamp)const override{return Transform{};}
};
int main(){
    constexpr Stamp dt_ns=50000000;
    constexpr double dt=.05;
    const Eigen::Vector3d v(.4,.1,.2),w(.2,-.3,.4);
    const double speed=w.norm();
    const Eigen::Vector3d axis=w/speed;
    // Independent analytic screw trajectory, not the backend transition:
    // integrate R(t) v using Rodrigues' formula.
    auto truth=[&](double t){
        const double a=speed*t;
        return Eigen::Vector3d(t*axis*axis.dot(v)+std::sin(a)/speed*(v-axis*axis.dot(v))+
            (1-std::cos(a))/speed*axis.cross(v));
    };
    SpatialEstimatorOptions opts;opts.freshness_ns=200000000;opts.coast_ns=500000000;
    Fusion f("base",make_spatial_gaussian_backend(opts),std::make_shared<TF>());
    SourceConfig twist{"twist","spatial_twist_se3","base","odom"};
    SourceConfig gyro{"gyro","spatial_gyro_xyz","base","odom"};
    check(f.configure_sources({twist,gyro})==Status::ok);
    Measurement m;m.source=*f.source("twist");m.value={v.x(),v.y(),v.z(),w.x(),w.y(),w.z()};
    m.covariance.assign(36,0);for(int i=0;i<6;++i)m.covariance[7*i]=.0001;
    Measurement g;g.source=*f.source("gyro");g.value={w.x(),w.y(),w.z()};
    g.covariance={.0001,0,0,0,.0001,0,0,0,.0001};
    double worst_pos=0,worst_angle=0;
    const auto start=std::chrono::steady_clock::now();
    for(int k=0;k<=200;++k){
        m.stamp=g.stamp=k*dt_ns;m.sequence=g.sequence=k+1;
        check(f.submit(m)==Status::ok);
        check(f.submit(g)==Status::ok);
        auto e=f.snapshot();check(e.local_valid&&e.pose_covariance&&e.twist_covariance);
        const Eigen::Vector3d p=Eigen::Map<const Eigen::Vector3d>(e.odom_from_base.translation.data());
        const auto& q=e.odom_from_base.rotation_xyzw;
        const Eigen::Quaterniond est(q[3],q[0],q[1],q[2]),ref(Eigen::AngleAxisd(speed*k*dt,axis));
        worst_pos=std::max(worst_pos,(p-truth(k*dt)).norm());
        worst_angle=std::max(worst_angle,est.angularDistance(ref));
    }
    const double ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count();
    check(worst_pos<.002&&worst_angle<.002);
    // Gyro alone must not extend the full-twist freshness or coast deadline.
    for(int k=201;k<=211;++k){g.stamp=k*dt_ns;g.sequence=k+1;check(f.submit(g)==Status::ok);}
    const auto gap=f.snapshot();
    check(gap.trajectory_gap&&!gap.local_valid&&!gap.pose_covariance);
    m.stamp=gap.stamp;m.sequence=202;check(f.submit(m)==Status::ok&&!f.snapshot().local_valid);
    check(f.reset_timeline(ResetMode::reset_local_origin)==Status::ok);
    m.source=*f.source("twist");m.stamp=0;m.sequence=1;check(f.submit(m)==Status::ok&&f.snapshot().local_valid);
    long rss=-1;
#if defined(__linux__)
    rusage r{};if(getrusage(RUSAGE_SELF,&r)==0)rss=r.ru_maxrss;
#endif
    std::cout<<"SPATIAL_REPLAY groups=201 simulated_s=10 max_position_error_m="<<worst_pos
        <<" max_rotation_error_rad="<<worst_angle<<" replay_wall_ms="<<ms<<" peak_rss_kib="<<rss<<"\n";
}
