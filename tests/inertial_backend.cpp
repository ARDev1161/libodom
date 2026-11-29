#include "odom/backends/inertial.hpp"
#include <stdexcept>
#include <Eigen/Geometry>
using namespace odom;
#define check(v) do{if(!(v))throw std::runtime_error("inertial backend line "+std::to_string(__LINE__)+": " #v);}while(false)
struct TF final:ITransformProvider{
    std::optional<Transform> lookup(const FrameId&,const FrameId& child,Stamp stamp)const override{
        Transform t;if(child=="offset")t.translation[0]=1;
        if(child=="rotated"){t.rotation_xyzw={0,0,std::sqrt(.5),std::sqrt(.5)};}
        if(child=="moving_axes"&&stamp>0)t.rotation_xyzw={0,0,std::sqrt(.5),std::sqrt(.5)};
        return t;
    }
};
SourceConfig source(const char* id,const char* model,const char* physical){
    SourceConfig c{id,model,"base","odom"};auto p=std::make_shared<SourceProvenance>();p->complete=true;p->physical_sources={physical};c.provenance=p;return c;
}
int main(){
    InertialBackendOptions o;o.session.core_imu_stream="imu";o.session.independent_correction_streams={"vel","att","position"};
    BackendRegistry r;check(register_inertial_backend(r,o)==Status::ok);
    BackendRequirements req;req.process_intervals=true;check(bool(r.create("inertial.gtsam_combined",req)));
    req.joint_intervals=true;check(!r.create("inertial.gtsam_combined",req));
    Fusion f("base",r.create("inertial.gtsam_combined"),std::make_shared<TF>());
    auto imu=source("imu","inertial_imu_interval","imu-physical");
    auto vel=source("vel","inertial_velocity","wheel-physical");vel.report_innovation=true;
    auto att=source("att","inertial_attitude","imu-physical");
    check(f.configure_sources({vel})==Status::unsupported);
    check(f.configure_sources({imu,vel,att})==Status::correlated_evidence);
    auto pos=source("position","inertial_position","gnss-physical");pos.sensor_frame="offset";
    check(f.configure_sources({imu,vel,pos})==Status::ok);
    check(f.configure_temporal({TemporalPolicy::reorder})==Status::unsupported);
    check(!f.snapshot().local_valid);
    Measurement m;m.source=*f.source("imu");m.stamp=10000000;m.start_stamp=0;m.sequence=1;
    m.value={0,0,9.81,0,0,0};m.covariance.assign(36,0);
    for(int i=0;i<6;++i)m.covariance[i*7]=i<3?.01:.0001;
    m.evidence_ids={{"imu",1,1}};
    check(f.submit(m)==Status::ok&&f.snapshot().local_valid);
    check(f.snapshot().inertial_status->imu_fresh&&f.snapshot().pose_covariance&&!f.snapshot().twist_covariance);
    check(f.advance(20000000)==Status::pending_measurements&&f.snapshot().stamp==10000000);
    Measurement z;z.source=*f.source("vel");z.stamp=m.stamp;z.sequence=1;z.value={0,0,0};z.covariance={.01,0,0,0,.01,0,0,0,.01};
    z.evidence_ids={{"vel",1,1},{"imu",1,100}};check(f.submit(z)==Status::correlated_evidence);
    z.evidence_ids.pop_back();check(f.submit(z)==Status::ok);
    Measurement pz=z;pz.source=*f.source("position");pz.value={1,0,0};pz.evidence_ids={{"position",1,1}};
    check(f.submit(pz)==Status::ok);check(std::abs(f.snapshot().odom_from_base.translation[0])<1e-8);
    m.start_stamp=m.stamp;m.stamp+=10000000;m.sequence=2;m.evidence_ids={{"imu",1,2}};
    check(f.submit(m)==Status::ok);
    check(f.advance(200000000)==Status::ok&&!f.snapshot().local_valid&&f.snapshot().trajectory_gap&&f.snapshot().stamp==20000000);
    check(!f.snapshot().pose_covariance);
    check(f.reset_timeline(ResetMode::preserve_local_pose)==Status::unsupported);
    check(f.reset_timeline(ResetMode::reset_local_origin)==Status::ok);
    m.source=*f.source("imu");m.start_stamp=0;m.stamp=10000000;m.sequence=1;m.evidence_ids={{"imu",2,1}};
    check(f.submit(m)==Status::ok&&f.snapshot().local_valid);
    check(f.reset_source("imu")==Status::ok&&!f.snapshot().local_valid&&f.snapshot().trajectory_gap);
    // A rotated co-located sensor has anisotropic density in its own axes.
    o.session.noise.accelerometer.diagonal()<<.01,.02,.03;
    o.session.noise.gyro.diagonal()<<.0001,.0002,.0003;
    Fusion rotated("base",make_inertial_backend(o),std::make_shared<TF>());
    imu.sensor_frame="rotated";check(rotated.configure_sources({imu})==Status::ok);
    m.source=*rotated.source("imu");m.evidence_ids={{"imu",1,1}};m.value={0,-1,9.81,0,0,0};
    m.covariance.assign(36,0);
    const double densities[]={.02,.01,.03,.0002,.0001,.0003};
    for(int i=0;i<6;++i)m.covariance[7*i]=densities[i];
    auto bad=m;bad.covariance[0]=.01;check(rotated.submit(bad)==Status::invalid_measurement);
    check(rotated.submit(m)==Status::ok);
    const auto rs=rotated.snapshot();check(rs.local_valid&&std::abs(rs.inertial_status->reference_velocity[0]-.01)<1e-9);
    check(std::abs(rs.inertial_status->reference_velocity[1])<1e-9);
    Fusion moving("base",make_inertial_backend(o),std::make_shared<TF>());
    imu.sensor_frame="moving_axes";check(moving.configure_sources({imu})==Status::ok);
    m.source=*moving.source("imu");check(moving.submit(m)==Status::unsupported&&!moving.snapshot().local_valid);
    Fusion offset("base",make_inertial_backend(o),std::make_shared<TF>());
    imu.sensor_frame="offset";check(offset.configure_sources({imu})==Status::ok);
    m.source=*offset.source("imu");check(offset.submit(m)==Status::unsupported&&!offset.snapshot().local_valid);
}
