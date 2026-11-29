#include "odom/metric_motion.hpp"
#include "odom/fusion.hpp"
#include <cmath>
#include <stdexcept>
using namespace odom;
void checked(bool b,int line){if(!b)throw std::runtime_error("metric motion contract line "+std::to_string(line));}
#define check(x) checked((x),__LINE__)
Transform tf(double x,double y,double yaw){return {{x,y,0.},{0.,0.,std::sin(yaw/2),std::cos(yaw/2)}};}
struct TF final:ITransformProvider{
    std::optional<Transform> lookup(const FrameId&,const FrameId&,Stamp t)const override{return t==20?tf(.2,-.1,.3):tf(.1,.2,.1);}
};
// Admission fixture only: NOT a numerical joint temporal estimator.
struct Admission final:IEstimatorBackend{
    bool joint;Estimate e;explicit Admission(bool j):joint(j){}
    bool supports(const SourceConfig& c)const override{return c.model==relative_pose_model;}
    std::optional<MeasurementDescriptor> descriptor(const SourceConfig&)const override{return relative_pose_descriptor();}
    TemporalCapabilities temporal_capabilities()const noexcept override{return {false,false,joint};}
    Status update(const ResolvedMeasurement& z)override{
        auto q=normalize_relative_pose(z);if(q.status==Status::ok)e.stamp=z.measurement.stamp;return q.status;
    }
    Status advance(Stamp t)override{e.stamp=t;return Status::ok;}
    Estimate snapshot()const override{return e;}
};
int main(){
    SourceConfig c{"delta",relative_pose_model,"sensor","odom"};c.rigid_mount=false;c.max_interval_ns=30;
    Fusion unsupported("base",std::make_unique<Admission>(false),std::make_shared<TF>());
    check(unsupported.add_source(c)==Status::unsupported);
    Fusion f("base",std::make_unique<Admission>(true),std::make_shared<TF>());
    check(f.add_source(c)==Status::ok);
    MetricMotionSample s;s.source=*f.source("delta");s.stamp=20;s.start_stamp=10;s.sequence=0;s.sensor_frame="sensor";s.reference_frame="odom";
    s.kind=MetricMotionKind::relative_pose;s.metric_scale_known=true;s.rotation_observed=true;s.value={.5,.1,.4};
    s.covariance={.01,0.,0.,0.,.02,0.,0.,0.,.03};s.evidence_ids={{"scan",1,0}};
    auto z=normalize_metric_motion(s,c);check(z.status==Status::ok&&z.observation->start_stamp==10);
    check(z.observation->evidence_ids[0].stream=="scan");
    ResolvedMeasurement m{*z.observation,c,tf(.2,-.1,.3),tf(.1,.2,.1)};
    auto q=normalize_relative_pose(m);check(q.status==Status::ok&&q.pose->start==10&&q.pose->end==20);
    const auto& pose=q.pose->start_base_from_end_base;
    check(std::abs(pose.rotation_xyzw[2]-std::sin(.2/2))<1e-10);
    const double dx=.1+.5*std::cos(.1)-.1*std::sin(.1)-.2*std::cos(.2)-.1*std::sin(.2);
    check(std::abs(pose.translation[0]-dx)<1e-10);
    check(std::abs(q.pose->covariance[2])>1e-4);
    m.start_base_from_sensor.reset();check(normalize_relative_pose(m).status==Status::missing_transform);
    check(f.submit(*z.observation)==Status::ok&&f.snapshot().stamp==20);
    check(f.reset_source("delta")==Status::ok);
    s.source=*f.source("delta");s.stamp=25;s.start_stamp=10;s.evidence_ids[0].sequence=1;
    z=normalize_metric_motion(s,c);check(f.submit(*z.observation)==Status::history_unavailable);
    s.start_stamp=20;z=normalize_metric_motion(s,c);check(f.submit(*z.observation)==Status::ok);
    s.stamp=60;s.start_stamp=20;check(normalize_metric_motion(s,c).status==Status::time_gap);
    SourceConfig camera{"cam","camera_twist_se2","sensor","odom"};
    s.source={"cam",1};s.kind=MetricMotionKind::complete_twist;s.start_stamp.reset();s.rotation_observed=false;
    check(normalize_metric_motion(s,camera).status==Status::invalid_measurement);
    s.rotation_observed=true;s.metric_scale_known=false;check(normalize_metric_motion(s,camera).status==Status::invalid_measurement);
    s.metric_scale_known=true;check(normalize_metric_motion(s,camera).status==Status::ok);
    s.reference_frame="map";check(normalize_metric_motion(s,camera).status==Status::invalid_configuration);
}
