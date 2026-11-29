#include "odom/backends/mherb.hpp"
#include "odom/metric_motion.hpp"
#include <cmath>
#include <Eigen/Cholesky>
#include <stdexcept>
using namespace odom;
void check(bool b){if(!b)throw std::runtime_error("planar scenario failure");}
struct TF final:ITransformProvider{
    std::optional<Transform> lookup(const FrameId& p,const FrameId& c,Stamp)const override{
        if(p!="base")return std::nullopt;
        Transform t;if(c=="left")t.translation[1]=.2;else if(c=="right")t.translation[1]=-.2;
        else if(c!="base")return std::nullopt;return t;
    }
};
// Test-only model deliberately uses double elapsed time to demonstrate injection.
struct ScaledMotion final:IMotionModel{
    std::unique_ptr<const IMotionModel> delegate=make_constant_body_velocity_model();
    MotionPrediction transition(const PlanarState& x,double dt)const override{return delegate->transition(x,2.*dt);}
    PlanarCovariance process_noise(const PlanarState& x,double dt)const override{return delegate->process_noise(x,2.*dt);}
};
struct WrongLayout final:IMotionModel{
    const char* state_layout()const noexcept override{return "other6";}
    MotionPrediction transition(const PlanarState& x,double)const override{return {x,PlanarCovariance::Identity()};}
    PlanarCovariance process_noise(const PlanarState&,double)const override{return PlanarCovariance::Zero();}
};
void custom_motion_scenario(){
#ifdef TEST_UKF
    auto filter=make_mherb_ukf();
#else
    auto filter=make_mherb_ekf();
#endif
    auto registry=default_motion_models();
    check(bool(registry.create("planar.constant_body_velocity")));
    check(registry.add({"custom.scaled",planar_state_layout},[]{return std::make_unique<ScaledMotion>();})==Status::ok);
    check(registry.add({"wrong","other6"},[]{return std::make_unique<WrongLayout>();})==Status::ok);
    check(registry.add({"misdeclared",planar_state_layout},[]{return std::make_unique<WrongLayout>();})==Status::ok);
    check(!registry.create("wrong")&&!registry.create("misdeclared")&&!registry.create("unknown"));
    check(registry.available().size()==5);
    check(bool(registry.create("planar.omnidirectional"))&&!registry.create("planar.ackermann"));
    bool rejected=false;
    try{
#ifdef TEST_UKF
        PlanarEstimator invalid(make_mherb_ukf(),{},default_planar_models(),std::make_unique<WrongLayout>());
#else
        PlanarEstimator invalid(make_mherb_ekf(),{},default_planar_models(),std::make_unique<WrongLayout>());
#endif
    }catch(const std::invalid_argument&){rejected=true;}
    check(rejected);
    auto selected=registry.create("custom.scaled");
    check(bool(selected)); // never pass a failed selection as the default-model sentinel
    PlanarEstimator estimator(std::move(filter),{},default_planar_models(),std::move(selected));
    SourceConfig cfg{"twist","wheel_planar_twist","base","odom"};
    ResolvedMeasurement m{{{"twist",1},0,{},0,{.5,0.,0.},{.0001,0.,0.,0.,.0001,0.,0.,0.,.0001}},cfg,{},{}};
    check(estimator.update(m)==Status::ok);
    check(estimator.advance(100000000LL)==Status::ok);
    auto e=estimator.snapshot();
    check(std::abs(e.odom_from_base.translation[0]-.1)<.001);
    check(std::abs(e.body_twist[0]-.5)<.001);
    // Inject either new motion model without changing sensor contracts.
    AckermannMotionOptions a;a.wheelbase_m=.6;a.rear_axle_distance_m=.3;a.max_steer_rad=.5;
    auto catalog=default_motion_models(.3,.3,a);
    for(const auto* id:{"planar.omnidirectional","planar.ackermann"}){
#ifdef TEST_UKF
        auto numeric=make_mherb_ukf();
#else
        auto numeric=make_mherb_ekf();
#endif
        PlanarEstimator est(std::move(numeric),{},default_planar_models(),catalog.create(id));
        m.measurement.value={1.,.25,.2};m.measurement.stamp=0;
        check(est.update(m)==Status::ok);
        check(est.advance(100000000LL)==Status::ok);
        const auto state=est.snapshot();
        check(state.local_valid&&state.body_twist[1]>.1);
        if(std::string(id)=="planar.ackermann")check(state.body_twist[1]<.25);
        else check(std::abs(state.body_twist[1]-.25)<.001);
    }
}
struct HeightNoise final:IUncertaintyModel{
    double variance;
    explicit HeightNoise(double v):variance(v){}
    std::optional<std::vector<double>> observation_covariance(const ResolvedMeasurement& m)const override{
        if(m.base_from_sensor.translation[2]<0)return std::nullopt;
        return std::vector<double>{variance*(1.+m.base_from_sensor.translation[2])};
    }
};
void measurement_policy_scenario(){
#ifdef TEST_UKF
    auto make=[](){return make_mherb_ukf();};
#else
    auto make=[](){return make_mherb_ekf();};
#endif
    auto models=default_planar_models();
    PlanarModel custom;
    custom.descriptor={2,1,{},ObservationFrame::sensor,ObservationTime::instantaneous,{ObservationComponent::angular_z},planar_state_layout};
    custom.predict=[](const ResolvedMeasurement&,const PlanarState& x){
        ObservationPrediction p;p.value=Eigen::Vector2d(x(5),2*x(5));p.jacobian=Eigen::MatrixXd::Zero(1,6);p.jacobian(0,5)=1.;
        return std::optional<ObservationPrediction>(p);
    };
    custom.residual=[](const Measurement& z,const Eigen::VectorXd& p){
        return std::optional<Eigen::VectorXd>(Eigen::VectorXd::Constant(1,z.value[1]/2-p(1)/2));
    };
    models.emplace("custom",custom);
    Fusion f("base",std::make_unique<PlanarEstimator>(make(),PlanarOptions{},models),std::make_shared<TF>());
    SourceConfig c{"c","custom","base","odom"};
    check(f.add_source(c)==Status::ok);
    auto h=*f.source("c");
    check(f.submit({h,0,{},0,{1.,2.},{.01}})==Status::ok);
    check(f.submit({h,1,{},1,{1.},{.01}})==Status::invalid_measurement);
    check(f.submit({h,1,{},1,{1.,2.},{1.,0.,0.,1.}})==Status::invalid_measurement);
    check(f.snapshot().stamp==0);
    check(std::abs(f.snapshot().body_twist[5]-1.)<.002);
    PlanarEstimator low(make()),high(make());
    SourceConfig gyro{"g","gyro_z","base","odom"};
    ResolvedMeasurement m{{{"g",1},0,{},0,{1.},{.01}},gyro,{},{}};
    m.config.uncertainty=std::make_shared<HeightNoise>(.01);
    check(low.update(m)==Status::ok);
    m.config.uncertainty=std::make_shared<HeightNoise>(10.);
    m.base_from_sensor.translation[2]=1.;
    check(high.update(m)==Status::ok);
    check(low.snapshot().body_twist[5]>high.snapshot().body_twist[5]+.5);
    check((*low.snapshot().twist_covariance)[35]<(*high.snapshot().twist_covariance)[35]);
    m.base_from_sensor.translation[2]=-1.;m.measurement.stamp=1;
    check(high.update(m)==Status::invalid_measurement&&high.snapshot().stamp==0);
}
std::unique_ptr<const IPlanarFilter> selected_filter(){
#ifdef TEST_UKF
    return make_mherb_ukf();
#else
    return make_mherb_ekf();
#endif
}
void lateral_constraint_scenario(){
    Fusion constrained("base",std::make_unique<PlanarEstimator>(selected_filter()),std::make_shared<TF>());
    Fusion free("base",std::make_unique<PlanarEstimator>(selected_filter()),std::make_shared<TF>());
    for(auto* f:{&constrained,&free})
        check(f->add_source({"twist","wheel_planar_twist","base","odom"})==Status::ok);
    check(constrained.add_source({"constraint","nonholonomic_lateral","base","odom"})==Status::ok);
    // Constraint alone does not establish freshness of physical observations.
    check(constrained.submit({*constrained.source("constraint"),0,{},0,{0.},{.01}})==Status::ok);
    check(!constrained.snapshot().local_valid);
    for(auto* f:{&constrained,&free})
        check(f->submit({*f->source("twist"),0,{},0,{.5,.3,0.},{.01,0.,0.,0.,.01,0.,0.,0.,.01}})==Status::ok);
    check(constrained.submit({*constrained.source("constraint"),0,{},1,{0.},{.01}})==Status::ok);
    check(free.snapshot().body_twist[1]>.29);
    check(constrained.snapshot().body_twist[1]>0.05&&constrained.snapshot().body_twist[1]<.2);
    // Disable the assumption: real lateral movement becomes visible again.
    check(constrained.set_enabled("constraint",false)==Status::ok);
    for(int i=1;i<=40;++i)
        check(constrained.submit({*constrained.source("twist"),i*10000000LL,{},static_cast<unsigned>(i),{.5,.3,0.},{.01,0.,0.,0.,.01,0.,0.,0.,.01}})==Status::ok);
    check(constrained.snapshot().body_twist[1]>.28);
    check(constrained.set_enabled("constraint",true)==Status::ok);
    check(constrained.submit({*constrained.source("constraint"),1000000000LL,{},0,{0.},{.01}})==Status::ok);
    check(!constrained.snapshot().local_valid);
}
void nominal_replay(double vx,double vy,double w){
    PlanarEstimator e(selected_filter());
    const double angle=.4,rx=.12,ry=-.23,dt=.02;
    Transform mount;mount.translation={rx,ry,0.};mount.rotation_xyzw={0.,0.,std::sin(angle/2),std::cos(angle/2)};
    SourceConfig twist{"t","wheel_planar_twist","sensor","odom"};
    SourceConfig heading{"h","ahrs_yaw","base","odom"};
    const double sx=std::cos(angle)*(vx-w*ry)+std::sin(angle)*(vy+w*rx);
    const double sy=-std::sin(angle)*(vx-w*ry)+std::cos(angle)*(vy+w*rx);
    for(int i=0;i<=200;++i){
        Stamp stamp=i*20000000LL;
        ResolvedMeasurement a{{{"t",1},stamp,{},static_cast<unsigned>(i),{sx,sy,w},{1e-4,0.,0.,0.,1e-4,0.,0.,0.,1e-4}},twist,mount,{}};
        ResolvedMeasurement b{{{"h",2},stamp,{},static_cast<unsigned>(i),{std::remainder(w*i*dt,2.*std::acos(-1.))},{1e-4}},heading,{},{}};
        check(e.update(a)==Status::ok);check(e.update(b)==Status::ok);
    }
    auto a=e.snapshot();
    const double t=200*dt,theta=w*t;
    const double x=std::abs(w)<1e-9?vx*t:(vx*std::sin(theta)+vy*(std::cos(theta)-1.))/w;
    const double y=std::abs(w)<1e-9?vy*t:(vx*(1.-std::cos(theta))+vy*std::sin(theta))/w;
    check(std::hypot(a.odom_from_base.translation[0]-x,a.odom_from_base.translation[1]-y)<.025);
    const auto& q=a.odom_from_base.rotation_xyzw;
    check(std::abs(std::remainder(2.*std::atan2(q[2],q[3])-theta,2.*std::acos(-1.)))<.005);
    check(std::abs(a.body_twist[0]-vx)<.003&&std::abs(a.body_twist[1]-vy)<.003&&std::abs(a.body_twist[5]-w)<.003);
    check(a.local_valid&&a.pose_covariance&&a.twist_covariance);
    for(const auto& cov:{*a.pose_covariance,*a.twist_covariance}){
        Eigen::Matrix3d p;const int axes[]={0,1,5};
        for(int i=0;i<3;++i)for(int j=0;j<3;++j)p(i,j)=cov[axes[i]*6+axes[j]];
        Eigen::LLT<Eigen::Matrix3d> llt(p);check(p.allFinite()&&p.isApprox(p.transpose(),1e-10)&&llt.info()==Eigen::Success);
    }
}
struct BadProcessNoise final:IMotionModel{
    MotionPrediction transition(const PlanarState& x,double)const override{return {x,PlanarCovariance::Identity()};}
    PlanarCovariance process_noise(const PlanarState&,double)const override{
        PlanarCovariance q=PlanarCovariance::Identity()*.001;q(0,1)=q(1,0)=.01;return q;
    }
};
void conditioning_scenario(){
    PlanarEstimator bad(selected_filter(),{},default_planar_models(),std::make_unique<BadProcessNoise>());
    SourceConfig cfg{"g","gyro_z","base","odom"};
    ResolvedMeasurement m{{{"g",1},0,{},0,{.2},{.01}},cfg,{},{}};
    check(bad.update(m)==Status::ok);
    check(bad.advance(10000000LL)==Status::numerical_failure);
    check(bad.snapshot().stamp==0);
    PlanarEstimator good(selected_filter());
    check(good.update(m)==Status::ok);
    m.measurement.sequence=1;m.measurement.value={.3};check(good.update(m)==Status::ok);
    check(good.advance(10000000LL)==Status::ok);
    check(good.advance(6000000000LL)==Status::ok&&good.snapshot().stamp==6000000000LL);
    check(good.snapshot().prediction_held&&good.snapshot().trajectory_gap);
}
void metric_camera_scenario(){
    Fusion f("base",std::make_unique<PlanarEstimator>(selected_filter()),std::make_shared<TF>());
    check(f.add_source({"delta",relative_pose_model,"base","odom"})==Status::unsupported);
    SourceConfig c{"camera","camera_twist_se2","base","odom"};
    check(f.add_source(c)==Status::ok);
    MetricMotionSample sample;sample.source=*f.source("camera");sample.sensor_frame="base";sample.reference_frame="odom";
    sample.kind=MetricMotionKind::complete_twist;sample.metric_scale_known=true;sample.rotation_observed=true;
    sample.value={.5,0.,.4};sample.covariance={.0001,0.,0.,0.,.0001,0.,0.,0.,.0001};
    for(unsigned i=0;i<=100;++i){sample.stamp=i*10000000LL;sample.sequence=i;
        auto z=normalize_metric_motion(sample,c);check(z.status==Status::ok&&f.submit(*z.observation)==Status::ok);}
    auto e=f.snapshot();check(e.local_valid&&std::abs(e.body_twist[5]-.4)<.001);
    check(std::abs(e.odom_from_base.translation[0]-.5*std::sin(.4)/.4)<.01);
    check(std::abs(e.odom_from_base.translation[1]-.5*(1.-std::cos(.4))/.4)<.01);
    auto v=c;v.id="vio";v.model="vio_twist_se2";
    auto l=c;l.id="lidar";l.model="lidar_twist_se2";
    auto p=std::make_shared<SourceProvenance>();p->complete=true;p->physical_sources={"camera"};v.provenance=p;c.provenance=p;
    check(f.configure_sources({c,v,l})==Status::correlated_evidence);
    check(f.configure_sources({c,l})==Status::ok);
    sample.source=*f.source("lidar");auto z=normalize_metric_motion(sample,l);check(z.status==Status::ok&&f.submit(*z.observation)==Status::ok);
}
int main(){
    metric_camera_scenario();
    measurement_policy_scenario();
    lateral_constraint_scenario();
    nominal_replay(0.,0.,0.);
    nominal_replay(.5,.15,0.);
    nominal_replay(0.,0.,1.);
    nominal_replay(.4,.1,.7);
    conditioning_scenario();
    custom_motion_scenario();
    BackendRegistry registry;
#ifdef TEST_UKF
    check(register_mherb_ukf(registry)==Status::ok);
    auto backend=registry.create("mherb.ukf");
#else
    check(register_mherb_ekf(registry)==Status::ok);
    auto backend=registry.create("mherb.ekf");
#endif
    check(bool(backend));
    Fusion f("base",std::move(backend),std::make_shared<TF>());
    check(f.add_source({"l","flow_xy","left","odom"})==Status::ok);
    check(f.add_source({"r","flow_xy","right","odom"})==Status::ok);
    check(f.add_source({"g","gyro_z","base","odom"})==Status::ok);
    for(int i=0;i<=100;++i){
        Stamp t=i*10000000LL;
        check(f.submit({*f.source("l"),t,{},static_cast<unsigned>(i),{.3,0.},{.0001,0.,0.,.0001}})==Status::ok);
        check(f.submit({*f.source("r"),t,{},static_cast<unsigned>(i),{.7,0.},{.0001,0.,0.,.0001}})==Status::ok);
        check(f.submit({*f.source("g"),t,{},static_cast<unsigned>(i),{1.},{.0001}})==Status::ok);
    }
    auto e=f.snapshot();
    check(e.local_valid&&!e.global_valid);
    check(std::abs(e.body_twist[0]-.5)<.001&&std::abs(e.body_twist[5]-1.)<.001);
    check(std::abs(e.odom_from_base.translation[0]-.5*std::sin(1.))<.005);
    check(std::abs(e.odom_from_base.translation[1]-.5*(1.-std::cos(1.)))<.005);
    check(e.twist_covariance&&(*e.twist_covariance)[0]>0.);
    check(f.advance(2000000000LL)==Status::ok&&!f.snapshot().local_valid);
    check(f.advance(9000000000LL)==Status::ok);
    check(f.snapshot().stamp==9000000000LL&&f.snapshot().trajectory_gap&&!f.snapshot().local_valid);
}
