#include "odom/backends/mherb.hpp"
#include <cmath>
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
    check(registry.available().size()==4);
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
int main(){
    measurement_policy_scenario();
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
    check(f.advance(9000000000LL)==Status::time_gap);
    check(f.snapshot().stamp==2000000000LL);
}
