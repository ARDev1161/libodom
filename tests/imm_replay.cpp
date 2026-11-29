#include "odom/backends/imm.hpp"
#include <Eigen/Cholesky>
#include <cmath>
#include <iostream>
#include <stdexcept>
using namespace odom;
void checked(bool b,int line){if(!b)throw std::runtime_error("IMM replay line "+std::to_string(line));}
#define check(x) checked((x),__LINE__)
struct TF final:ITransformProvider{
    std::optional<Transform> lookup(const FrameId&,const FrameId&,Stamp)const override{return Transform{};}
};
constexpr double pi=3.14159265358979323846;
double yaw(const Estimate& e){return 2.*std::atan2(e.odom_from_base.rotation_xyzw[2],e.odom_from_base.rotation_xyzw[3]);}
double prob(const Estimate& e){check(e.motion_modes&&e.motion_modes->modes.size()==2);return e.motion_modes->modes[0].probability;}
void compare(const Estimate& a,const Estimate& b){
    check(a.stamp==b.stamp&&a.local_valid==b.local_valid&&a.trajectory_gap==b.trajectory_gap&&a.prediction_held==b.prediction_held);
    check(std::abs(prob(a)-prob(b))<1e-10&&a.motion_modes->measurement_updated==b.motion_modes->measurement_updated);
    for(int i=0;i<3;++i)check(std::abs(a.odom_from_base.translation[i]-b.odom_from_base.translation[i])<1e-10);
    check(std::abs(std::remainder(yaw(a)-yaw(b),2.*pi))<1e-10);
    for(int i=0;i<6;++i)check(std::abs(a.body_twist[i]-b.body_twist[i])<1e-10);
    check(a.pose_covariance.has_value()==b.pose_covariance.has_value()&&a.twist_covariance&&b.twist_covariance);
    if(a.pose_covariance)for(int i=0;i<36;++i)check(std::abs((*a.pose_covariance)[i]-(*b.pose_covariance)[i])<1e-10);
    for(int i=0;i<36;++i)check(std::abs((*a.twist_covariance)[i]-(*b.twist_covariance)[i])<1e-10);
}
std::unique_ptr<IEstimatorBackend> make(ImmOptions o,PlanarOptions p,PlanarModelRegistry m=default_planar_models()){
    BackendRegistry r;check(register_boxplus_imm(r,o,p,std::move(m))==Status::ok);
    auto b=r.create("imm.boxplus");check(bool(b));return b;
}
double likelihood(const InnovationQuery& q){
    check(q.status==Status::ok&&q.statistics);
    auto& s=*q.statistics;auto n=Eigen::Index(s.dimension);
    using Row=Eigen::Matrix<double,Eigen::Dynamic,Eigen::Dynamic,Eigen::RowMajor>;
    Eigen::MatrixXd S=Eigen::Map<const Row>(s.covariance.data(),n,n);
    Eigen::LLT<Eigen::MatrixXd> llt(S);check(llt.info()==Eigen::Success);
    return std::exp(-.5*s.nis)/llt.matrixL().toDenseMatrix().diagonal().prod();
}
void check_mixture(const Estimate& mixed,const Estimate& a,const Estimate& b,double wa){
    check(std::abs(prob(mixed)-wa)<1e-9);
    const double wb=1.-wa;
    for(int i:{0,1,5})check(std::abs(mixed.body_twist[i]-(wa*a.body_twist[i]+wb*b.body_twist[i]))<1e-9);
    for(int i:{0,1,5})for(int j:{0,1,5}){
        double expected=wa*((*a.twist_covariance)[i*6+j]+(a.body_twist[i]-mixed.body_twist[i])*(a.body_twist[j]-mixed.body_twist[j]))+
                        wb*((*b.twist_covariance)[i*6+j]+(b.body_twist[i]-mixed.body_twist[i])*(b.body_twist[j]-mixed.body_twist[j]));
        check(std::abs((*mixed.twist_covariance)[i*6+j]-expected)<1e-9);
    }
}
int main(){
    ImmOptions o;o.initial_probability_0=.8;o.rate_01=.4;o.rate_10=.2;
    AckermannMotionOptions geometry;geometry.wheelbase_m=.8;geometry.max_steer_rad=.5;geometry.lateral_relaxation_s=.1;
    geometry.noise={.1,.1,.1};
    o.modes[0]={"omni",ImmMotionKind::omnidirectional,{.1,.1,.1},{}};
    o.modes[1]={"ackermann",ImmMotionKind::ackermann,geometry.noise,geometry};
    PlanarOptions p;p.initial_pose_variance=.001;
    auto models=default_planar_models();
    MeasurementDescriptor d{1,1,{},ObservationFrame::sensor,ObservationTime::instantaneous,{ObservationComponent::velocity_y},planar_state_layout};
    models.emplace("conditional_test",PlanarModel{d,[](const ResolvedMeasurement&,const PlanarState& x)->std::optional<ObservationPrediction>{
        if(x(4)<.4)return {};
        Eigen::MatrixXd H=Eigen::MatrixXd::Zero(1,6);H(0,4)=1.;
        return ObservationPrediction{Eigen::VectorXd::Constant(1,x(4)),H};
    },{}});
    auto mixed=make(o,p,models);
    PlanarEstimator a(make_mherb_ekf(),p,default_planar_models(),make_omnidirectional_model(o.modes[0].noise)),
        b(make_mherb_ekf(),p,default_planar_models(),make_ackermann_model(geometry));
    SourceConfig cfg{"w","wheel_planar_twist","base","odom"};
    ResolvedMeasurement m{{{"w",1},0,{},0,{1.,.5,0.},{.001,0.,0.,0.,.001,0.,0.,0.,.001}},cfg,{}};
    check(mixed->update(m)==Status::ok&&a.update(m)==Status::ok&&b.update(m)==Status::ok);
    const Stamp t=50000000;
    check(mixed->advance(t)==Status::ok&&a.advance(t)==Status::ok&&b.advance(t)==Status::ok);
    const double prior=1./3.+(.8-1./3.)*std::exp(-.6*.05);
    auto before=mixed->snapshot();
    check_mixture(before,a.snapshot(),b.snapshot(),prior);
    // Between-mode lateral velocity variance is nonzero, included in the output.
    check(std::abs(a.snapshot().body_twist[1]-b.snapshot().body_twist[1])>.1);
    check((*before.twist_covariance)[7]>prior*(*a.snapshot().twist_covariance)[7]+(1.-prior)*(*b.snapshot().twist_covariance)[7]);
    // The nominal mixture and first conditional mode accept this model, but the
    // second conditional mode rejects it. No partial mode update is committed.
    SourceConfig bad_cfg{"conditional","conditional_test","base","odom"};
    ResolvedMeasurement bad{{{"conditional",1},t,{},0,{.6},{.01}},bad_cfg,{}};
    check(before.body_twist[1]>.4&&a.snapshot().body_twist[1]>.4&&b.snapshot().body_twist[1]<.4);
    check(mixed->update(bad)!=Status::ok);compare(before,mixed->snapshot());
    m.measurement.stamp=t;m.measurement.sequence=1;m.measurement.value={1.,.49,0.};
    double wa=prior;
    for(int i=0;i<2;++i){
        auto ref=m;ref.config.report_innovation=true;
        auto ra=a.update_report(ref),rb=b.update_report(ref);
        check(ra.status==Status::ok&&rb.status==Status::ok);
        double pa=wa*likelihood(ra.innovation),pb=(1.-wa)*likelihood(rb.innovation);
        wa=pa/(pa+pb);
        check(mixed->update(m)==Status::ok);
        check_mixture(mixed->snapshot(),a.snapshot(),b.snapshot(),wa);
        ++m.measurement.sequence;
    }
    // End-to-end ordered versus delayed replay across an angular branch cut.
    ImmOptions normal;PlanarOptions opts;opts.initial_pose_variance=.001;opts.coast_timeout=.3;opts.validity_timeout=.2;
    Fusion ordered("base",make(normal,opts),std::make_shared<TF>()),late("base",make(normal,opts),std::make_shared<TF>());
    SourceConfig vel{"v","wheel_planar_twist","base","odom"},head{"h","ahrs_yaw","base","odom"};
    for(auto* f:{&ordered,&late}){
        check(f->configure_sources({vel,head})==Status::ok);
        check(f->configure_temporal({TemporalPolicy::rewind_and_replay,32,0,1000000000})==Status::ok);
    }
    auto velocity=[](Fusion& f,unsigned i){return f.submit({*f.source("v"),Stamp(i)*20000000,{},i,{.4,.03,.9},{.001,0.,0.,0.,.001,0.,0.,0.,.001}});};
    auto heading=[](Fusion& f,unsigned i){
        const Stamp t=Stamp(i)*20000000+10000000;
        return f.submit({*f.source("h"),t,{},i,{std::remainder(.9*double(t)*1e-9,2.*pi)},{.001}});
    };
    for(unsigned i=0;i<=200;++i){
        check(velocity(ordered,i)==Status::ok&&heading(ordered,i)==Status::ok);
        if(i!=100)check(velocity(late,i)==Status::ok);
        check(heading(late,i)==Status::ok);
        if(i==102)check(velocity(late,100)==Status::ok);
    }
    auto e=late.snapshot();compare(ordered.snapshot(),e);
    check(e.local_valid&&std::abs(std::remainder(yaw(e)-.9*double(e.stamp)*1e-9,2.*pi))<.02);
    auto forecast=late.predict_at(e.stamp+50000000);
    check(forecast.status==Status::ok&&forecast.estimate&&!forecast.estimate->motion_modes->measurement_updated);
    compare(e,late.snapshot());
    check(late.advance(e.stamp+50000000)==Status::ok);compare(*forecast.estimate,late.snapshot());
    check(late.advance(e.stamp+500000000)==Status::ok&&late.snapshot().trajectory_gap&&!late.snapshot().motion_modes);
    check(late.reset_timeline(ResetMode::reset_local_origin)==Status::ok&&!late.snapshot().motion_modes);
    std::cout<<"IMM_REPLAY mixture_covariance=ok same_stamp=ok failed_conditional_rollback=ok delayed=ok yaw_wrap=ok gap_reset=ok\n";
}
