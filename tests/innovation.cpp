#include "odom/backends/mherb.hpp"
#include <cmath>
#include <stdexcept>
using namespace odom;
void check(bool b){if(!b)throw std::runtime_error("innovation/gate regression");}
std::unique_ptr<const IPlanarFilter> filter(){
#ifdef TEST_UKF
    return make_mherb_ukf();
#else
    return make_mherb_ekf();
#endif
}
struct TF final:ITransformProvider{
    std::optional<Transform> lookup(const FrameId&,const FrameId&,Stamp)const override{return Transform{};}
};
int main(){
    auto f=filter();
    PlanarState x=PlanarState::Zero();x(3)=2.;
    PlanarCovariance p=PlanarCovariance::Identity()*.1;
    ObservationFunction nonlinear=[](const PlanarState& q){
        LinearizedObservation o;o.residual=Eigen::VectorXd::Constant(1,5.-q(3)*q(3));
        o.jacobian=Eigen::MatrixXd::Zero(1,6);o.jacobian(0,3)=2.*q(3);return std::optional<LinearizedObservation>(o);
    };
    auto result=f->innovation(x,p,nonlinear,Eigen::MatrixXd::Constant(1,1,.2));
    check(result.status==Status::ok&&result.statistics&&result.statistics->dimension==1);
#ifdef TEST_UKF
    check(result.statistics->kind==InnovationKind::unscented_local_chart);
    check(std::abs(result.statistics->residual[0]-.9)<1e-10);
#else
    check(result.statistics->kind==InnovationKind::linearized_gaussian);
    check(std::abs(result.statistics->residual[0]-1.)<1e-10);
    check(std::abs(result.statistics->nis-1./1.8)<1e-10);
#endif
    Fusion fusion("base",std::make_unique<PlanarEstimator>(std::move(f)),std::make_shared<TF>());
    SourceConfig cfg{"g","gyro_z","base","odom"};cfg.report_innovation=true;cfg.innovation_gate_nis=9.;
    check(fusion.add_source(cfg)==Status::ok);
    auto h=*fusion.source("g");
    check(fusion.submit({h,0,{},0,{.2},{.01}})==Status::ok);
    auto a=fusion.snapshot();
    auto d=fusion.diagnostics()[0];check(d.last_innovation.statistics&&d.last_innovation_sequence==0);
    check(fusion.submit({h,10000000LL,{},1,{100.},{.01}})==Status::outlier);
    auto b=fusion.snapshot();check(b.stamp==a.stamp&&b.body_twist==a.body_twist&&b.pose_covariance==a.pose_covariance);
    d=fusion.diagnostics()[0];check(d.innovation_rejections==1&&d.last_innovation.statistics->nis>9.&&d.last_innovation_sequence==1&&d.health_reason==HealthReason::innovation_gate);
    check(fusion.submit({h,10000000LL,{},1,{.2},{.01}})==Status::ok);
    check(fusion.configure_temporal({TemporalPolicy::rewind_and_replay,8,0,1000000000LL})==Status::ok);
    check(fusion.submit({h,30000000LL,{},3,{.2},{.01}})==Status::ok);
    auto before=fusion.snapshot();
    check(fusion.submit({h,20000000LL,{},2,{100.},{.01}})==Status::outlier);
    check(fusion.snapshot().stamp==before.stamp&&fusion.snapshot().body_twist==before.body_twist);
    check(fusion.submit({h,20000000LL,{},2,{.2},{.01}})==Status::ok);
    check(fusion.diagnostics()[0].last_innovation_stamp==20000000LL);
    cfg.innovation_gate_nis.reset();cfg.report_innovation=false;
    check(fusion.configure_sources({cfg})==Status::ok);
    check(fusion.submit({*fusion.source("g"),40000000LL,{},0,{100.},{.01}})==Status::ok);
    check(!fusion.diagnostics()[0].last_innovation.statistics);
}
