#include "odom/backends/mherb.hpp"
#include <stdexcept>
#include <cmath>
using namespace odom;
void check(bool b){if(!b)throw std::runtime_error("backend registry test failure");}
struct IdentityTf final:ITransformProvider{
    std::optional<Transform> lookup(const FrameId&,const FrameId&,Stamp)const override{return Transform{};}
};
void switch_test(){
    auto estimator=std::make_unique<PlanarEstimator>(make_mherb_ekf());
    auto* live=estimator.get();
    Fusion f("base",std::move(estimator),std::make_shared<IdentityTf>());
    SourceConfig cfg{"gyro","gyro_z","base","odom"};
    check(f.configure_sources({cfg})==Status::ok);
    check(f.configure_temporal({TemporalPolicy::rewind_and_replay,64,0,1000000000})==Status::ok);
    auto h=*f.source("gyro");
    check(f.submit({h,0,{},0,{.2},{.001}})==Status::ok);
    check(f.submit({h,20000000,{},1,{.2},{.001}})==Status::ok);
    auto before=live->gaussian_posterior();check(bool(before));
    auto cp=live->checkpoint();auto snapshot=f.snapshot();
    auto revision=f.config_revision();
    check(f.switch_planar_filter(nullptr)==Status::invalid_configuration);
    check(live->restore(*cp)==Status::ok);
    check(f.switch_planar_filter(make_mherb_ukf())==Status::ok);
    auto after=live->gaussian_posterior();check(bool(after));
    check(before->mean==after->mean&&before->covariance==after->covariance);
    check(before->stamp==after->stamp&&before->timeline_epoch==after->timeline_epoch);
    check(before->reference_frame==after->reference_frame&&before->layout==after->layout);
    check(live->restore(*cp)==Status::invalid_configuration);
    check(f.config_revision()==revision&&f.source("gyro")->generation==h.generation);
    check(f.snapshot().odom_from_base.translation==snapshot.odom_from_base.translation);
    check(f.replay_history_size()==0);
    check(f.submit({h,40000000,{},2,{.2},{.001}})==Status::ok);
    check(f.switch_planar_filter(make_mherb_ekf())==Status::ok);
    check(f.submit({h,60000000,{},3,{.2},{.001}})==Status::ok);
    PlanarOptions broad;broad.initial_pose_variance=2.;
    PlanarEstimator wide(make_mherb_ekf(),broad);
    auto original=wide.gaussian_posterior();check(bool(original));
    check(wide.switch_filter(make_mherb_ukf())==Status::numerical_failure);
    check(wide.gaussian_posterior()->covariance==original->covariance);
    check(std::string(wide.filter_name())=="mherb_ekf");
}
int main(){
    switch_test();
    BackendRegistry r;
    check(register_mherb_ekf(r)==Status::ok);
    check(register_mherb_ukf(r)==Status::ok);
    check(register_mherb_ukf(r)==Status::invalid_configuration);
    check(r.available().size()==2&&!r.create("missing"));
    for(const auto& b:r.available()){
        check(!b.requires_core_imu&&b.capabilities&&b.capabilities->required_model_groups.empty());
        BackendRequirements req;req.state_layout=planar_state_layout;req.measurement_models={"camera_twist_se2","anchor_range"};
        req.outputs={BackendOutput::forecast,BackendOutput::pose_covariance};req.temporal=TemporalPolicy::rewind_and_replay;
        req.innovation_statistics=true;req.adaptive_noise=true;
        check(bool(r.create(b.id,req)));req.joint_intervals=true;check(!r.create(b.id,req));req.joint_intervals=false;
        req.measurement_models.push_back("relative_pose_se2");check(!r.create(b.id,req));
        auto f=r.create(b.id),other=r.create(b.id);check(f&&other&&f.get()!=other.get());
        SourceConfig cfg{"gyro","gyro_z","base","odom"};
        check(f->supports(cfg));
        ResolvedMeasurement m{{{"gyro",1},0,{},0,{1.},{.01}},cfg,{},{}};
        check(f->update(m)==Status::ok);
        m.measurement.value={2.};m.measurement.sequence=1;
        check(f->update(m)==Status::ok);
        check(std::abs(f->snapshot().body_twist[5]-1.5)<.002);
        check(!other->snapshot().local_valid);
        // Heading innovation crosses the +/-pi boundary while covariance is local.
        auto filter=b.id=="mherb.ukf"?make_mherb_ukf():make_mherb_ekf();
        PlanarState x=PlanarState::Zero();x(2)=3.13;
        PlanarCovariance p=PlanarCovariance::Identity()*.01;
        ObservationFunction obs=[](const PlanarState& x){
            LinearizedObservation o; o.residual=Eigen::VectorXd::Constant(1,std::remainder(-3.13-x(2),2.*std::acos(-1.)));
            o.jacobian=Eigen::MatrixXd::Zero(1,6);o.jacobian(0,2)=1.;o.periodic_rows={0};return std::optional<LinearizedObservation>(o);
        };
        check(filter->correct(x,p,obs,Eigen::MatrixXd::Constant(1,1,.001))==Status::ok);
        check(x(2)>3.13&&x(2)<3.17&&p(2,2)<.01);
    }
}
