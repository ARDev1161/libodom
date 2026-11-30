#include "odom/inertial_gaussian.hpp"
#include <Eigen/Geometry>
#include <Eigen/Cholesky>
#include <cmath>
#include <stdexcept>
using namespace odom;
void check(bool b){if(!b)throw std::runtime_error("inertial correction contract");}
std::vector<double> cov(int n){std::vector<double> a(n*n,0);for(int i=0;i<n;++i)a[i*n+i]=.001;return a;}
int main(){
    InertialPosterior p;
    Eigen::Quaterniond rot(Eigen::AngleAxisd(.3,Eigen::Vector3d(1,2,3).normalized()));
    Eigen::Map<Eigen::Vector4d>(p.mean.reference_from_base.rotation_xyzw.data())=rot.coeffs();
    p.mean.reference_from_base.translation={.4,-.2,.3};
    p.mean.reference_velocity<<.5,.1,.2;
    const Eigen::Quaterniond zrot=rot*Eigen::Quaterniond(Eigen::AngleAxisd(.1,Eigen::Vector3d::UnitY()));
    const InertialObservation zs[]={
        {0,InertialObservationKind::reference_position,{.6,-.1,.3},cov(3)},
        {0,InertialObservationKind::reference_velocity,{.7,.1,.2},cov(3)},
        {0,InertialObservationKind::body_attitude,{zrot.x(),zrot.y(),zrot.z(),zrot.w()},cov(3)},
        {0,InertialObservationKind::reference_pose,{.6,-.1,.3,zrot.x(),zrot.y(),zrot.z(),zrot.w()},cov(6)}};
    constexpr double eps=1e-6;
    for(const auto& z:zs){
        auto o=linearize_inertial_observation(p,z);check(o.status==Status::ok);
        for(int i=0;i<15;++i){
            InertialError d=InertialError::Zero();d[i]=eps;
            auto a=p,b=p;a.mean=*inertial_boxplus(p.mean,d).state;b.mean=*inertial_boxplus(p.mean,-d).state;
            auto x=linearize_inertial_observation(a,z),y=linearize_inertial_observation(b,z);
            check(x.status==Status::ok&&y.status==Status::ok);
            check(((y.observation->residual-x.observation->residual)/(2*eps)-o.observation->jacobian.col(i)).norm()<1e-6);
        }
        auto c=correct_inertial_gaussian(p,z);check(c.status==Status::ok&&c.nis);
        auto post=linearize_inertial_observation(*c.posterior,z);
        check(post.status==Status::ok&&post.observation->residual.norm()<o.observation->residual.norm());
        check(Eigen::LLT<InertialCovariance>(c.posterior->covariance).info()==Eigen::Success);
        check(correct_inertial_gaussian(p,z,{1e-8,.5}).status==Status::outlier);
    }
    // Calibrated nonzero lever arm and non-aligned sensor axes.
    Transform mount;mount.translation={.3,-.2,.1};
    Eigen::Quaterniond mq(Eigen::AngleAxisd(.4,Eigen::Vector3d::UnitX()));
    Eigen::Map<Eigen::Vector4d>(mount.rotation_xyzw.data())=mq.coeffs();
    const Eigen::Vector3d sp=Eigen::Map<const Eigen::Vector3d>(p.mean.reference_from_base.translation.data())+rot*Eigen::Vector3d(.3,-.2,.1);
    const Eigen::Quaterniond sq=rot*mq;
    auto position=zs[0];position.base_from_sensor=mount;position.value={sp.x(),sp.y(),sp.z()};
    auto attitude=zs[2];attitude.base_from_sensor=mount;attitude.value={sq.x(),sq.y(),sq.z(),sq.w()};
    auto pose=zs[3];pose.base_from_sensor=mount;pose.value={sp.x(),sp.y(),sp.z(),sq.x(),sq.y(),sq.z(),sq.w()};
    for(auto z:{position,attitude,pose}){
        auto zero=linearize_inertial_observation(p,z);check(zero.status==Status::ok&&zero.observation->residual.norm()<1e-10);
        if(z.kind!=InertialObservationKind::body_attitude)z.value[0]+=.08;
        else{const Eigen::Quaterniond q=sq*Eigen::Quaterniond(Eigen::AngleAxisd(.08,Eigen::Vector3d::UnitY()));z.value={q.x(),q.y(),q.z(),q.w()};}
        const auto o=linearize_inertial_observation(p,z);check(o.status==Status::ok);
        for(int i=0;i<15;++i){
            InertialError d=InertialError::Zero();d[i]=eps;auto a=p,b=p;
            a.mean=*inertial_boxplus(p.mean,d).state;b.mean=*inertial_boxplus(p.mean,-d).state;
            const auto x=linearize_inertial_observation(a,z),y=linearize_inertial_observation(b,z);
            check(x.status==Status::ok&&y.status==Status::ok);
            check(((y.observation->residual-x.observation->residual)/(2*eps)-o.observation->jacobian.col(i)).norm()<1e-6);
        }
        check(correct_inertial_gaussian(p,z).status==Status::ok);
    }
    auto velocity=zs[1];velocity.base_from_sensor=mount;check(linearize_inertial_observation(p,velocity).status==Status::unsupported);
    velocity.base_from_sensor.translation={0,0,0};check(linearize_inertial_observation(p,velocity).status==Status::ok);
    InertialError d;d<<.1,.2,-.1,.2,.1,.3,.2,.1,.2,.1,.2,.1,.2,.1,.1;
    auto mean=inertial_boxplus(p.mean,d);auto G=inertial_reset_jacobian(d);
    check(mean.status==Status::ok&&G.status==Status::ok);
    for(int i=0;i<15;++i){
        InertialError e=InertialError::Zero();e[i]=eps;
        auto a=inertial_boxplus(p.mean,d+e),b=inertial_boxplus(p.mean,d-e);
        auto x=inertial_boxminus(*a.state,*mean.state),y=inertial_boxminus(*b.state,*mean.state);
        check(((*x.error-*y.error)/(2*eps)-G.jacobian->col(i)).norm()<1e-6);
    }
    // Bias is corrected via propagated cross-covariance, not a direct bias measurement.
    InertialPosterior state;InertialNoise noise;
    for(int k=0;k<50;++k){
        InertialInterval m{state.stamp,state.stamp+10000000,{.2,0,9.81},{0,0,0}};
        auto q=predict_inertial_combined(state,m,noise);check(q.status==Status::ok);state=q.prediction->posterior;
        // Independently measured stationary velocity and attitude at exact endpoint.
        InertialObservation v{state.stamp,InertialObservationKind::reference_velocity,{0,0,0},cov(3)};
        InertialObservation r{state.stamp,InertialObservationKind::body_attitude,{0,0,0,1},cov(3)};
        auto a=correct_inertial_gaussian(state,v);check(a.status==Status::ok);
        auto b=correct_inertial_gaussian(*a.posterior,r);check(b.status==Status::ok);state=*b.posterior;
    }
    check(state.mean.accelerometer_bias.x()>.05&&state.mean.reference_velocity.norm()<.03);
    auto z=zs[0];z.stamp=1;check(correct_inertial_gaussian(p,z).status==Status::history_unavailable);
    z.stamp=0;z.covariance[0]=-1;check(correct_inertial_gaussian(p,z).status==Status::invalid_measurement);
}
