#include "odom/spatial_gaussian.hpp"
#include <Eigen/Cholesky>
#include <cmath>
#include <stdexcept>
using namespace odom;
void check(bool b){if(!b)throw std::runtime_error("spatial Gaussian primitive");}
int main(){
    SpatialGaussianPosterior p;
    SpatialError delta;delta<<.2,-.1,.05,.1,.2,-.1,.2,-.3,.1,.1,.05,.2;
    auto retracted=spatial_boxplus(p.mean,delta);
    auto g=spatial_reset_jacobian(delta);
    check(retracted.status==Status::ok&&g.status==Status::ok);
    constexpr double eps=1e-6;
    for(int i=0;i<12;++i){
        SpatialError d=SpatialError::Zero();d[i]=eps;
        auto a=spatial_boxplus(p.mean,delta+d),b=spatial_boxplus(p.mean,delta-d);
        auto x=spatial_boxminus(*a.state,*retracted.state),y=spatial_boxminus(*b.state,*retracted.state);
        check(x.status==Status::ok&&y.status==Status::ok);
        check(((*x.error-*y.error)/(2*eps)-g.jacobian->col(i)).norm()<2e-7);
    }
    auto advance=predict_spatial_gaussian(p,.2);
    check(advance.status==Status::ok);
    auto motion=predict_spatial_constant_twist(p.mean,.2);
    check(advance.posterior->covariance.isApprox(motion.prediction->jacobian*p.covariance*
        motion.prediction->jacobian.transpose()+motion.prediction->process_covariance,1e-12));
    ResolvedMeasurement z;z.config.id="metric";z.config.model="spatial_twist_se3";
    z.config.reference_frame="odom";z.config.sensor_frame="base";z.measurement.source={"metric",1};
    z.measurement.value={1,.2,.3,.1,.2,.3};z.measurement.covariance.assign(36,0);
    for(int i=0;i<6;++i)z.measurement.covariance[7*i]=.01;
    auto o=linearize_spatial_observation(advance.posterior->mean,"odom",z);
    check(o.status==Status::ok);
    auto rejected=correct_spatial_gaussian(*advance.posterior,*o.observation,{.001,.5});
    check(rejected.status==Status::outlier&&!rejected.posterior&&rejected.nis);
    auto corrected=correct_spatial_gaussian(*advance.posterior,*o.observation);
    check(corrected.status==Status::ok&&corrected.nis);
    check(std::abs(corrected.posterior->mean.body_twist[0]-1)<.02);
    check(corrected.posterior->covariance(6,6)<.011);
    check(Eigen::LLT<SpatialCovariance>(corrected.posterior->covariance).info()==Eigen::Success);
    // Nonzero full pose innovation changes orientation and retains the full covariance.
    z.config.model="spatial_pose_se3";z.measurement.value={.2,0,0,0,0,std::sin(.1),std::cos(.1)};
    o=linearize_spatial_observation(corrected.posterior->mean,"odom",z);
    check(o.status==Status::ok);
    auto pose=correct_spatial_gaussian(*corrected.posterior,*o.observation);
    check(pose.status==Status::ok);
    auto post=linearize_spatial_observation(pose.posterior->mean,"odom",z);
    check(post.status==Status::ok&&post.observation->residual.norm()<o.observation->residual.norm());
    check(Eigen::LLT<SpatialCovariance>(pose.posterior->covariance).info()==Eigen::Success);
    z.config.model="spatial_gyro_xyz";z.measurement.value={.1,.2,.3};
    z.measurement.covariance={.01,0,0,0,.01,0,0,0,.01};
    o=linearize_spatial_observation(pose.posterior->mean,"odom",z);
    check(o.status==Status::ok&&correct_spatial_gaussian(*pose.posterior,*o.observation).status==Status::ok);
    o.observation->covariance(0,0)=-1;
    check(correct_spatial_gaussian(*pose.posterior,*o.observation).status==Status::invalid_measurement);
    p.covariance(0,0)=-1;
    check(predict_spatial_gaussian(p,.1).status==Status::invalid_measurement);
}
