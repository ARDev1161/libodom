#include "odom/inertial_motion.hpp"
#include <Eigen/Cholesky>
#include <Eigen/Geometry>
#include <cmath>
#include <stdexcept>
using namespace odom;
void check(bool b){if(!b)throw std::runtime_error("inertial combined contract");}
int main(){
    InertialPosterior p;p.mean.accelerometer_bias<<.1,-.2,.3;p.mean.gyro_bias<<.01,.02,-.03;
    InertialNoise n;
    InertialInterval m{0,10000000,-n.gravity+p.mean.accelerometer_bias,p.mean.gyro_bias};
    auto q=predict_inertial_combined(p,m,n);
    check(q.status==Status::ok);
    check(q.prediction->posterior.mean.reference_velocity.norm()<1e-10);
    check(Eigen::Map<const Eigen::Vector3d>(q.prediction->posterior.mean.reference_from_base.translation.data()).norm()<1e-10);
    check(q.prediction->posterior.mean.gyro_bias==p.mean.gyro_bias);
    check(q.prediction->posterior.covariance(12,12)>p.covariance(12,12));
    // Independent closed form with no rotation, known acceleration.
    m.specific_force.x()+=2;
    q=predict_inertial_combined(p,m,n);check(q.status==Status::ok);
    check(std::abs(q.prediction->posterior.mean.reference_velocity.x()-.02)<1e-9);
    check(std::abs(q.prediction->posterior.mean.reference_from_base.translation[0]-.0001)<1e-9);
    // Finite difference of the entire implicit transition, including bias columns.
    Eigen::Quaterniond rot(Eigen::AngleAxisd(.3,Eigen::Vector3d(1,2,3).normalized()));
    Eigen::Map<Eigen::Vector4d>(p.mean.reference_from_base.rotation_xyzw.data())=rot.coeffs();
    p.mean.reference_velocity<<.5,-.2,.7;m.angular_velocity<<.2,.3,.4;
    q=predict_inertial_combined(p,m,n);check(q.status==Status::ok);
    constexpr double eps=1e-6;
    for(int i=0;i<15;++i){
        InertialError d=InertialError::Zero();d[i]=eps;
        auto a=p,b=p;
        a.mean=*inertial_boxplus(p.mean,d).state;b.mean=*inertial_boxplus(p.mean,-d).state;
        auto x=predict_inertial_combined(a,m,n),y=predict_inertial_combined(b,m,n);
        check(x.status==Status::ok&&y.status==Status::ok);
        auto ex=inertial_boxminus(x.prediction->posterior.mean,q.prediction->posterior.mean);
        auto ey=inertial_boxminus(y.prediction->posterior.mean,q.prediction->posterior.mean);
        check(ex.status==Status::ok&&ey.status==Status::ok);
        check(((*ex.error-*ey.error)/(2*eps)-q.prediction->jacobian.col(i)).norm()<2e-5);
    }
    check(Eigen::LLT<InertialCovariance>(q.prediction->process_covariance).info()==Eigen::Success);
    check(q.prediction->posterior.covariance.isApprox(q.prediction->jacobian*p.covariance*q.prediction->jacobian.transpose()+q.prediction->process_covariance,1e-12));
    auto invalid=n;invalid.gyro(0,0)=0;check(predict_inertial_combined(p,m,invalid).status==Status::invalid_configuration);
    m.end=200000000;check(predict_inertial_combined(p,m,n).status==Status::time_gap);
    m.start=1;check(predict_inertial_combined(p,m,n).status==Status::out_of_order);
}
