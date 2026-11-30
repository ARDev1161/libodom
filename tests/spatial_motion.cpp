#include "odom/spatial_motion.hpp"
#include <Eigen/Geometry>
#include <Eigen/Eigenvalues>
#include <cmath>
#include <stdexcept>
using namespace odom;
void check(bool b){if(!b)throw std::runtime_error("spatial motion contract");}
int main(){
    SpatialState s;
    s.reference_from_base.translation={1,2,3};
    Eigen::Quaterniond q(Eigen::AngleAxisd(.6,Eigen::Vector3d(1,2,3).normalized()));
    Eigen::Map<Eigen::Vector4d>(s.reference_from_base.rotation_xyzw.data())=q.coeffs();
    s.body_twist<<.5,-.2,.3,.4,-.3,.5;
    SpatialError d;d<<.2,-.1,.05,.1,.2,-.1,.2,-.3,.1,.1,.05,.2;
    auto a=spatial_boxplus(s,d);check(a.status==Status::ok);
    auto b=spatial_boxminus(*a.state,s);check(b.status==Status::ok&&b.error->isApprox(d,1e-10));
    auto neg=s;for(auto& v:neg.reference_from_base.rotation_xyzw)v=-v;
    check(spatial_boxminus(neg,s).error->norm()<1e-10);
    auto bad=s;bad.reference_from_base.rotation_xyzw={0,0,0,0};
    check(spatial_boxplus(bad,d).status==Status::invalid_measurement);
    SpatialState seam;seam.reference_from_base.rotation_xyzw={1,0,0,0};
    check(spatial_boxminus(seam,SpatialState{}).status==Status::unsupported);
    auto zero=predict_spatial_constant_twist(s,0);
    check(zero.status==Status::ok&&zero.prediction->jacobian.isIdentity()&&zero.prediction->process_covariance.isZero());
    const double dt=.2;
    auto pred=predict_spatial_constant_twist(s,dt);
    check(pred.status==Status::ok);
    auto nominal=pred.prediction->state;
    constexpr double eps=1e-6;
    for(int i=0;i<12;++i){
        SpatialError delta=SpatialError::Zero();delta[i]=eps;
        auto p=spatial_boxplus(s,delta),m=spatial_boxplus(s,-delta);
        check(p.status==Status::ok&&m.status==Status::ok);
        auto plus=predict_spatial_constant_twist(*p.state,dt),minus=predict_spatial_constant_twist(*m.state,dt);
        check(plus.status==Status::ok&&minus.status==Status::ok);
        const auto ep=spatial_boxminus(plus.prediction->state,nominal);
        const auto em=spatial_boxminus(minus.prediction->state,nominal);
        check(ep.status==Status::ok&&em.status==Status::ok);
        check(((*ep.error-*em.error)/(2*eps)-pred.prediction->jacobian.col(i)).norm()<2e-7);
    }
    Eigen::SelfAdjointEigenSolver<SpatialCovariance> eig(pred.prediction->process_covariance);
    check(eig.info()==Eigen::Success&&eig.eigenvalues().minCoeff()>0);
    // Zero twist has the known integrated white-acceleration covariance.
    auto rest=predict_spatial_constant_twist(SpatialState{},dt);
    check(rest.status==Status::ok);
    const auto& Q=rest.prediction->process_covariance;
    check(std::abs(Q(0,0)-.09*dt*dt*dt/3)<1e-12);
    check(std::abs(Q(0,6)-.09*dt*dt/2)<1e-12);
    check(std::abs(Q(6,6)-.09*dt)<1e-12);
    // Two half-step covariance propagation agrees with a single step.
    auto half=predict_spatial_constant_twist(s,dt/2);
    auto next=predict_spatial_constant_twist(half.prediction->state,dt/2);
    check(spatial_boxminus(next.prediction->state,nominal).error->norm()<1e-10);
    const auto& F=next.prediction->jacobian;
    check((F*half.prediction->process_covariance*F.transpose()+next.prediction->process_covariance-
        pred.prediction->process_covariance).norm()<1e-10);
    check(predict_spatial_constant_twist(s,1.1).status==Status::time_gap);
    check(predict_spatial_constant_twist(s,-.1).status==Status::invalid_measurement);
    SpatialMotionNoise invalid;invalid.acceleration_density[0]=-1;
    check(predict_spatial_constant_twist(s,.1,invalid).status==Status::invalid_measurement);
}
