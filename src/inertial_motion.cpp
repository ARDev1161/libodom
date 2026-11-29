#include "odom/inertial_gaussian.hpp"
#include <gtsam/navigation/CombinedImuFactor.h>
#include <Eigen/Geometry>
#include <Eigen/Cholesky>
#include <Eigen/LU>
#include <cmath>
namespace odom {
namespace {
constexpr double pi=3.14159265358979323846;
template<class M>bool bounded(const M& x){return x.allFinite()&&x.cwiseAbs().maxCoeff()<=1e10;}
template<class M>bool spd(const M& x){return bounded(x)&&x.isApprox(x.transpose(),1e-10)&&Eigen::LLT<M>(x).info()==Eigen::Success;}
bool valid(const InertialState& s){
    Eigen::Map<const Eigen::Vector3d> p(s.reference_from_base.translation.data());
    Eigen::Map<const Eigen::Vector4d> q(s.reference_from_base.rotation_xyzw.data());
    return bounded(p)&&q.allFinite()&&std::abs(q.squaredNorm()-1)<1e-8&&
        bounded(s.reference_velocity)&&bounded(s.accelerometer_bias)&&bounded(s.gyro_bias);
}
gtsam::Pose3 pose(const InertialState& s){
    const auto& q=s.reference_from_base.rotation_xyzw;
    Eigen::Quaterniond normalized(q[3],q[0],q[1],q[2]);normalized.normalize();
    return {gtsam::Rot3::Quaternion(normalized.w(),normalized.x(),normalized.y(),normalized.z()),
        Eigen::Map<const Eigen::Vector3d>(s.reference_from_base.translation.data())};
}
InertialState with_pose(InertialState s,const gtsam::Pose3& p){
    Eigen::Map<Eigen::Vector3d>(s.reference_from_base.translation.data())=p.translation();
    Eigen::Map<Eigen::Vector4d>(s.reference_from_base.rotation_xyzw.data())=p.rotation().toQuaternion().coeffs();
    return s;
}
}
InertialStateQuery inertial_boxplus(const InertialState& s,const InertialError& e){
    if(!valid(s)||!bounded(e))return {Status::invalid_measurement,{}};
    if(e.head<3>().norm()>=pi-1e-6)return {Status::unsupported,{}};
    try{
        auto next=with_pose(s,pose(s).retract(e.head<6>()));
        next.reference_velocity+=e.segment<3>(6);next.accelerometer_bias+=e.segment<3>(9);next.gyro_bias+=e.tail<3>();
        if(!valid(next))return {Status::numerical_failure,{}};
        return {Status::ok,next};
    }catch(const std::exception&){return {Status::numerical_failure,{}};}
}
InertialErrorQuery inertial_boxminus(const InertialState& v,const InertialState& r){
    if(!valid(v)||!valid(r))return {Status::invalid_measurement,{}};
    try{
        const auto a=pose(r),b=pose(v);
        if(std::abs(a.between(b).rotation().toQuaternion().w())<=std::sin(.5e-6))
            return {Status::unsupported,{}};
        InertialError e;e.head<6>()=a.localCoordinates(b);
        e.segment<3>(6)=v.reference_velocity-r.reference_velocity;
        e.segment<3>(9)=v.accelerometer_bias-r.accelerometer_bias;e.tail<3>()=v.gyro_bias-r.gyro_bias;
        if(!bounded(e))return {Status::numerical_failure,{}};
        return {Status::ok,e};
    }catch(const std::exception&){return {Status::numerical_failure,{}};}
}
InertialPredictionQuery predict_inertial_combined(const InertialPosterior& p,const InertialInterval& m,const InertialNoise& n){
    if(m.start!=p.stamp||m.end<=m.start)return {Status::out_of_order,{}};
    const long double ns=static_cast<long double>(m.end)-m.start;
    if(ns>100000000)return {Status::time_gap,{}};
    if(!valid(p.mean)||!spd(p.covariance)||!bounded(m.specific_force)||!bounded(m.angular_velocity))
        return {Status::invalid_measurement,{}};
    if(!bounded(n.gravity)||!spd(n.accelerometer)||!spd(n.gyro)||!spd(n.integration)||
       !spd(n.accelerometer_bias)||!spd(n.gyro_bias))return {Status::invalid_configuration,{}};
    const double dt=static_cast<double>(ns*1e-9L);
    if(dt*(m.angular_velocity-p.mean.gyro_bias).norm()>pi/2)return {Status::time_gap,{}};
    try{
        auto params=std::make_shared<gtsam::PreintegrationCombinedParams>(n.gravity);
        params->setAccelerometerCovariance(n.accelerometer);params->setGyroscopeCovariance(n.gyro);
        params->setIntegrationCovariance(n.integration);params->setBiasAccCovariance(n.accelerometer_bias);
        params->setBiasOmegaCovariance(n.gyro_bias);
        const gtsam::imuBias::ConstantBias bias(p.mean.accelerometer_bias,p.mean.gyro_bias);
        gtsam::PreintegratedCombinedMeasurements pim(params,bias);
        pim.integrateMeasurement(m.specific_force,m.angular_velocity,dt);
        const auto x=pose(p.mean);
        const auto predicted=pim.predict(gtsam::NavState(x,p.mean.reference_velocity),bias);
        const auto y=predicted.pose();
        const gtsam::CombinedImuFactor factor(0,1,2,3,4,5,pim);
        gtsam::Matrix h1,h2,h3,h4,h5,h6;
        const auto r=factor.evaluateError(x,p.mean.reference_velocity,y,predicted.velocity(),bias,bias,h1,h2,h3,h4,h5,h6);
        if(r.size()!=15||!r.allFinite()||r.norm()>1e-7)return {Status::numerical_failure,{}};
        InertialCovariance A,B;
        A<<h1,h2,h5;B<<h3,h4,h6;
        if(!A.allFinite()||!B.allFinite())return {Status::numerical_failure,{}};
        // Implicit transition from the upstream residual r(x,y)=0:
        // B dy = -A dx + residual noise. Keep upstream bias cross terms.
        Eigen::FullPivLU<InertialCovariance> lu(B);
        if(!lu.isInvertible())return {Status::numerical_failure,{}};
        const InertialCovariance F=lu.solve(-A);
        const InertialCovariance R=pim.residualCovarianceAt(predicted.attitude());
        if(!spd(R))return {Status::numerical_failure,{}};
        const InertialCovariance left=lu.solve(R);
        InertialCovariance Q=lu.solve(left.transpose()).transpose();
        Q=(.5*(Q+Q.transpose())).eval();
        InertialCovariance cov=F*p.covariance*F.transpose()+Q;
        cov=(.5*(cov+cov.transpose())).eval();
        auto next=with_pose(p.mean,y);next.reference_velocity=predicted.velocity();
        if(!valid(next)||!bounded(F)||!spd(Q)||!spd(cov))return {Status::numerical_failure,{}};
        return {Status::ok,InertialPrediction{{m.end,next,cov},F,Q}};
    }catch(const std::exception&){return {Status::numerical_failure,{}};}
}

InertialResetQuery inertial_reset_jacobian(const InertialError& d){
    if(!bounded(d))return {Status::invalid_measurement,{}};
    if(d.head<3>().norm()>=pi-1e-6)return {Status::unsupported,{}};
    try{
        gtsam::Matrix6 J;
        (void)gtsam::Pose3::ChartAtOrigin::Retract(d.head<6>(),J);
        InertialCovariance G=InertialCovariance::Identity();G.topLeftCorner<6,6>()=J;
        if(!bounded(G))return {Status::numerical_failure,{}};
        return {Status::ok,G};
    }catch(const std::exception&){return {Status::numerical_failure,{}};}
}
InertialObservationQuery linearize_inertial_observation(const InertialPosterior& p,const InertialObservation& o){
    if(o.stamp!=p.stamp)return {Status::history_unavailable,{}};
    if(!valid(p.mean)||!spd(p.covariance)||!valid(InertialState{o.base_from_sensor}))return {Status::invalid_measurement,{}};
    const bool pos=o.kind==InertialObservationKind::reference_position;
    const bool vel=o.kind==InertialObservationKind::reference_velocity;
    const bool rot=o.kind==InertialObservationKind::body_attitude;
    const bool full=o.kind==InertialObservationKind::reference_pose;
    if(!pos&&!vel&&!rot&&!full)return {Status::unsupported,{}};
    const int dim=full?6:3,n=full?7:rot?4:3;
    if(o.value.size()!=static_cast<std::size_t>(n)||o.covariance.size()!=static_cast<std::size_t>(dim*dim))
        return {Status::invalid_measurement,{}};
    Eigen::Map<const Eigen::VectorXd> z(o.value.data(),n);
    using Row=Eigen::Matrix<double,Eigen::Dynamic,Eigen::Dynamic,Eigen::RowMajor>;
    const Eigen::MatrixXd R=Eigen::Map<const Row>(o.covariance.data(),dim,dim);
    if(!bounded(z)||!spd(R))return {Status::invalid_measurement,{}};
    try{
        InertialLinearizedObservation out;out.jacobian.resize(dim,15);out.jacobian.setZero();
        const auto x=pose(p.mean);
        const auto mount=pose(InertialState{o.base_from_sensor});
        gtsam::Matrix6 Hbase;
        const auto sensor=x.compose(mount,Hbase);
        if(pos){
            out.residual=z-sensor.translation();out.jacobian.leftCols<6>()=sensor.rotation().matrix()*Hbase.bottomRows<3>();
            out.covariance=R;
        }else if(vel){
            // An offset sensor velocity also depends on instantaneous angular
            // rate and its correlation with core IMU noise. Do not fake it.
            if(mount.translation().norm()>1e-9)return {Status::unsupported,{}};
            out.residual=z-p.mean.reference_velocity;out.jacobian.block<3,3>(0,6).setIdentity();out.covariance=R;
        }else{
            const Eigen::Vector4d q=z.tail<4>();
            if(std::abs(q.squaredNorm()-1)>1e-8)return {Status::invalid_measurement,{}};
            const Eigen::Vector4d normalized=q.normalized();
            const auto y=gtsam::Rot3::Quaternion(normalized[3],normalized[0],normalized[1],normalized[2]);
            if(std::abs(sensor.rotation().between(y).toQuaternion().w())<=std::sin(.5e-6))
                return {Status::unsupported,{}};
            if(rot){
                gtsam::Matrix3 H1,H2;
                out.residual=sensor.rotation().localCoordinates(y,H1,H2);
                out.jacobian.leftCols<6>()=-H1*Hbase.topRows<3>();out.covariance=H2*R*H2.transpose();
            }else{
                gtsam::Matrix6 H1,H2;
                out.residual=sensor.localCoordinates(gtsam::Pose3(y,z.head<3>()),H1,H2);
                out.jacobian.leftCols<6>()=-H1*Hbase;out.covariance=H2*R*H2.transpose();
            }
        }
        out.covariance=(.5*(out.covariance+out.covariance.transpose())).eval();
        if(!bounded(out.residual)||!bounded(out.jacobian)||!spd(out.covariance))
            return {Status::numerical_failure,{}};
        return {Status::ok,std::move(out)};
    }catch(const std::exception&){return {Status::numerical_failure,{}};}
}
}
