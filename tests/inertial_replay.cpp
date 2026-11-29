#include "odom/inertial_session.hpp"
#include <Eigen/Geometry>
#include <chrono>
#include <cmath>
#include <iostream>
#include <random>
#include <stdexcept>
#if defined(__linux__)
#include <sys/resource.h>
#endif
using namespace odom;
#define check(v) do { if(!(v)) throw std::runtime_error("inertial trajectory replay line "+std::to_string(__LINE__)+": " #v); } while(false)
std::vector<double> cov(double sigma){return {sigma*sigma,0,0,0,sigma*sigma,0,0,0,sigma*sigma};}
int main(){
    constexpr double dt=.01;
    constexpr Stamp step=10000000;
    const Eigen::Vector3d a(.3,-.2,.1),v0(.1,.2,-.1),w(.15,-.1,.25),ba(.12,-.08,.05),bg(.01,-.015,.008);
    const Eigen::Vector3d axis=w.normalized();
    const auto attitude=[&](double t){return Eigen::Quaterniond(Eigen::AngleAxisd(w.norm()*t,axis));};
    const auto position=[&](double t){return Eigen::Vector3d(v0*t+.5*a*t*t);};
    const auto velocity=[&](double t){return Eigen::Vector3d(v0+a*t);};
    InertialSessionOptions opts;opts.core_imu_stream="imu";
    opts.independent_correction_streams={"pos","vel","att"};
    opts.noise.accelerometer=Eigen::Matrix3d::Identity()*.02*.02*dt;
    opts.noise.gyro=Eigen::Matrix3d::Identity()*.001*.001*dt;
    opts.noise.accelerometer_bias=Eigen::Matrix3d::Identity()*1e-7;
    opts.noise.gyro_bias=Eigen::Matrix3d::Identity()*1e-9;
    InertialPosterior initial;initial.mean.reference_velocity=v0;
    initial.covariance.setZero();
    initial.covariance.diagonal()<<.001,.001,.001,.01,.01,.01,.04,.04,.04,.04,.04,.04,.0025,.0025,.0025;
    InertialSession fused(opts),raw(opts);
    check(fused.initialize(initial,1)==Status::ok&&raw.initialize(initial,1)==Status::ok);
    std::mt19937 gen(1729);std::normal_distribution<double> normal(0,1);
    auto noise=[&](double sigma){return Eigen::Vector3d(sigma*normal(gen),sigma*normal(gen),sigma*normal(gen));};
    double worst=0;
    const auto start=std::chrono::steady_clock::now();
    for(int k=1;k<=600;++k){
        const double t=k*dt;
        const auto qmid=attitude(t-.5*dt);
        InertialInterval m{(k-1)*step,k*step,qmid.conjugate()*(a-opts.noise.gravity)+ba+noise(.02),w+bg+noise(.001)};
        const EvidenceId id{"imu",1,static_cast<std::uint64_t>(k)};
        check(fused.predict(m,1,id)==Status::ok&&raw.predict(m,1,id)==Status::ok);
        // External observations disappear for one second. IMU remains available.
        if(k%10==0&&(k<300||k>400)){
            const Eigen::Vector3d p=position(t)+noise(.02),v=velocity(t)+noise(.01);
            const auto r=attitude(t)*Eigen::Quaterniond(Eigen::AngleAxisd(.002*normal(gen),Eigen::Vector3d::UnitX()));
            const auto seq=static_cast<std::uint64_t>(k);
            InertialObservation zp{m.end,InertialObservationKind::reference_position,{p.x(),p.y(),p.z()},cov(.02)};
            InertialObservation zv{m.end,InertialObservationKind::reference_velocity,{v.x(),v.y(),v.z()},cov(.01)};
            InertialObservation za{m.end,InertialObservationKind::body_attitude,{r.x(),r.y(),r.z(),r.w()},cov(.002)};
            check(fused.correct(zp,1,{"pos",1,seq},{}).status==Status::ok);
            check(fused.correct(zv,1,{"vel",1,seq},{}).status==Status::ok);
            check(fused.correct(za,1,{"att",1,seq},{}).status==Status::ok);
        }
        const auto s=fused.snapshot(m.end);check(s.status==Status::ok&&s.imu_fresh);
        const Eigen::Vector3d p=Eigen::Map<const Eigen::Vector3d>(s.posterior->mean.reference_from_base.translation.data());
        worst=std::max(worst,(p-position(t)).norm());
    }
    const double ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count();
    const auto s=fused.snapshot(600*step),baseline=raw.snapshot(600*step);
    const auto& x=s.posterior->mean;const auto& b=baseline.posterior->mean;
    const double pe=(Eigen::Map<const Eigen::Vector3d>(x.reference_from_base.translation.data())-position(6)).norm();
    const double ve=(x.reference_velocity-velocity(6)).norm();
    const double raw_pe=(Eigen::Map<const Eigen::Vector3d>(b.reference_from_base.translation.data())-position(6)).norm();
    const auto& q=x.reference_from_base.rotation_xyzw;
    const double angle=Eigen::Quaterniond(q[3],q[0],q[1],q[2]).angularDistance(attitude(6));
    const double abe=(x.accelerometer_bias-ba).norm(),gbe=(x.gyro_bias-bg).norm();
    std::cerr<<"replay metrics pe="<<pe<<" ve="<<ve<<" angle="<<angle<<" abe="<<abe<<" gbe="<<gbe<<" worst="<<worst<<" raw="<<raw_pe<<std::endl;
    check(pe<.15&&ve<.1&&angle<.03&&abe<.08&&gbe<.01&&worst<.25&&raw_pe>pe*3);
    const Stamp outage=600*step+200000000;
    check(fused.snapshot(outage).status==Status::time_gap);
    check(fused.declare_gap(outage,1)==Status::ok);
    InertialObservation late{600*step,InertialObservationKind::reference_position,{0,0,0},cov(.02)};
    check(fused.correct(late,1,{"pos",1,601},{}).status==Status::history_unavailable);
    check(fused.snapshot(outage).trajectory_gap&&!fused.snapshot(outage).imu_fresh);
    long rss=-1;
#if defined(__linux__)
    rusage r{};if(getrusage(RUSAGE_SELF,&r)==0)rss=r.ru_maxrss;
#endif
    std::cout<<"INERTIAL_REPLAY simulated_s=6 intervals=600 fused_position_error_m="<<pe
      <<" raw_position_error_m="<<raw_pe<<" max_fused_error_m="<<worst<<" velocity_error_mps="<<ve
      <<" angle_error_rad="<<angle<<" accel_bias_error_mps2="<<abe<<" gyro_bias_error_radps="<<gbe
      <<" two_sessions_wall_ms="<<ms<<" peak_rss_kib="<<rss<<"\n";
}
