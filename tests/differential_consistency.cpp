#include "odom/differential_consistency.hpp"
#include <cmath>
#include <stdexcept>
using namespace odom;
void check(bool x){if(!x)throw std::runtime_error("differential consistency");}
int main(){
    const Eigen::Quaterniond q(Eigen::AngleAxisd(.1,Eigen::Vector3d::UnitY()));
    const Eigen::Vector3d r(.2,0.,.1),w(0.,0.,2.),alpha(0.,0.,3.),a(.7,.4,0.);
    const Eigen::Vector3d f=a-q.conjugate()*Eigen::Vector3d(0.,0.,-9.81)+alpha.cross(r)+w.cross(w.cross(r));
    auto c=axle_linear_acceleration(f,w,alpha,r,q);check(c&&c->isApprox(a,1e-12));
    check(!axle_linear_acceleration(f,w,alpha,r,Eigen::Quaterniond(2.,0.,0.,0.)));
    std::vector<WheelKinematicSample> wheel;
    std::vector<AxleImuSample> imu;
    for(int i=0;i<=20;++i){Stamp t=i*10000000LL;const double v=.2+i*.01;
        wheel.push_back({t,v,0.});imu.push_back({t,1.,0.,0.});}
    auto d=differential_consistency(wheel,imu);
    check(d&&std::abs(d->longitudinal_residual_m_s)<1e-12&&!d->longitudinal_disagreement&&d->longitudinal_risk_scale>1.);
    for(auto& s:imu)s.ax=0.;
    d=differential_consistency(wheel,imu);check(d&&d->longitudinal_disagreement&&!d->angular_disagreement);
    for(auto& s:wheel){s.vx=.4;s.wz=1.;}
    for(auto& s:imu){s.ax=0.;s.ay=.4;s.wz=1.;}
    d=differential_consistency(wheel,imu);
    check(d&&std::abs(d->longitudinal_residual_m_s)<1e-5&&std::abs(d->lateral_residual_m_s)<1e-5&&!d->angular_disagreement);
    for(auto& s:wheel)s.wz=2.;
    d=differential_consistency(wheel,imu);check(d&&d->angular_disagreement&&!d->longitudinal_disagreement);
    imu.back().stamp-=1;check(!differential_consistency(wheel,imu));imu.back().stamp+=1;
    imu.erase(imu.begin()+2,imu.begin()+5);check(!differential_consistency(wheel,imu));
    // Constant-speed symmetric slip is fundamentally not detected by acceleration.
    imu.clear();for(int i=0;i<=20;++i){wheel[i].vx=.8;wheel[i].wz=0.;imu.push_back({i*10000000LL,0.,0.,0.});}
    d=differential_consistency(wheel,imu);check(d&&!d->longitudinal_disagreement&&!d->angular_disagreement&&d->longitudinal_risk_scale==1.);
    // Lateral acceleration inconsistent with wheel model, without blame.
    for(auto& s:imu)s.ay=1.;
    d=differential_consistency(wheel,imu);check(d&&d->lateral_disagreement);
    DifferentialConsistencyOptions opts;opts.acceleration_scale_m_s2=0.;
    check(!differential_consistency(wheel,imu,opts));
}
