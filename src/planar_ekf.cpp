#include "odom/planar_ekf.hpp"
#include <Eigen/Cholesky>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>
namespace odom {
namespace {
double seconds(Stamp a,Stamp b){return static_cast<double>((static_cast<long double>(a)-b)*1e-9L);}
bool positive(double x){return std::isfinite(x)&&x>0.;}
bool finite(const PlanarState& x,const PlanarCovariance& p){return x.allFinite()&&p.allFinite()&&p.diagonal().minCoeff()>=-1e-10;}
}
PlanarEkf::PlanarEkf(PlanarOptions o,PlanarModelRegistry m):options_(std::move(o)),models_(std::move(m)){
    if(options_.reference_frame.empty() || !positive(options_.linear_accel_noise) ||
       !positive(options_.angular_accel_noise)||!positive(options_.initial_velocity_variance)||
       !positive(options_.validity_timeout)||!positive(options_.max_time_gap)||options_.max_time_gap>60.)
        throw std::invalid_argument("invalid planar options");
    p_.bottomRightCorner<3,3>().diagonal().setConstant(options_.initial_velocity_variance);
}
bool PlanarEkf::supports(const SourceConfig& c)const{
    auto i=models_.find(c.model);
    return c.target==Target::local&&c.rigid_mount&&c.reference_frame==options_.reference_frame&&i!=models_.end()&&bool(i->second);
}
Status PlanarEkf::predict(Stamp target,PlanarState& x,PlanarCovariance& p)const{
    if(!stamp_)return Status::ok;
    if(target<*stamp_)return Status::out_of_order;
    double elapsed=seconds(target,*stamp_);
    if(elapsed>options_.max_time_gap)return Status::time_gap;
    int n=std::max(1,int(std::ceil(elapsed/.05)));
    double dt=elapsed/n;
    for(int i=0;i<n;++i){
        double mid=x(2)+.5*x(5)*dt,c=std::cos(mid),s=std::sin(mid);
        double dx=(c*x(3)-s*x(4))*dt,dy=(s*x(3)+c*x(4))*dt;
        PlanarCovariance f=PlanarCovariance::Identity(),q=PlanarCovariance::Zero();
        f(0,2)=-dy;f(1,2)=dx;f(0,3)=c*dt;f(0,4)=-s*dt;f(1,3)=s*dt;f(1,4)=c*dt;
        f(0,5)=-dy*dt*.5;f(1,5)=dx*dt*.5;f(2,5)=dt;
        Eigen::Matrix3d b=Eigen::Matrix3d::Identity(),d=Eigen::Matrix3d::Zero();
        b(0,0)=c;b(0,1)=-s;b(1,0)=s;b(1,1)=c;
        d(0,0)=d(1,1)=std::pow(options_.linear_accel_noise,2);d(2,2)=std::pow(options_.angular_accel_noise,2);
        q.topLeftCorner<3,3>()=b*d*b.transpose()*(dt*dt*dt/3.);
        q.topRightCorner<3,3>()=b*d*(dt*dt/2.);
        q.bottomLeftCorner<3,3>()=q.topRightCorner<3,3>().transpose();
        q.bottomRightCorner<3,3>()=d*dt;
        x(0)+=dx;x(1)+=dy;x(2)=std::remainder(x(2)+x(5)*dt,2.*std::acos(-1.));
        p=(f*p*f.transpose()+q).eval();p=(.5*(p+p.transpose())).eval();
        if(!finite(x,p))return Status::numerical_failure;
    }
    return Status::ok;
}
Status PlanarEkf::update(const ResolvedMeasurement& m){
    if(!supports(m.config)||m.measurement.start_stamp)return Status::unsupported;
    const auto n=m.measurement.value.size();
    if(!n||n>64||m.measurement.covariance.size()!=n*n||!positive(m.config.noise_scale))return Status::invalid_measurement;
    PlanarState x=x_;PlanarCovariance p=p_;
    auto status=predict(m.measurement.stamp,x,p);if(status!=Status::ok)return status;
    auto o=models_.at(m.config.model)(m,x);
    if(!o||o->residual.size()!=Eigen::Index(n)||o->jacobian.rows()!=Eigen::Index(n)||o->jacobian.cols()!=6)return Status::unsupported;
    using RowMatrix=Eigen::Matrix<double,Eigen::Dynamic,Eigen::Dynamic,Eigen::RowMajor>;
    Eigen::MatrixXd r=Eigen::Map<const RowMatrix>(m.measurement.covariance.data(),n,n)*m.config.noise_scale;
    if(!r.allFinite()||!r.isApprox(r.transpose(),1e-10)||!o->residual.allFinite()||!o->jacobian.allFinite())return Status::invalid_measurement;
    Eigen::LLT<Eigen::MatrixXd> noise(r);if(noise.info()!=Eigen::Success)return Status::invalid_measurement;
    const auto& h=o->jacobian;
    Eigen::MatrixXd s=h*p*h.transpose()+r;
    Eigen::LLT<Eigen::MatrixXd> chol(s);if(chol.info()!=Eigen::Success)return Status::numerical_failure;
    Eigen::MatrixXd k=chol.solve(h*p).transpose();
    x+=k*o->residual;x(2)=std::remainder(x(2),2.*std::acos(-1.));
    PlanarCovariance a=PlanarCovariance::Identity()-k*h;
    p=(a*p*a.transpose()+k*r*k.transpose()).eval();p=(.5*(p+p.transpose())).eval();
    if(!finite(x,p))return Status::numerical_failure;
    x_=x;p_=p;stamp_=last_update_=m.measurement.stamp;return Status::ok;
}
Status PlanarEkf::advance(Stamp t){
    PlanarState x=x_;PlanarCovariance p=p_;auto s=predict(t,x,p);
    if(s==Status::ok){x_=x;p_=p;stamp_=t;}return s;
}
Estimate PlanarEkf::snapshot()const{
    Estimate e;e.stamp=stamp_.value_or(0);
    e.odom_from_base.translation={x_(0),x_(1),0.};
    e.odom_from_base.rotation_xyzw={0.,0.,std::sin(x_(2)/2.),std::cos(x_(2)/2.)};
    e.body_twist={x_(3),x_(4),0.,0.,0.,x_(5)};
    std::array<double,36> pose{},twist{};
    for(int i:{2,3,4}){pose[i*6+i]=1e6;twist[i*6+i]=1e6;}
    const int axes[]={0,1,5};
    for(int i=0;i<3;++i)for(int j=0;j<3;++j){
        pose[axes[i]*6+axes[j]]=p_(i,j);twist[axes[i]*6+axes[j]]=p_(i+3,j+3);
    }
    e.pose_covariance=pose;e.twist_covariance=twist;
    e.local_valid=stamp_&&last_update_&&seconds(*stamp_,*last_update_)<=options_.validity_timeout;
    return e;
}
}
