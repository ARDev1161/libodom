#include "odom/planar_estimator.hpp"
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
PlanarEstimator::PlanarEstimator(std::unique_ptr<const IPlanarFilter> filter,PlanarOptions o,PlanarModelRegistry m,std::unique_ptr<const IMotionModel> motion):filter_(std::move(filter)),options_(std::move(o)),motion_(std::move(motion)),models_(std::move(m)){
    if(!filter_ || options_.reference_frame.empty() || !positive(options_.initial_velocity_variance)||
       !positive(options_.initial_pose_variance)||!positive(options_.validity_timeout)||!positive(options_.max_time_gap)||options_.max_time_gap>60.)
        throw std::invalid_argument("invalid planar options");
    if(!motion_)motion_=make_constant_body_velocity_model(options_.linear_accel_noise,options_.angular_accel_noise);
    if(!motion_->state_layout()||std::string(motion_->state_layout())!=planar_state_layout)
        throw std::invalid_argument("incompatible motion state layout");
    p_.topLeftCorner<3,3>().diagonal().setConstant(options_.initial_pose_variance);
    p_.bottomRightCorner<3,3>().diagonal().setConstant(options_.initial_velocity_variance);
}
bool PlanarEstimator::supports(const SourceConfig& c)const{
    auto i=models_.find(c.model);
    return c.target==Target::local&&c.rigid_mount&&c.reference_frame==options_.reference_frame&&i!=models_.end()&&valid_planar_model(i->second)&&
        i->second.descriptor.time==ObservationTime::instantaneous&&filter_->supports_dimension(i->second.descriptor.residual_dimension);
}
std::optional<MeasurementDescriptor> PlanarEstimator::descriptor(const SourceConfig& c)const{
    if(!supports(c))return std::nullopt;
    return models_.at(c.model).descriptor;
}
Status PlanarEstimator::predict(Stamp target,PlanarState& x,PlanarCovariance& p)const{
    if(!stamp_)return Status::ok;
    if(target<*stamp_)return Status::out_of_order;
    double elapsed=seconds(target,*stamp_);
    if(elapsed==0.)return Status::ok;
    if(elapsed>options_.max_time_gap)return Status::time_gap;
    int n=std::max(1,int(std::ceil(elapsed/.05)));
    double dt=elapsed/n;
    for(int i=0;i<n;++i){
        MotionFunction motion=[this,dt](const PlanarState& state){
            return motion_->transition(state,dt);
        };
        const PlanarCovariance q=motion_->process_noise(x,dt);
        if(!q.allFinite()||!q.isApprox(q.transpose(),1e-10))return Status::numerical_failure;
        Eigen::LDLT<PlanarCovariance> decomposition(q);
        if(decomposition.info()!=Eigen::Success||!decomposition.isPositive())return Status::numerical_failure;
        auto result=filter_->predict(x,p,motion,q);
        if(result!=Status::ok)return result;
        x(2)=std::remainder(x(2),2.*std::acos(-1.));
        if(!finite(x,p))return Status::numerical_failure;
    }
    return Status::ok;
}
Status PlanarEstimator::update(const ResolvedMeasurement& m){
    if(!supports(m.config)||m.measurement.start_stamp)return Status::unsupported;
    const auto& model=models_.at(m.config.model);
    const auto n=model.descriptor.residual_dimension;
    if(!matches_descriptor(m.measurement,model.descriptor)||!positive(m.config.noise_scale))return Status::invalid_measurement;
    if(!filter_->supports_dimension(n))return Status::unsupported;
    PlanarState x=x_;PlanarCovariance p=p_;
    auto status=predict(m.measurement.stamp,x,p);if(status!=Status::ok)return status;
    auto o=linearize_observation(model,m,x);
    if(!o||o->residual.size()!=Eigen::Index(n)||o->jacobian.rows()!=Eigen::Index(n)||o->jacobian.cols()!=6)return Status::unsupported;
    using RowMatrix=Eigen::Matrix<double,Eigen::Dynamic,Eigen::Dynamic,Eigen::RowMajor>;
    Eigen::MatrixXd native=Eigen::Map<const RowMatrix>(m.measurement.covariance.data(),n,n);
    if(!native.allFinite()||!native.isApprox(native.transpose(),1e-10)||Eigen::LLT<Eigen::MatrixXd>(native).info()!=Eigen::Success)return Status::invalid_measurement;
    std::optional<std::vector<double>> effective;
    if(m.config.uncertainty){
        effective=m.config.uncertainty->observation_covariance(m);
        if(!effective||effective->size()!=n*n)return Status::invalid_measurement;
    }
    Eigen::MatrixXd r=effective?Eigen::MatrixXd(Eigen::Map<const RowMatrix>(effective->data(),n,n)):native;
    r*=m.config.noise_scale;
    if(!r.allFinite()||!r.isApprox(r.transpose(),1e-10)||!o->residual.allFinite()||!o->jacobian.allFinite())return Status::invalid_measurement;
    Eigen::LLT<Eigen::MatrixXd> noise(r);if(noise.info()!=Eigen::Success)return Status::invalid_measurement;
    ObservationFunction observe=[&](const PlanarState& candidate){return linearize_observation(model,m,candidate);};
    status=filter_->correct(x,p,observe,r);if(status!=Status::ok)return status;
    x(2)=std::remainder(x(2),2.*std::acos(-1.));
    if(!finite(x,p))return Status::numerical_failure;
    x_=x;p_=p;stamp_=m.measurement.stamp;
    if(!model.descriptor.pseudo_observation)last_update_=m.measurement.stamp;
    return Status::ok;
}
Status PlanarEstimator::advance(Stamp t){
    PlanarState x=x_;PlanarCovariance p=p_;auto s=predict(t,x,p);
    if(s==Status::ok){x_=x;p_=p;stamp_=t;}return s;
}
Estimate PlanarEstimator::snapshot()const{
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
