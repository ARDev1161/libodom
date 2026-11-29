#include "odom/backends/mrpt.hpp"
#include <mrpt/bayes/CKalmanFilterCapable.h>
#include <Eigen/Cholesky>
#include <cmath>
#include <stdexcept>

// MRPT 3.6.2 exposes this implementation header but its prebuilt math
// library omits the 1x1 MatrixVectorBase subtraction instantiation.
// Supply the upstream template definition, not a replacement algorithm.
#include <mrpt/math/impl/MatrixVectorBase_impl.h>
#if !defined(_MSC_VER)
template void mrpt::math::MatrixVectorBase<double, mrpt::math::CMatrixFixed<double,1,1>>::impl_op_selfsubs(
    const mrpt::math::CMatrixFixed<double,1,1>&);
#endif
namespace odom {
namespace {
constexpr double tau=6.2831853071795864769;
bool spd(const PlanarCovariance& p){
    return p.allFinite()&&p.isApprox(p.transpose(),1e-10)&&Eigen::LLT<PlanarCovariance>(p).info()==Eigen::Success;
}
bool valid_r(const Eigen::MatrixXd& r){
    return r.rows()==r.cols()&&r.rows()>=1&&r.rows()<=3&&r.allFinite()&&r.isApprox(r.transpose(),1e-10)&&
        Eigen::LLT<Eigen::MatrixXd>(r).info()==Eigen::Success;
}
bool valid_observation(const LinearizedObservation& o,Eigen::Index n){
    if(o.residual.size()!=n||o.jacobian.rows()!=n||o.jacobian.cols()!=6||!o.residual.allFinite()||!o.jacobian.allFinite())return false;
    for(auto row:o.periodic_rows)if(row>=static_cast<std::size_t>(n))return false;
    return true;
}
struct InvalidObservation final:std::runtime_error{using std::runtime_error::runtime_error;};
template<int N>
class Cycle final:public mrpt::bayes::CKalmanFilterCapable<6,N,0,1,double>{
    using Base=mrpt::bayes::CKalmanFilterCapable<6,N,0,1,double>;
    using typename Base::KFArray_ACT;using typename Base::KFArray_VEH;
    using typename Base::KFMatrix_VxV;using typename Base::KFMatrix_OxO;
    using typename Base::KFMatrix_OxV;using typename Base::KFMatrix_OxF;
    using typename Base::KFMatrix;using typename Base::vector_KFArray_OBS;
public:
    Cycle(const PlanarState& x,const PlanarCovariance& p,const MotionPrediction* motion,const PlanarCovariance& q,
          const ObservationFunction* observation,const LinearizedObservation* ref,const Eigen::MatrixXd& r,unsigned iterations):
          motion_(motion),q_(q),observation_(observation),reference_(ref),r_(r){
        this->m_xkk.resize(6);this->m_pkk.setSize(6,6);
        for(int i=0;i<6;++i){this->m_xkk[i]=x(i);for(int j=0;j<6;++j)this->m_pkk(i,j)=p(i,j);}
        this->KF_options.method=iterations>1?mrpt::bayes::kfIKFFull:mrpt::bayes::kfEKFNaive;
        this->KF_options.IKF_iterations=static_cast<int>(iterations);
        this->KF_options.use_joseph_form=true;
        this->KF_options.enable_profiler=false;
    }
    Status run(PlanarState& x,PlanarCovariance& p){
        this->runOneKalmanIteration();
        PlanarState next=state();PlanarCovariance cov;
        for(int i=0;i<6;++i)for(int j=0;j<6;++j)cov(i,j)=this->m_pkk(i,j);
        if(!next.allFinite()||!cov.allFinite()||!cov.isApprox(cov.transpose(),1e-8))return Status::numerical_failure;
        cov=(.5*(cov+cov.transpose())).eval();
        if(!spd(cov))return Status::numerical_failure;
        x=next;p=cov;return Status::ok;
    }
protected:
    void OnGetAction(KFArray_ACT& u)const override{u[0]=0.;}
    void OnTransitionModel(const KFArray_ACT&,KFArray_VEH& x,bool& skip)const override{
        skip=!motion_;
        if(motion_)for(int i=0;i<6;++i)x[i]=motion_->state(i);
    }
    void OnTransitionJacobian(KFMatrix_VxV& F)const override{
        for(int i=0;i<6;++i)for(int j=0;j<6;++j)F(i,j)=motion_?motion_->jacobian(i,j):(i==j?1.:0.);
    }
    void OnTransitionNoise(KFMatrix_VxV& Q)const override{
        for(int i=0;i<6;++i)for(int j=0;j<6;++j)Q(i,j)=q_(i,j);
    }
    void OnGetObservationNoise(KFMatrix_OxO& R)const override{
        for(int i=0;i<N;++i)for(int j=0;j<N;++j)R(i,j)=r_(i,j);
    }
    void OnGetObservationsAndDataAssociation(vector_KFArray_OBS& z,std::vector<int>& association,
          const vector_KFArray_OBS&,const KFMatrix&,const std::vector<std::size_t>&,const KFMatrix_OxO&)override{
        association.clear();z.clear();
        if(observation_){z.resize(1);for(int i=0;i<N;++i)z[0][i]=0.;}
    }
    void OnObservationModel(const std::vector<std::size_t>&,vector_KFArray_OBS& out)const override{
        out.resize(1);for(int i=0;i<N;++i)out[0][i]=0.;
        if(!observation_)return; // no fabricated observation; z is empty on prediction-only
        auto o=linearize();
        for(int i=0;i<N;++i)out[0][i]=-o.residual(i);
        for(auto row:reference_->periodic_rows)out[0][row]=-reference_->residual(row)+
            std::remainder(reference_->residual(row)-o.residual(row),tau);
    }
    void OnObservationJacobians(std::size_t,KFMatrix_OxV& H,KFMatrix_OxF&)const override{
        if(!observation_){for(int i=0;i<N;++i)for(int j=0;j<6;++j)H(i,j)=0.;return;}
        const auto o=linearize();for(int i=0;i<N;++i)for(int j=0;j<6;++j)H(i,j)=o.jacobian(i,j);
    }
private:
    PlanarState state()const{PlanarState x;for(int i=0;i<6;++i)x(i)=this->m_xkk[i];return x;}
    LinearizedObservation linearize()const{
        auto o=(*observation_)(state());
        if(!o||!valid_observation(*o,N)||o->periodic_rows!=reference_->periodic_rows)
            throw InvalidObservation("invalid observation at MRPT iterate");
        return std::move(*o);
    }
    const MotionPrediction* motion_;
    PlanarCovariance q_;
    const ObservationFunction* observation_;
    const LinearizedObservation* reference_;
    Eigen::MatrixXd r_;
};
class Gaussian final:public IPlanarFilter{
public:
    explicit Gaussian(unsigned n):iterations_(n){}
    const char* name()const noexcept override{return iterations_>1?"mrpt_iekf":"mrpt_ekf";}
    bool supports_dimension(std::size_t n)const noexcept override{return n>=1&&n<=3;}
    bool supports_innovation()const noexcept override{return true;}
    Status predict(PlanarState& x,PlanarCovariance& p,const MotionFunction& fn,const PlanarCovariance& q)const override{
        if(!x.allFinite()||!spd(p)||!q.allFinite()||!q.isApprox(q.transpose(),1e-10))return Status::numerical_failure;
        Eigen::LDLT<PlanarCovariance> llt(q);
        if(llt.info()!=Eigen::Success||!llt.isPositive())return Status::numerical_failure;
        const auto motion=fn(x);
        if(!motion.state.allFinite()||!motion.jacobian.allFinite())return Status::numerical_failure;
        if(q.isZero(0.)&&motion.state.isApprox(x,0.)&&motion.jacobian.isIdentity(0.))return Status::ok;
        try{
            Cycle<1> cycle(x,p,&motion,q,nullptr,nullptr,Eigen::MatrixXd::Identity(1,1),1);
            return cycle.run(x,p);
        }catch(const std::exception&){return Status::numerical_failure;}
    }
    InnovationQuery innovation(const PlanarState& x,const PlanarCovariance& p,const ObservationFunction& fn,const Eigen::MatrixXd& r)const override{
        if(!valid_r(r))return {Status::invalid_measurement,{}};
        if(!x.allFinite()||!spd(p))return {Status::numerical_failure,{}};
        auto o=fn(x);if(!o||!valid_observation(*o,r.rows()))return {Status::invalid_measurement,{}};
        // Gating uses prior linearization, never posterior iterates.
        return make_innovation_statistics(o->residual,o->jacobian*p*o->jacobian.transpose()+r,InnovationKind::linearized_gaussian);
    }
    Status correct(PlanarState& x,PlanarCovariance& p,const ObservationFunction& fn,const Eigen::MatrixXd& r)const override{
        if(!supports_dimension(static_cast<std::size_t>(r.rows()))||r.rows()!=r.cols())return Status::unsupported;
        if(!valid_r(r))return Status::invalid_measurement;
        if(!x.allFinite()||!spd(p))return Status::numerical_failure;
        auto o=fn(x);if(!o||!valid_observation(*o,r.rows()))return Status::invalid_measurement;
        try{
            switch(r.rows()){
                case 1:return update<1>(x,p,fn,*o,r);
                case 2:return update<2>(x,p,fn,*o,r);
                case 3:return update<3>(x,p,fn,*o,r);
                default:return Status::unsupported;
            }
        }catch(const InvalidObservation&){return Status::invalid_measurement;}
        catch(const std::exception&){return Status::numerical_failure;}
    }
private:
    template<int N>Status update(PlanarState& x,PlanarCovariance& p,const ObservationFunction& fn,const LinearizedObservation& o,const Eigen::MatrixXd& r)const{
        Cycle<N> cycle(x,p,nullptr,PlanarCovariance::Zero(),&fn,&o,r,iterations_);
        return cycle.run(x,p);
    }
    unsigned iterations_;
};
}
#ifdef LIBODOM_MRPT_IEKF
std::unique_ptr<const IPlanarFilter> make_mrpt_iekf(unsigned iterations){
    if(iterations<2||iterations>10)throw std::invalid_argument("MRPT IEKF iterations must be 2..10");
    return std::make_unique<Gaussian>(iterations);
}
Status register_mrpt_iekf(BackendRegistry& registry,unsigned iterations,PlanarOptions o,PlanarModelRegistry m){
    if(iterations<2||iterations>10)return Status::invalid_configuration;
    auto factory=[iterations,o,m]{return std::make_unique<PlanarEstimator>(make_mrpt_iekf(iterations),o,m);};
    return registry.add({"mrpt.iekf",BackendFamily::recursive_gaussian,planar_state_layout,false,true,false,factory()->capabilities()},factory);
}
#else
std::unique_ptr<const IPlanarFilter> make_mrpt_ekf(){return std::make_unique<Gaussian>(1);}
Status register_mrpt_ekf(BackendRegistry& registry,PlanarOptions o,PlanarModelRegistry m){
    auto factory=[o,m]{return std::make_unique<PlanarEstimator>(make_mrpt_ekf(),o,m);};
    return registry.add({"mrpt.ekf",BackendFamily::recursive_gaussian,planar_state_layout,false,true,false,factory()->capabilities()},factory);
}
#endif
}
