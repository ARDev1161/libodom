#include "odom/backends/mherb.hpp"
#include <kalman/SquareRootExtendedKalmanFilter.hpp>
#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>
namespace odom {
namespace {
using State=Kalman::Vector<double,6>;
using Ekf=Kalman::SquareRootExtendedKalmanFilter<State>;
class System final:public Kalman::LinearizedSystemModel<State>{
public:
    System(const MotionFunction& fn,const PlanarCovariance& q):fn_(fn){setCovariance(q);}
    State f(const State& x,const Control&)const override{return fn_(x).state;}
protected:
    void updateJacobians(const State& x,const Control&)override{F=fn_(x).jacobian;}
private:
    const MotionFunction& fn_;
};
template<int N>
class Observation final:public Kalman::LinearizedMeasurementModel<State,Kalman::Vector<double,N>>{
    using Z=Kalman::Vector<double,N>;
public:
    Observation(const PlanarState& reference,const LinearizedObservation& o,const Eigen::MatrixXd& r)
        :reference_(reference),residual_(o.residual){this->H=o.jacobian;this->setCovariance(r);}
    Z h(const State& x)const override{
        // EKF local affine chart: z=0, h(x0)=-innovation, dh/dx=H.
        // Angular innovation has already been wrapped by the measurement model.
        return this->H*(x-reference_)-residual_;
    }
private:
    PlanarState reference_;
    Z residual_;
};
bool valid_posterior(const PlanarState& x,const PlanarCovariance& p){
    return x.allFinite()&&p.allFinite()&&p.isApprox(p.transpose(),1e-10)&&
        Eigen::LLT<PlanarCovariance>(p).info()==Eigen::Success;
}
Status extract(const Ekf& ekf,PlanarState& x,PlanarCovariance& p){
    if(ekf.getCovarianceSquareRoot().info()!=Eigen::Success)return Status::numerical_failure;
    PlanarState next=ekf.getState();
    PlanarCovariance cov=.5*(ekf.getCovariance()+ekf.getCovariance().transpose());
    if(!valid_posterior(next,cov))return Status::numerical_failure;
    x=next;p=cov;return Status::ok;
}
template<int N>
Status update(Ekf& ekf,PlanarState& x,PlanarCovariance& p,const LinearizedObservation& o,const Eigen::MatrixXd& r){
    // Upstream uses QR for prediction/innovation but reconstructs and
    // refactorizes P-KHP on update; inspect the reported root and posterior.
    Observation<N> model(x,o,r);
    Kalman::Vector<double,N> zero;zero.setZero();
    ekf.update(model,zero);
    return extract(ekf,x,p);
}
class MherbSrEkf final:public IPlanarFilter{
public:
    const char* name()const noexcept override{return "mherb_sr_ekf";}
    bool supports_dimension(std::size_t n)const noexcept override{return n>=1&&n<=3;}
    Status predict(PlanarState& x,PlanarCovariance& p,const MotionFunction& fn,const PlanarCovariance& q)const override{
        if(!valid_posterior(x,p)||!q.allFinite())return Status::numerical_failure;
        const auto motion=fn(x);
        if(!motion.state.allFinite()||!motion.jacobian.allFinite())return Status::numerical_failure;
        if(!q.isApprox(q.transpose(),1e-10))return Status::numerical_failure;
        if(q.isZero(0.)&&motion.state.isApprox(x,0.)&&motion.jacobian.isIdentity(0.))return Status::ok;
        // Upstream Cholesky noise path needs SPD at nonzero dt; no jitter/fallback.
        if(Eigen::LLT<PlanarCovariance>(q).info()!=Eigen::Success)return Status::numerical_failure;
        Ekf ekf;ekf.init(State(x));if(!ekf.setCovariance(p))return Status::numerical_failure;
        System system(fn,q);ekf.predict(system);
        return extract(ekf,x,p);
    }
    bool supports_innovation()const noexcept override{return true;}
    InnovationQuery innovation(const PlanarState& x,const PlanarCovariance& p,const ObservationFunction& fn,const Eigen::MatrixXd& r)const override{
        if(!supports_dimension(static_cast<std::size_t>(r.rows()))||r.rows()!=r.cols())return {};
        auto o=fn(x);
        if(!o||o->residual.size()!=r.rows()||o->jacobian.rows()!=r.rows()||o->jacobian.cols()!=6)return {Status::invalid_measurement,{}};
        if(!valid_posterior(x,p)||!r.allFinite()||!r.isApprox(r.transpose(),1e-10)||Eigen::LLT<Eigen::MatrixXd>(r).info()!=Eigen::Success)
            return {Status::numerical_failure,{}};
        return make_innovation_statistics(o->residual,o->jacobian*p*o->jacobian.transpose()+r,InnovationKind::linearized_gaussian);
    }
    Status correct(PlanarState& x,PlanarCovariance& p,const ObservationFunction& fn,const Eigen::MatrixXd& r)const override{
        if(!supports_dimension(static_cast<std::size_t>(r.rows()))||r.rows()!=r.cols())return Status::unsupported;
        auto o=fn(x);
        if(!o||o->residual.size()!=r.rows()||o->jacobian.rows()!=r.rows()||o->jacobian.cols()!=6)return Status::unsupported;
        if(!o->jacobian.allFinite()||!o->residual.allFinite()||!r.allFinite()||!r.isApprox(r.transpose(),1e-10))return Status::invalid_measurement;
        Eigen::LLT<Eigen::MatrixXd> noise(r);if(noise.info()!=Eigen::Success)return Status::invalid_measurement;
        if(!valid_posterior(x,p))return Status::numerical_failure;
        Eigen::MatrixXd s=o->jacobian*p*o->jacobian.transpose()+r;
        if(!s.allFinite())return Status::numerical_failure;
        Eigen::LLT<Eigen::MatrixXd> innovation(s);if(innovation.info()!=Eigen::Success)return Status::numerical_failure;
        Ekf ekf;ekf.init(State(x));if(!ekf.setCovariance(p))return Status::numerical_failure;
        switch(r.rows()){
            case 1:return update<1>(ekf,x,p,*o,r);
            case 2:return update<2>(ekf,x,p,*o,r);
            case 3:return update<3>(ekf,x,p,*o,r);
            default:return Status::unsupported;
        }
    }
};
}
std::unique_ptr<const IPlanarFilter> make_mherb_sr_ekf(){return std::make_unique<MherbSrEkf>();}
Status register_mherb_sr_ekf(BackendRegistry& r,PlanarOptions o,PlanarModelRegistry m){
    auto factory=[o,m]{return std::make_unique<PlanarEstimator>(make_mherb_sr_ekf(),o,m);};
    return r.add({"mherb.sr_ekf",BackendFamily::recursive_gaussian,planar_state_layout,false,true,false,factory()->capabilities()},factory);
}
}
