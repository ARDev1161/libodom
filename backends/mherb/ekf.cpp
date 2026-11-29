#include "odom/planar_estimator.hpp"
#include <kalman/ExtendedKalmanFilter.hpp>
#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>
namespace odom {
namespace {
using State=Kalman::Vector<double,6>;
using Ekf=Kalman::ExtendedKalmanFilter<State>;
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
    if(!x.allFinite()||!p.allFinite())return false;
    Eigen::SelfAdjointEigenSolver<PlanarCovariance> eig(p,Eigen::EigenvaluesOnly);
    return eig.info()==Eigen::Success&&eig.eigenvalues().minCoeff()>=-1e-10*std::max(1.,p.diagonal().cwiseAbs().maxCoeff());
}
Status extract(const Ekf& ekf,PlanarState& x,PlanarCovariance& p){
    PlanarState next=ekf.getState();
    PlanarCovariance cov=.5*(ekf.getCovariance()+ekf.getCovariance().transpose());
    if(!valid_posterior(next,cov))return Status::numerical_failure;
    x=next;p=cov;return Status::ok;
}
template<int N>
Status update(Ekf& ekf,PlanarState& x,PlanarCovariance& p,const LinearizedObservation& o,const Eigen::MatrixXd& r){
    Observation<N> model(x,o,r);
    Kalman::Vector<double,N> zero;zero.setZero();
    ekf.update(model,zero);
    return extract(ekf,x,p);
}
class MherbEkf final:public IPlanarFilter{
public:
    const char* name()const noexcept override{return "mherb_ekf";}
    Status accept_gaussian_posterior(const GaussianPosterior& p)const override{
        if(p.layout!=planar_state_layout||p.reference_frame.empty())return Status::invalid_configuration;
        if(!p.covariance.isApprox(p.covariance.transpose(),1e-10)||
           !valid_posterior(p.mean,p.covariance))return Status::numerical_failure;
        return Status::ok;
    }
    bool supports_dimension(std::size_t n)const noexcept override{return n>=1&&n<=3;}
    Status predict(PlanarState& x,PlanarCovariance& p,const MotionFunction& fn,const PlanarCovariance& q)const override{
        if(!valid_posterior(x,p)||!q.allFinite())return Status::numerical_failure;
        const auto motion=fn(x);
        if(!motion.state.allFinite()||!motion.jacobian.allFinite())return Status::numerical_failure;
        Ekf ekf;ekf.init(State(x));ekf.setCovariance(p);
        System system(fn,q);ekf.predict(system);
        return extract(ekf,x,p);
    }
    bool supports_innovation()const noexcept override{return true;}
    InnovationQuery innovation(const PlanarState& x,const PlanarCovariance& p,const ObservationFunction& fn,const Eigen::MatrixXd& r)const override{
        if(!supports_dimension(static_cast<std::size_t>(r.rows()))||r.rows()!=r.cols())return {};
        auto o=fn(x);
        if(!o||o->residual.size()!=r.rows()||o->jacobian.rows()!=r.rows()||o->jacobian.cols()!=6)return {Status::invalid_measurement,{}};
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
        Ekf ekf;ekf.init(State(x));ekf.setCovariance(p);
        switch(r.rows()){
            case 1:return update<1>(ekf,x,p,*o,r);
            case 2:return update<2>(ekf,x,p,*o,r);
            case 3:return update<3>(ekf,x,p,*o,r);
            default:return Status::unsupported;
        }
    }
};
}
std::unique_ptr<const IPlanarFilter> make_mherb_ekf(){return std::make_unique<MherbEkf>();}
}
