#include "odom/backends/mherb.hpp"
#include <kalman/UnscentedKalmanFilter.hpp>
#include <Eigen/Cholesky>
#include <cmath>
#include <limits>
namespace odom {
namespace {
using State=Kalman::Vector<double,6>;
constexpr double pi=3.14159265358979323846;
class Ukf final:public Kalman::UnscentedKalmanFilter<State>{
public:
#ifdef LIBODOM_MHERB_CKF
    // lambda=0, gamma=sqrt(n), zero central mean AND covariance weight.
    // The upstream sigma rule is exactly third-degree spherical-radial cubature.
    Ukf():Kalman::UnscentedKalmanFilter<State>(1.,0.,0.){}
#endif
    // Upstream update consumes cached sigma points. Regenerate from the current
    // posterior for every independent correction, including same-time updates.
    bool refresh(){return computeSigmaPoints();}
    template<class Z> InnovationQuery moments(const Kalman::MeasurementModel<State,Z>& model){
        SigmaPoints<Z> points;
        const Z predicted=this->template computeMeasurementPrediction<Z,Kalman::StandardBase>(model,points);
        Kalman::Covariance<Z> covariance;
        if(!this->template computeCovarianceFromSigmaPoints<Z>(predicted,points,model.getCovariance(),covariance))return {Status::numerical_failure,{}};
        return make_innovation_statistics(-predicted,covariance,InnovationKind::unscented_local_chart);
    }
    // Same upstream update operations, but verify innovation covariance before
    // gain and check outcomes. No second observation sigma-point evaluation.
    template<class Z> bool correct_checked(const Kalman::MeasurementModel<State,Z>& model){
        SigmaPoints<Z> points;
        const Z predicted=this->template computeMeasurementPrediction<Z,Kalman::StandardBase>(model,points);
        Kalman::Covariance<Z> covariance;
        if(!predicted.allFinite()||!points.allFinite()||
           !this->template computeCovarianceFromSigmaPoints<Z>(predicted,points,model.getCovariance(),covariance)||
           !covariance.allFinite()||!covariance.isApprox(covariance.transpose(),1e-10)||
           Eigen::LLT<Kalman::Covariance<Z>>(covariance).info()!=Eigen::Success)return false;
        KalmanGain<Z> gain;
        if(!this->template computeKalmanGain<Z>(predicted,points,covariance,gain)||!gain.allFinite())return false;
        x-=gain*predicted;
        return x.allFinite()&&this->template updateStateCovariance<Z>(gain,covariance);
    }
};
bool positive_covariance(const PlanarCovariance& p){
    if(!p.allFinite()||!p.isApprox(p.transpose(),1e-10))return false;
    Eigen::LLT<PlanarCovariance> llt(p);return llt.info()==Eigen::Success;
}
Status extract(const Ukf& f,PlanarState& x,PlanarCovariance& p){
    PlanarState next=f.getState();
    PlanarCovariance cov=.5*(f.getCovariance()+f.getCovariance().transpose());
    if(!next.allFinite()||!positive_covariance(cov))return Status::numerical_failure;
    x=next;p=cov;return Status::ok;
}
class System final:public Kalman::SystemModel<State>{
public:
    System(const MotionFunction& fn,const PlanarCovariance& q):fn_(fn){setCovariance(q);}
    State f(const State& x,const Control&)const override{
        const auto prediction=fn_(x);
        if(!prediction.state.allFinite()){valid=false;return x;}
        return prediction.state;
    }
    mutable bool valid=true;
private:
    const MotionFunction& fn_;
};
template<int N>
class Observation final:public Kalman::MeasurementModel<State,Kalman::Vector<double,N>>{
    using Z=Kalman::Vector<double,N>;
public:
    Observation(const ObservationFunction& fn,const LinearizedObservation& reference,const Eigen::MatrixXd& r)
        :fn_(fn),reference_(reference){this->setCovariance(r);}
    Z h(const State& x)const override{
        auto o=fn_(x);
        if(!o||o->residual.size()!=N||!o->residual.allFinite()||o->periodic_rows!=reference_.periodic_rows){
            valid=false;return Z::Zero();
        }
        Z result=-o->residual;
        for(auto row:reference_.periodic_rows){
            // Continuous local chart around the reference innovation.
            result(row)=-reference_.residual(row)+std::remainder(reference_.residual(row)-o->residual(row),2.*pi);
        }
        return result;
    }
    mutable bool valid=true;
private:
    const ObservationFunction& fn_;
    const LinearizedObservation& reference_;
};
template<int N>
InnovationQuery innovation_impl(Ukf& f,const ObservationFunction& fn,const LinearizedObservation& o,const Eigen::MatrixXd& r){
    using Z=Kalman::Vector<double,N>;
    Observation<N> model(fn,o,r);
    auto result=f.moments<Z>(model);
    if(!model.valid)return {Status::invalid_measurement,{}};
    return result;
}
template<int N>
Status correct_impl(Ukf& f,PlanarState& x,PlanarCovariance& p,const ObservationFunction& fn,
                    const LinearizedObservation& o,const Eigen::MatrixXd& r){
    Observation<N> model(fn,o,r);
    const bool ok=f.template correct_checked<Kalman::Vector<double,N>>(model);
    if(!model.valid)return Status::invalid_measurement;
    if(!ok)return Status::numerical_failure;
    return extract(f,x,p);
}
class MherbUkf final:public IPlanarFilter{
public:
    const char* name()const noexcept override{
#ifdef LIBODOM_MHERB_CKF
        return "cubature_ckf";
#else
        return "mherb_ukf";
#endif
    }
    Status accept_gaussian_posterior(const GaussianPosterior& p)const override{
        if(p.layout!=planar_state_layout||p.reference_frame.empty())return Status::invalid_configuration;
        if(!p.mean.allFinite()||!positive_covariance(p.covariance)||
           std::sqrt(6.*p.covariance(2,2))>=pi)return Status::numerical_failure;
        return Status::ok;
    }
    bool supports_dimension(std::size_t n)const noexcept override{return n>=1&&n<=3;}
    Status predict(PlanarState& x,PlanarCovariance& p,const MotionFunction& fn,const PlanarCovariance& q)const override{
        if(!x.allFinite()||!positive_covariance(p)||!q.allFinite()||!q.isApprox(q.transpose(),1e-10))return Status::numerical_failure;
        Eigen::LDLT<PlanarCovariance> process(q);
        if(process.info()!=Eigen::Success||!process.isPositive())return Status::numerical_failure;
        // Local Gaussian angle chart: reject overly broad yaw sigma-point spread.
        if(std::sqrt(6.*p(2,2))>=pi)return Status::numerical_failure;
        Ukf f;f.init(State(x));f.setCovariance(p);
        System system(fn,q);f.predict(system);
        if(!system.valid)return Status::numerical_failure;
        return extract(f,x,p);
    }
    bool supports_innovation()const noexcept override{return true;}
    InnovationQuery innovation(const PlanarState& x,const PlanarCovariance& p,const ObservationFunction& fn,const Eigen::MatrixXd& r)const override{
        if(!supports_dimension(static_cast<std::size_t>(r.rows()))||r.rows()!=r.cols())return {};
        if(!r.allFinite()||!r.isApprox(r.transpose(),1e-10)||Eigen::LLT<Eigen::MatrixXd>(r).info()!=Eigen::Success)return {Status::invalid_measurement,{}};
        auto o=fn(x);
        if(!o||o->residual.size()!=r.rows()||o->jacobian.rows()!=r.rows()||o->jacobian.cols()!=6||!o->residual.allFinite()||!o->jacobian.allFinite())return {Status::invalid_measurement,{}};
        if(!x.allFinite()||!positive_covariance(p))return {Status::numerical_failure,{}};
        for(auto row:o->periodic_rows){
            if(row>=static_cast<std::size_t>(r.rows()))return {Status::invalid_measurement,{}};
            const double variance=(o->jacobian.row(row)*p*o->jacobian.row(row).transpose())(0,0);
            if(!std::isfinite(variance)||variance<0.||std::sqrt(6.*variance)>=pi)return {Status::numerical_failure,{}};
        }
        Ukf f;f.init(State(x));f.setCovariance(p);
        if(!f.refresh())return {Status::numerical_failure,{}};
        switch(r.rows()){
            case 1:return innovation_impl<1>(f,fn,*o,r);
            case 2:return innovation_impl<2>(f,fn,*o,r);
            case 3:return innovation_impl<3>(f,fn,*o,r);
            default:return {};
        }
    }
    Status correct(PlanarState& x,PlanarCovariance& p,const ObservationFunction& fn,const Eigen::MatrixXd& r)const override{
        if(!supports_dimension(static_cast<std::size_t>(r.rows()))||r.rows()!=r.cols())return Status::unsupported;
        auto o=fn(x);
        if(!o||o->residual.size()!=r.rows()||o->jacobian.rows()!=r.rows()||o->jacobian.cols()!=6)return Status::unsupported;
        if(!o->residual.allFinite()||!o->jacobian.allFinite()||!r.allFinite()||!r.isApprox(r.transpose(),1e-10))return Status::invalid_measurement;
        Eigen::LLT<Eigen::MatrixXd> noise(r);if(noise.info()!=Eigen::Success)return Status::invalid_measurement;
        if(!x.allFinite()||!positive_covariance(p))return Status::numerical_failure;
        for(auto row:o->periodic_rows){
            if(row>=static_cast<std::size_t>(r.rows()))return Status::invalid_measurement;
            const double variance=(o->jacobian.row(row)*p*o->jacobian.row(row).transpose())(0,0);
            if(!std::isfinite(variance)||variance<0.||std::sqrt(6.*variance)>=pi)return Status::numerical_failure;
        }
        Ukf f;f.init(State(x));f.setCovariance(p);
        if(!f.refresh())return Status::numerical_failure;
        switch(r.rows()){
            case 1:return correct_impl<1>(f,x,p,fn,*o,r);
            case 2:return correct_impl<2>(f,x,p,fn,*o,r);
            case 3:return correct_impl<3>(f,x,p,fn,*o,r);
            default:return Status::unsupported;
        }
    }
};
}
#ifdef LIBODOM_MHERB_CKF
std::unique_ptr<const IPlanarFilter> make_cubature_ckf(){return std::make_unique<MherbUkf>();}
Status register_cubature_ckf(BackendRegistry& r,PlanarOptions o,PlanarModelRegistry m){
    auto factory=[o,m]{return std::make_unique<PlanarEstimator>(make_cubature_ckf(),o,m);};
    return r.add({"cubature.ckf",BackendFamily::recursive_gaussian,planar_state_layout,false,true,false,factory()->capabilities()},factory);
}
#else
std::unique_ptr<const IPlanarFilter> make_mherb_ukf(){return std::make_unique<MherbUkf>();}
Status register_mherb_ukf(BackendRegistry& r,PlanarOptions o,PlanarModelRegistry m){
    auto factory=[o,m]{return std::make_unique<PlanarEstimator>(make_mherb_ukf(),o,m);};
    auto capabilities=factory()->capabilities();
    return r.add({"mherb.ukf",BackendFamily::recursive_gaussian,"planar6",false,true,false,capabilities},factory);
}
#endif
}
