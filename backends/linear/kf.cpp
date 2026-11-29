#include "odom/backends/linear.hpp"
#include <kalman/linear_filter.hpp>
#include <Eigen/Cholesky>
#include <cmath>
namespace odom {
namespace {
bool spd(const PlanarCovariance& p){return p.allFinite()&&p.isApprox(p.transpose(),1e-10)&&Eigen::LLT<PlanarCovariance>(p).info()==Eigen::Success;}
bool valid_r(const Eigen::MatrixXd& r){return r.rows()>=1&&r.rows()<=3&&r.rows()==r.cols()&&r.allFinite()&&r.isApprox(r.transpose(),1e-10)&&Eigen::LLT<Eigen::MatrixXd>(r).info()==Eigen::Success;}
bool valid_o(const LinearizedObservation& o,Eigen::Index n){return o.residual.size()==n&&o.jacobian.rows()==n&&o.jacobian.cols()==6&&o.residual.allFinite()&&o.jacobian.allFinite();}
class Linear final:public IPlanarFilter{
public:
    const char* name()const noexcept override{return "linear_kf";}
    const char* state_layout()const noexcept override{return reference_linear_state_layout;}
    bool supports_dimension(std::size_t n)const noexcept override{return n>=1&&n<=3;}
    bool supports_innovation()const noexcept override{return true;}
    Status predict(PlanarState& x,PlanarCovariance& p,const MotionFunction& fn,const PlanarCovariance& q)const override{
        if(!x.allFinite()||!spd(p)||!q.allFinite()||!q.isApprox(q.transpose(),1e-10))return Status::numerical_failure;
        Eigen::LDLT<PlanarCovariance> ldlt(q);if(ldlt.info()!=Eigen::Success||!ldlt.isPositive())return Status::numerical_failure;
        auto a=fn(x);
        if(!a.state.allFinite()||!a.jacobian.allFinite()||!a.state.isApprox(a.jacobian*x,1e-10))return Status::unsupported;
        using K=kalman::LinearFilter<6,1>;
        K k(a.jacobian,K::Observation::Zero(),q,K::MeasCov::Identity(),x,p);k.predict();
        return extract(k,x,p);
    }
    InnovationQuery innovation(const PlanarState& x,const PlanarCovariance& p,const ObservationFunction& fn,const Eigen::MatrixXd& r)const override{
        if(!valid_r(r))return {Status::invalid_measurement,{}};
        if(!x.allFinite()||!spd(p))return {Status::numerical_failure,{}};
        auto o=fn(x);if(!o||!valid_o(*o,r.rows()))return {Status::invalid_measurement,{}};
        return make_innovation_statistics(o->residual,o->jacobian*p*o->jacobian.transpose()+r,InnovationKind::linearized_gaussian);
    }
    Status correct(PlanarState& x,PlanarCovariance& p,const ObservationFunction& fn,const Eigen::MatrixXd& r)const override{
        if(!valid_r(r))return Status::invalid_measurement;
        if(!x.allFinite()||!spd(p))return Status::numerical_failure;
        auto o=fn(x);if(!o||!valid_o(*o,r.rows()))return Status::invalid_measurement;
        switch(r.rows()){case 1:return update<1>(x,p,*o,r);case 2:return update<2>(x,p,*o,r);case 3:return update<3>(x,p,*o,r);default:return Status::unsupported;}
    }
private:
    template<class K>static Status extract(const K& k,PlanarState& x,PlanarCovariance& p){
        if(!k.state().allFinite()||!spd(k.covariance()))return Status::numerical_failure;
        x=k.state();p=k.covariance();return Status::ok;
    }
    template<int N>static Status update(PlanarState& x,PlanarCovariance& p,const LinearizedObservation& o,const Eigen::MatrixXd& r){
        using K=kalman::LinearFilter<6,N>;
        const typename K::Observation H=o.jacobian;
        const typename K::Measurement z=o.residual+H*x; // nearest lifted angle, if periodic
        K k(PlanarCovariance::Identity(),H,PlanarCovariance::Zero(),r,x,p);
        if(!k.update(z))return Status::numerical_failure;
        return extract(k,x,p);
    }
};
}
Status register_linear_kf(BackendRegistry& r,FrameId base,PlanarOptions o){
    if(base.empty())return Status::invalid_configuration;
    try{
        auto factory=[o,base]{return std::make_unique<PlanarEstimator>(std::make_unique<Linear>(),o,PlanarModelRegistry{},nullptr,base);};
        return r.add({"linear.kf",BackendFamily::recursive_gaussian,reference_linear_state_layout,false,true,false,factory()->capabilities()},factory);
    }catch(const std::invalid_argument&){return Status::invalid_configuration;}
}
}
