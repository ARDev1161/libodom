#include "odom/backends/imm.hpp"
#include "odom/backends/mherb.hpp"
#include <Eigen/Dense>
#include <functional>
#include <iostream>
#include <stdexcept>
#include <cmath>
#include <ADEKF.h>
#include <BPIMM.h>
namespace odom {
namespace {
constexpr double pi=3.14159265358979323846;
struct Failure{Status status;};
void require(bool ok,Status s=Status::numerical_failure){if(!ok)throw Failure{s};}
void checked(Status s){if(s!=Status::ok)throw Failure{s};}
bool spd(const PlanarCovariance& p){
    return p.allFinite()&&p.cwiseAbs().maxCoeff()<1e12&&p.isApprox(p.transpose(),1e-9)&&
        Eigen::LLT<PlanarCovariance>(p).info()==Eigen::Success;
}
bool valid_state(const PlanarState& x,const PlanarCovariance& p){
    return x.allFinite()&&x.cwiseAbs().maxCoeff()<1e12&&spd(p);
}
struct Motion {const IMotionModel* model;};
template<class S> struct ModeFilter {
    using Covariance=PlanarCovariance;
    S mu;Covariance sigma;
    const IPlanarFilter* filter{};
    ModeFilter(const S& x,const Covariance& p):mu(x),sigma(p){}
    template<class Q>void predict(const Motion& m,const Q&,double dt){
        require(filter&&m.model&&valid_state(mu,sigma));
        const auto q=m.model->process_noise(mu,dt);
        MotionFunction fn=[&](const PlanarState& x){return m.model->transition(x,dt);};
        require(q.allFinite()&&q.isApprox(q.transpose(),1e-10));
        Eigen::LDLT<PlanarCovariance> ldlt(q);require(ldlt.info()==Eigen::Success&&ldlt.isPositive());
        checked(filter->predict(mu,sigma,fn,q));require(valid_state(mu,sigma));
    }
    template<class Model,class R,class Z>void update(double& log_likelihood,const Model& fn,const R& noise,const Z&){
        require(filter&&valid_state(mu,sigma));
        const Eigen::MatrixXd r=noise;
        auto q=filter->innovation(mu,sigma,fn,r);checked(q.status);require(bool(q.statistics));
        const auto& stats=*q.statistics;
        const Eigen::Index n=r.rows();
        require(stats.dimension==std::size_t(n)&&stats.covariance.size()==std::size_t(n*n));
        using Row=Eigen::Matrix<double,Eigen::Dynamic,Eigen::Dynamic,Eigen::RowMajor>;
        Eigen::MatrixXd innovation_cov=Eigen::Map<const Row>(stats.covariance.data(),n,n);
        Eigen::LLT<Eigen::MatrixXd> root(innovation_cov);require(root.info()==Eigen::Success);
        const Eigen::VectorXd diag=root.matrixL().toDenseMatrix().diagonal();
        const double logdet=2.*diag.array().log().sum();
        log_likelihood=-.5*(stats.nis+logdet+double(n)*std::log(2.*pi));
        require(std::isfinite(log_likelihood));
        checked(filter->correct(mu,sigma,fn,r));require(valid_state(mu,sigma));
    }
};
struct Snapshot final:IPlanarFilterState {
    std::array<PlanarState,2> x;
    std::array<PlanarCovariance,2> p;
    Eigen::Vector2d weights;
    bool measured{};
};
using Upstream=adekf::BPIMM<ModeFilter,PlanarState,PlanarCovariance,Motion,Motion>;
class Bank final:public Upstream{
public:
    Bank(const PlanarState& x,const PlanarCovariance& p,const Snapshot& saved,const IPlanarFilter* filter,Motion a,Motion b):
        Upstream(x,p,{PlanarCovariance::Zero(),PlanarCovariance::Zero()},a,b){
        addFilters({0,1});setStartProbabilities(saved.weights);
        // Reconstruction intentionally starts a correction-only cycle with
        // the last committed prior/posterior weights. No new transition.
        cs=saved.weights.transpose();
        for(std::size_t i=0;i<2;++i){auto& k=getFilter(i);k.mu=saved.x[i];k.sigma=saved.p[i];k.filter=filter;}
    }
    void align(double reference){
        require(std::isfinite(reference));
        for(std::size_t i=0;i<2;++i){
            auto& f=getFilter(i);require(valid_state(f.mu,f.sigma));
            const double delta=std::remainder(f.mu(2)-reference,2.*pi);
            // The bank is one local angular chart, not a global multimodal
            // orientation estimator. Reject ambiguous separated/wide modes.
            require(std::abs(delta)+std::sqrt(6.*f.sigma(2,2))<pi);
            f.mu(2)=reference+delta;
        }
        require(std::abs(getFilter(0).mu(2)-getFilter(1).mu(2))<pi);
    }
    void predict_only(double dt,const Eigen::Matrix2d& transition){
        setTransitionProbabilities(transition);
        interaction(); // upstream mixing, including between-mode covariance
        predict(dt);
        // Upstream only advances model_probabilities in update(). Promote the
        // already computed cs for prediction-only epochs; no new IMM recursion.
        model_probabilities=cs.transpose();
    }
    std::shared_ptr<const Snapshot> finish(double reference,bool measured,PlanarState& x,PlanarCovariance& p){
        align(reference);
        const auto& w=getModelProbabilities();
        require(w.size()==2&&w.allFinite()&&(w.array()>=0.).all()&&std::abs(w.sum()-1.)<1e-9);
        combination(); // upstream mixture mean and total covariance
        PlanarCovariance cov=.5*(sigma+sigma.transpose());
        require(valid_state(mu,cov));
        auto out=std::make_shared<Snapshot>();
        for(std::size_t i=0;i<2;++i){out->x[i]=getFilter(i).mu;out->p[i]=getFilter(i).sigma;}
        out->weights=w;out->measured=measured;x=mu;p=cov;return out;
    }
};
std::unique_ptr<const IMotionModel> make_motion(const ImmMotionMode& mode){
    auto n=mode.noise;
    if(mode.id.empty()||mode.id.size()>128||!std::isfinite(n.longitudinal)||!std::isfinite(n.lateral)||!std::isfinite(n.angular)||
       n.longitudinal<=0.||n.lateral<=0.||n.angular<=0.||n.longitudinal>1e6||n.lateral>1e6||n.angular>1e6)
        throw std::invalid_argument("invalid IMM mode");
    switch(mode.kind){
    case ImmMotionKind::constant_body_velocity:
        if(mode.ackermann||n.longitudinal!=n.lateral)throw std::invalid_argument("invalid constant-body mode");
        return make_constant_body_velocity_model(n.longitudinal,n.angular);
    case ImmMotionKind::omnidirectional:
        if(mode.ackermann)throw std::invalid_argument("unexpected Ackermann geometry");
        return make_omnidirectional_model(n);
    case ImmMotionKind::ackermann:
        if(!mode.ackermann)throw std::invalid_argument("missing Ackermann geometry");
        {auto a=*mode.ackermann;a.noise=n;return make_ackermann_model(a);}
    }
    throw std::invalid_argument("unknown IMM mode");
}
class Imm final:public IPlanarFilter{
public:
    explicit Imm(ImmOptions o):options_(std::move(o)),filter_(make_mherb_ekf()),
        modes_{{make_motion(options_.modes[0]),make_motion(options_.modes[1])}}{
        if(options_.modes[0].id==options_.modes[1].id||
           !std::isfinite(options_.rate_01)||!std::isfinite(options_.rate_10)||
           options_.rate_01<1e-6||options_.rate_10<1e-6||options_.rate_01>1000.||options_.rate_10>1000.||
           !std::isfinite(options_.initial_probability_0)||options_.initial_probability_0<=0.||options_.initial_probability_0>=1.)
            throw std::invalid_argument("invalid IMM transition probabilities");
    }
    const char* name()const noexcept override{return "imm_boxplus";}
    bool supports_dimension(std::size_t n)const noexcept override{return filter_->supports_dimension(n);}
    bool supports_mode_bank()const noexcept override{return true;}
    // A single Gaussian NIS would not be a calibrated predictive mixture gate.
    bool supports_innovation()const noexcept override{return false;}
    Status predict(PlanarState&,PlanarCovariance&,const MotionFunction&,const PlanarCovariance&)const override{return Status::unsupported;}
    Status correct(PlanarState&,PlanarCovariance&,const ObservationFunction&,const Eigen::MatrixXd&)const override{return Status::unsupported;}
    Status predict_with_state(PlanarState& x,PlanarCovariance& p,const MotionFunction&,const PlanarCovariance&,double dt,PlanarFilterState& state)const override{
        if(!std::isfinite(dt)||dt<=0.||dt>.050000001)return Status::invalid_configuration;
        try{
            auto prior=load(x,p,state);
            Bank b(x,p,prior,filter_.get(),{modes_[0].get()},{modes_[1].get()});
            b.align(x(2));
            // Exact two-state CTMC transition for elapsed dt (not event count).
            const double sum=options_.rate_01+options_.rate_10;
            const double change=-std::expm1(-sum*dt);
            const double p01=change*options_.rate_01/sum,p10=change*options_.rate_10/sum;
            Eigen::Matrix2d t;t<<1.-p01,p01,p10,1.-p10;
            require(t.allFinite()&&(t.array()>0.).all());
            b.predict_only(dt,t);state=b.finish(x(2),false,x,p);return Status::ok;
        }catch(const Failure& f){return f.status;}catch(const std::exception&){return Status::numerical_failure;}
    }
    Status correct_with_state(PlanarState& x,PlanarCovariance& p,const ObservationFunction& fn,const Eigen::MatrixXd& r,PlanarFilterState& state)const override{
        if(r.rows()!=r.cols()||!supports_dimension(r.rows())||!r.allFinite()||!r.isApprox(r.transpose(),1e-10)||
           Eigen::LLT<Eigen::MatrixXd>(r).info()!=Eigen::Success)return Status::invalid_measurement;
        try{
            auto prior=load(x,p,state);
            Bank b(x,p,prior,filter_.get(),{modes_[0].get()},{modes_[1].get()});
            b.align(x(2));const Eigen::VectorXd z=Eigen::VectorXd::Zero(r.rows());
            b.update(fn,r,z);state=b.finish(x(2),true,x,p);return Status::ok;
        }catch(const Failure& f){return f.status;}catch(const std::exception&){return Status::numerical_failure;}
    }
    std::optional<MotionModeDistribution> motion_modes(const PlanarFilterState& state)const override{
        auto s=dynamic_cast<const Snapshot*>(state.get());if(!s)return {};
        return MotionModeDistribution{{{options_.modes[0].id,s->weights(0)},{options_.modes[1].id,s->weights(1)}},s->measured};
    }
private:
    Snapshot load(const PlanarState& x,const PlanarCovariance& p,const PlanarFilterState& state)const{
        require(valid_state(x,p));
        if(state){
            auto s=dynamic_cast<const Snapshot*>(state.get());require(s,Status::invalid_configuration);
            return *s;
        }
        Snapshot s;s.x={x,x};s.p={p,p};s.weights<<options_.initial_probability_0,1.-options_.initial_probability_0;return s;
    }
    ImmOptions options_;
    std::unique_ptr<const IPlanarFilter> filter_;
    std::array<std::unique_ptr<const IMotionModel>,2> modes_;
};
}
Status register_boxplus_imm(BackendRegistry& registry,ImmOptions options,PlanarOptions p,PlanarModelRegistry m){
    try{
        auto factory=[options,p,m]{return std::make_unique<PlanarEstimator>(std::make_unique<Imm>(options),p,m);};
        return registry.add({"imm.boxplus",BackendFamily::multi_hypothesis,planar_state_layout,false,true,false,factory()->capabilities()},factory);
    }catch(const std::invalid_argument&){return Status::invalid_configuration;}
}
}
