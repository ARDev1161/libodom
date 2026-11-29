#include "window.hpp"
#include <gtsam/nonlinear/IncrementalFixedLagSmoother.h>
#include <gtsam/nonlinear/NoiseModelFactorN.h>
#include <gtsam/slam/PriorFactor.h>
#include <Eigen/Cholesky>
#include <Eigen/Geometry>
#include <cmath>
#include <limits>
#include <map>
#include <stdexcept>
#ifdef LIBODOM_GRAPH_TEST_DIAGNOSTICS
#include <iostream>
#endif
namespace odom::graph {
namespace {
constexpr double pi=3.14159265358979323846;
constexpr std::uint64_t epoch_limit_ns=604800000000000ULL; // 7 days
constexpr std::uint64_t update_limit=100000000ULL;
std::uint64_t distance(Stamp hi,Stamp lo){
    return static_cast<std::uint64_t>(hi)-static_cast<std::uint64_t>(lo);
}
double seconds(std::uint64_t ns){return static_cast<double>(ns)*1e-9;}
bool spd(const PlanarCovariance& p){
    return p.allFinite()&&p.isApprox(p.transpose(),1e-9)&&Eigen::LLT<PlanarCovariance>(p).info()==Eigen::Success;
}
bool valid_x(const PlanarState& x){return x.allFinite()&&x.cwiseAbs().maxCoeff()<1e10;}
gtsam::ISAM2Params parameters(){
    gtsam::ISAM2Params p;p.findUnusedFactorSlots=true;p.relinearizeSkip=1;
    p.relinearizeThreshold=.001;return p;
}
class MotionFactor final:public gtsam::NoiseModelFactorN<gtsam::Vector6,gtsam::Vector6>{
    using Base=gtsam::NoiseModelFactorN<gtsam::Vector6,gtsam::Vector6>;
public:
    MotionFactor(gtsam::Key a,gtsam::Key b,std::shared_ptr<const IMotionModel> motion,
                 double dt,const PlanarCovariance& q):
        Base(gtsam::noiseModel::Gaussian::Covariance(q),a,b),motion_(std::move(motion)),dt_(dt){}
    gtsam::Vector evaluateError(const gtsam::Vector6& a,const gtsam::Vector6& b,
                                gtsam::OptionalMatrixType H1=nullptr,gtsam::OptionalMatrixType H2=nullptr)const override{
        const auto m=motion_->transition(a,dt_);
        if(!valid_x(a)||!valid_x(b)||!valid_x(m.state)||!m.jacobian.allFinite()||
           std::abs(m.state(2)-a(2))>=pi||std::abs(b(2)-m.state(2))>=pi)
            throw std::domain_error("motion factor left local angular chart");
        if(H1)*H1=-m.jacobian;
        if(H2)*H2=PlanarCovariance::Identity();
        return b-m.state; // unwrapped local heading, no artificial 2*pi motion
    }
    gtsam::NonlinearFactor::shared_ptr clone()const override{return std::make_shared<MotionFactor>(*this);}
private:
    std::shared_ptr<const IMotionModel> motion_;
    double dt_;
};
}
RelativePrediction relative_prediction(const PlanarState& a,const PlanarState& b){
    RelativePrediction out;
    const Eigen::Matrix2d R=Eigen::Rotation2Dd(-a(2)).toRotationMatrix();
    const Eigen::Vector2d delta=R*(b.head<2>()-a.head<2>());
    out.value<<delta,b(2)-a(2);
    out.first.setZero();out.second.setZero();
    out.first.block<2,2>(0,0)=-R;out.second.block<2,2>(0,0)=R;
    out.first(0,2)=delta.y();out.first(1,2)=-delta.x();
    out.first(2,2)=-1.;out.second(2,2)=1.;
    return out;
}
namespace {
class RelativeFactor final:public gtsam::NoiseModelFactorN<gtsam::Vector6,gtsam::Vector6>{
    using Base=gtsam::NoiseModelFactorN<gtsam::Vector6,gtsam::Vector6>;
public:
    RelativeFactor(gtsam::Key a,gtsam::Key b,const Eigen::Vector3d& z,const Eigen::Matrix3d& r):
        Base(gtsam::noiseModel::Gaussian::Covariance(r),a,b),z_(z){}
    gtsam::Vector evaluateError(const gtsam::Vector6& a,const gtsam::Vector6& b,
        gtsam::OptionalMatrixType H1=nullptr,gtsam::OptionalMatrixType H2=nullptr)const override{
        if(!valid_x(a)||!valid_x(b))throw std::domain_error("invalid relative state");
        const auto p=relative_prediction(a,b);
        Eigen::Vector3d error=p.value-z_;
        error(2)=std::remainder(error(2),2.*pi);
        if(!error.allFinite()||std::abs(error(2))>=pi-1e-6)
            throw std::domain_error("ambiguous relative angular residual");
        if(H1)*H1=p.first;if(H2)*H2=p.second;
        return error;
    }
    gtsam::NonlinearFactor::shared_ptr clone()const override{return std::make_shared<RelativeFactor>(*this);}
private:Eigen::Vector3d z_;
};
class ObservationFactor final:public gtsam::NoiseModelFactorN<gtsam::Vector6>{
    using Base=gtsam::NoiseModelFactorN<gtsam::Vector6>;
public:
    ObservationFactor(gtsam::Key key,ObservationFunction fn,const Eigen::MatrixXd& r):
        Base(gtsam::noiseModel::Gaussian::Covariance(r),key),fn_(std::move(fn)),n_(r.rows()){}
    gtsam::Vector evaluateError(const gtsam::Vector6& x,gtsam::OptionalMatrixType H=nullptr)const override{
        auto o=fn_(x);
        if(!o||o->residual.size()!=n_||o->jacobian.rows()!=n_||o->jacobian.cols()!=6||
           !o->residual.allFinite()||!o->jacobian.allFinite())throw std::domain_error("invalid graph observation");
        // Shared model returns z-h(x) and derivative of h(x).
        // GTSAM error is h(x)-z, whose derivative is +H.
        if(H)*H=o->jacobian;
        return -o->residual;
    }
    gtsam::NonlinearFactor::shared_ptr clone()const override{return std::make_shared<ObservationFactor>(*this);}
private:
    ObservationFunction fn_;
    Eigen::Index n_;
};
}
struct Window::Data {
    gtsam::IncrementalFixedLagSmoother smoother;
    std::map<Stamp,gtsam::Key> keys;
    Stamp origin{};
    std::uint64_t next_key{};
    State latest;
    explicit Data(Stamp lag):smoother(seconds(lag),parameters()){}
    Query read(Stamp t)const{
        auto it=keys.find(t);if(it==keys.end())return {Status::history_unavailable,{}};
        const auto x=smoother.calculateEstimate<gtsam::Vector6>(it->second);
        const gtsam::Matrix raw=smoother.marginalCovariance(it->second);
        if(raw.rows()!=6||raw.cols()!=6||!valid_x(x))return {Status::numerical_failure,{}};
        const PlanarCovariance p=.5*(raw+raw.transpose());
        if(!spd(p))return {Status::numerical_failure,{}};
        return {Status::ok,State{t,x,p}};
    }
    Status refresh(Stamp t,const GtsamWindowOptions& o){
        const auto& retained=smoother.timestamps();
        for(auto it=keys.begin();it!=keys.end();){
            if(!retained.count(it->second))it=keys.erase(it);else ++it;
        }
        if(keys.empty()||keys.size()!=retained.size()||keys.rbegin()->first!=t)return Status::numerical_failure;
        if(keys.size()>o.max_nodes||smoother.getFactors().size()>o.max_factor_slots)return Status::queue_overflow;
        auto q=read(t);if(q.status!=Status::ok)return q.status;
        latest=*q.state;return Status::ok;
    }
};
Window::Window(GtsamWindowOptions o,std::shared_ptr<const IMotionModel> motion):options_(o),motion_(std::move(motion)){
    if(o.lag_ns<10000000||o.lag_ns>10000000000LL||o.min_step_ns<100000||
       o.max_step_ns>100000000||o.min_step_ns>o.max_step_ns/2||o.max_step_ns>o.lag_ns||
       o.max_advance_ns<o.max_step_ns||o.max_advance_ns>5000000000LL||
       o.max_advance_ns/o.max_step_ns>256||o.max_nodes<2||o.max_nodes>1024||
       o.max_factor_slots<o.max_nodes||o.max_factor_slots>16384)
        throw std::invalid_argument("invalid GTSAM graph window limits");
    if(!motion_)motion_=make_constant_body_velocity_model();
    if(!motion_->state_layout()||std::string(motion_->state_layout())!=planar_state_layout)
        throw std::invalid_argument("incompatible graph motion layout");
}
Status Window::initialize(Stamp stamp,const PlanarState& x,const PlanarCovariance& p){
    if(data_)return Status::invalid_configuration;
    if(!valid_x(x)||!spd(p)||std::sqrt(6.*p(2,2))>=pi)return Status::invalid_configuration;
    try{
        auto next=std::make_shared<Data>(options_.lag_ns);next->origin=stamp;
        gtsam::NonlinearFactorGraph factors;gtsam::Values values;
        factors.addPrior(0,gtsam::Vector6(x),gtsam::noiseModel::Gaussian::Covariance(p));
        values.insert(0,gtsam::Vector6(x));
        next->smoother.update(factors,values,{{0,0.}});
        next->keys.emplace(stamp,0);next->next_key=1;
        auto status=next->refresh(stamp,options_);if(status!=Status::ok)return status;
        data_=std::move(next);return Status::ok;
    }catch(const std::exception& e){
#ifdef LIBODOM_GRAPH_TEST_DIAGNOSTICS
        std::cerr<<"GTSAM transaction exception: "<<e.what()<<'\n';
#endif
        return Status::numerical_failure;
    }
}
Status Window::append(Stamp stamp){
    if(!data_)return Status::uninitialized;
    const auto from=data_->latest.stamp;
    if(stamp<from)return Status::out_of_order;
    if(stamp==from)return Status::ok;
    const auto span=distance(stamp,from);
    if(span>std::uint64_t(options_.max_advance_ns)||distance(stamp,data_->origin)>epoch_limit_ns)return Status::time_gap;
    const std::uint64_t max_step=options_.max_step_ns,n=(span+max_step-1)/max_step;
    if(span/n<std::uint64_t(options_.min_step_ns))return Status::unsupported;
    if(data_->next_key+n>update_limit)return Status::queue_overflow;
    try{
        // GTSAM BayesTree copy ctor deep-clones clique topology, ISAM2Clique
        // deliberately does not copy solution pointers. Factors are immutable.
        auto next=std::make_shared<Data>(*data_);
        Stamp t=from;
        for(std::uint64_t i=0;i<n;++i){
            const auto step=span/n+(i<span%n?1:0);
            const auto dt=seconds(step);
            const auto prior=next->latest;
            auto prediction=motion_->transition(prior.x,dt);
            auto q=motion_->process_noise(prior.x,dt);
            if(!valid_x(prediction.state)||!prediction.jacobian.allFinite()||!spd(q)||
               std::abs(prediction.state(2)-prior.x(2))>=pi)return Status::numerical_failure;
            const auto old=next->keys.at(t),key=next->next_key++;
            t+=static_cast<Stamp>(step);
            gtsam::NonlinearFactorGraph factors;gtsam::Values values;
            factors.emplace_shared<MotionFactor>(old,key,motion_,dt,q);
            values.insert(key,gtsam::Vector6(prediction.state));
            next->smoother.update(factors,values,{{key,seconds(distance(t,next->origin))}});
            next->keys.emplace(t,key);
            auto status=next->refresh(t,options_);if(status!=Status::ok)return status;
        }
        data_=std::move(next);return Status::ok;
    }catch(const std::exception& e){
#ifdef LIBODOM_GRAPH_TEST_DIAGNOSTICS
        std::cerr<<"GTSAM transaction exception: "<<e.what()<<'\n';
#endif
        return Status::numerical_failure;
    }
}
Status Window::observe(Stamp stamp,ObservationFunction fn,const Eigen::MatrixXd& r){
    if(!data_)return Status::uninitialized;
    if(!data_->keys.count(stamp))return Status::history_unavailable;
    if(!fn||r.rows()<1||r.rows()>6||r.rows()!=r.cols()||!r.allFinite()||
       !r.isApprox(r.transpose(),1e-10)||Eigen::LLT<Eigen::MatrixXd>(r).info()!=Eigen::Success)
        return Status::invalid_measurement;
    try{
        auto prior=at(stamp);if(prior.status!=Status::ok||!prior.state)return prior.status;
        auto o=fn(prior.state->x);
        if(!o||o->residual.size()!=r.rows()||o->jacobian.rows()!=r.rows()||o->jacobian.cols()!=6||
           !o->residual.allFinite()||!o->jacobian.allFinite())return Status::invalid_measurement;
        auto next=std::make_shared<Data>(*data_);
        gtsam::NonlinearFactorGraph factors;
        factors.emplace_shared<ObservationFactor>(next->keys.at(stamp),std::move(fn),r);
        next->smoother.update(factors);
        auto status=next->refresh(data_->latest.stamp,options_);if(status!=Status::ok)return status;
        data_=std::move(next);return Status::ok;
    }catch(const std::exception& e){
#ifdef LIBODOM_GRAPH_TEST_DIAGNOSTICS
        std::cerr<<"GTSAM transaction exception: "<<e.what()<<'\n';
#endif
        return Status::numerical_failure;
    }
}
Status Window::observe_relative(const RelativeBasePose& z){
    if(!data_)return Status::uninitialized;
    if(z.start>=z.end)return Status::invalid_measurement;
    if(!data_->keys.count(z.start)||!data_->keys.count(z.end))return Status::history_unavailable;
    const auto& t=z.start_base_from_end_base;
    const double theta=std::atan2(2.*t.rotation_xyzw[3]*t.rotation_xyzw[2],1.-2.*t.rotation_xyzw[2]*t.rotation_xyzw[2]);
    const Eigen::Vector3d value(t.translation[0],t.translation[1],theta);
    const Eigen::Matrix3d r=Eigen::Map<const Eigen::Matrix<double,3,3,Eigen::RowMajor>>(z.covariance.data());
    if(!value.allFinite()||!r.allFinite()||!r.isApprox(r.transpose(),1e-10)||
       Eigen::LLT<Eigen::Matrix3d>(r).info()!=Eigen::Success)return Status::invalid_measurement;
    try{
        auto a=at(z.start),b=at(z.end);
        if(a.status!=Status::ok||!a.state)return a.status;
        if(b.status!=Status::ok||!b.state)return b.status;
        auto pred=relative_prediction(a.state->x,b.state->x);
        if(!pred.value.allFinite()||std::abs(std::remainder(pred.value(2)-theta,2.*pi))>=pi-1e-6)
            return Status::invalid_measurement;
        auto next=std::make_shared<Data>(*data_);
        gtsam::NonlinearFactorGraph factors;
        factors.emplace_shared<RelativeFactor>(next->keys.at(z.start),next->keys.at(z.end),value,r);
        next->smoother.update(factors);
        auto status=next->refresh(data_->latest.stamp,options_);if(status!=Status::ok)return status;
        data_=std::move(next);return Status::ok;
    }catch(const std::exception& ex){
#ifdef LIBODOM_GRAPH_TEST_DIAGNOSTICS
        std::cerr<<"GTSAM relative transaction exception: "<<ex.what()<<'\n';
#endif
        return Status::numerical_failure;
    }
}
Query Window::at(Stamp t)const{
    if(!data_)return {};
    if(t==data_->latest.stamp)return latest();
    try{return data_->read(t);}catch(const std::exception&){return {Status::numerical_failure,{}};}
}
Query Window::latest()const{return data_?Query{Status::ok,data_->latest}:Query{};}
std::optional<Stamp> Window::oldest()const noexcept{return data_?std::optional<Stamp>(data_->keys.begin()->first):std::nullopt;}
std::size_t Window::node_count()const noexcept{return data_?data_->keys.size():0;}
std::size_t Window::factor_slots()const noexcept{return data_?data_->smoother.getFactors().size():0;}
}
