#include "window.hpp"
#include <gtsam/nonlinear/IncrementalFixedLagSmoother.h>
#include <gtsam/nonlinear/NoiseModelFactorN.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/Marginals.h>
#include <set>
#include <tuple>
#include <algorithm>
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

namespace {
GtsamBatchResult batch(const GtsamBatchInput& input,const GtsamBatchOptions& o){
    auto fail=[](Status s){GtsamBatchResult r;r.status=s;return r;};
    if(o.reference_frame.empty()||o.max_step_ns<1000000||o.max_step_ns>100000000||
       o.min_step_ns<100000||o.min_step_ns>o.max_step_ns/2||o.max_nodes<2||o.max_nodes>8192||
       !o.max_observations||o.max_observations>32768||!o.max_iterations||o.max_iterations>200||
       !std::isfinite(o.linear_accel_noise)||o.linear_accel_noise<=0.||
       !std::isfinite(o.angular_accel_noise)||o.angular_accel_noise<=0.||
       !valid_x(input.initial_state)||!spd(input.initial_covariance)||
       std::sqrt(6.*input.initial_covariance(2,2))>=pi)
        return fail(Status::invalid_configuration);
    if(input.observations.size()>o.max_observations||input.sample_stamps.size()>o.max_nodes)
        return fail(Status::queue_overflow);
    if(input.observations.empty()&&input.sample_stamps.empty())return fail(Status::invalid_configuration);
    try{
        std::set<Stamp> stamps{input.initial_stamp};
        std::set<std::tuple<SourceId,std::uint64_t,std::uint64_t>> identities;
        std::set<std::tuple<std::string,std::uint64_t,std::uint64_t>> evidence;
        for(auto t:input.sample_stamps){
            if(t<input.initial_stamp)return fail(Status::invalid_measurement);
            stamps.insert(t);
        }
        for(const auto& m:input.observations){
            const auto& z=m.measurement;
            if(z.stamp<input.initial_stamp||(z.start_stamp&&(*z.start_stamp<input.initial_stamp||*z.start_stamp>=z.stamp))||
               z.source.id!=m.config.id||!z.source.generation||!m.config.enabled||
               m.config.target!=Target::local||m.config.reference_frame!=o.reference_frame)
                return fail(Status::invalid_measurement);
            if(!identities.emplace(z.source.id,z.source.generation,z.sequence).second)return fail(Status::duplicate);
            if(!valid_evidence_ids(z.evidence_ids))return fail(Status::invalid_measurement);
            for(const auto& id:z.evidence_ids)if(!evidence.emplace(id.stream,id.epoch,id.sequence).second)return fail(Status::duplicate);
            stamps.insert(z.stamp);if(z.start_stamp)stamps.insert(*z.start_stamp);
        }
        if(stamps.size()>o.max_nodes)return fail(Status::queue_overflow);
        // Offline input is one continuous declared segment, not a gap-repair
        // service. Limit both absolute duration and node count.
        if(distance(*stamps.rbegin(),input.initial_stamp)>epoch_limit_ns)return fail(Status::time_gap);
        std::shared_ptr<const IMotionModel> motion=make_constant_body_velocity_model(o.linear_accel_noise,o.angular_accel_noise);
        gtsam::NonlinearFactorGraph graph;gtsam::Values initial;
        std::map<Stamp,gtsam::Key> keys;
        Stamp t=input.initial_stamp;gtsam::Key key=0;PlanarState x=input.initial_state;
        graph.addPrior(key,gtsam::Vector6(x),gtsam::noiseModel::Gaussian::Covariance(input.initial_covariance));
        initial.insert(key,gtsam::Vector6(x));keys.emplace(t,key);
        for(auto target:stamps){
            if(target==t)continue;
            const auto span=distance(target,t),n=(span+std::uint64_t(o.max_step_ns)-1)/std::uint64_t(o.max_step_ns);
            if(span/n<std::uint64_t(o.min_step_ns))return fail(Status::unsupported);
            if(n>o.max_nodes-keys.size())return fail(Status::queue_overflow);
            for(std::uint64_t i=0;i<n;++i){
                const auto step=span/n+(i<span%n?1:0);
                const auto dt=seconds(step);
                auto q=motion->process_noise(x,dt);auto pred=motion->transition(x,dt);
                if(!spd(q)||!valid_x(pred.state)||!pred.jacobian.allFinite()||std::abs(pred.state(2)-x(2))>=pi)
                    return fail(Status::numerical_failure);
                graph.emplace_shared<MotionFactor>(key,key+1,motion,dt,q);
                x=pred.state;t+=static_cast<Stamp>(step);++key;
                initial.insert(key,gtsam::Vector6(x));keys.emplace(t,key);
            }
        }
        const auto models=default_planar_models();
        // Deterministic factor order independent of receipt ordering.
        std::vector<const ResolvedMeasurement*> ordered;
        for(const auto& m:input.observations)ordered.push_back(&m);
        std::sort(ordered.begin(),ordered.end(),[](const auto* a,const auto* b){
            const auto& x=a->measurement;const auto& y=b->measurement;
            return std::tie(x.stamp,x.source.id,x.source.generation,x.sequence)<std::tie(y.stamp,y.source.id,y.source.generation,y.sequence);
        });
        for(const auto* ptr:ordered){
            const auto& m=*ptr;const auto& z=m.measurement;const auto it=models.find(m.config.model);
            const bool relative=m.config.model==relative_pose_model;
            if(!relative&&(it==models.end()||!valid_planar_model(it->second)))return fail(Status::unsupported);
            const auto d=relative?relative_pose_descriptor():it->second.descriptor;
            if(!matches_descriptor(z,d)||(!relative&&m.config.rigid_mount==d.requires_mount_twist))
                return fail(Status::invalid_measurement);
            if(m.config.max_interval_ns&&z.start_stamp&&distance(z.stamp,*z.start_stamp)>std::uint64_t(*m.config.max_interval_ns))
                return fail(Status::time_gap);
            const auto n=d.residual_dimension;
            using Row=Eigen::Matrix<double,Eigen::Dynamic,Eigen::Dynamic,Eigen::RowMajor>;
            Eigen::MatrixXd r=Eigen::Map<const Row>(z.covariance.data(),n,n);
            auto cov_ok=[](const Eigen::MatrixXd& c){return c.allFinite()&&c.isApprox(c.transpose(),1e-10)&&Eigen::LLT<Eigen::MatrixXd>(c).info()==Eigen::Success;};
            if(!cov_ok(r))return fail(Status::invalid_measurement);
            if(m.config.uncertainty){
                auto adjusted=m.config.uncertainty->observation_covariance(m);
                if(!adjusted||adjusted->size()!=n*n)return fail(Status::invalid_measurement);
                r=Eigen::Map<const Row>(adjusted->data(),n,n);
            }
            if(!std::isfinite(m.config.noise_scale)||m.config.noise_scale<=0.||
               !std::isfinite(m.adaptive_noise_scale)||m.adaptive_noise_scale<1.)return fail(Status::invalid_measurement);
            r*=m.config.noise_scale*m.adaptive_noise_scale;
            if(!cov_ok(r))return fail(Status::invalid_measurement);
            const auto end=keys.at(z.stamp);
            if(relative){
                auto scaled=m;
                for(std::size_t i=0;i<n;++i)for(std::size_t j=0;j<n;++j)scaled.measurement.covariance[i*n+j]=r(i,j);
                auto normalized=normalize_relative_pose(scaled);
                if(normalized.status!=Status::ok||!normalized.pose)return fail(normalized.status);
                const auto& v=*normalized.pose;const auto& tf=v.start_base_from_end_base;
                Eigen::Vector3d value(tf.translation[0],tf.translation[1],
                    std::atan2(2.*tf.rotation_xyzw[3]*tf.rotation_xyzw[2],1.-2.*tf.rotation_xyzw[2]*tf.rotation_xyzw[2]));
                Eigen::Matrix3d q=Eigen::Map<const Eigen::Matrix<double,3,3,Eigen::RowMajor>>(v.covariance.data());
                graph.emplace_shared<RelativeFactor>(keys.at(*z.start_stamp),end,value,q);
            }else{
                ObservationFunction fn=[model=it->second,m](const PlanarState& x){return linearize_observation(model,m,x);};
                if(!fn(initial.at<gtsam::Vector6>(end)))return fail(Status::invalid_measurement);
                graph.emplace_shared<ObservationFactor>(end,std::move(fn),r);
            }
        }
        GtsamBatchResult out;
        out.initial_error=graph.error(initial);
        gtsam::LevenbergMarquardtParams params;params.setMaxIterations(static_cast<int>(o.max_iterations));
        params.setRelativeErrorTol(1e-9);params.setAbsoluteErrorTol(1e-9);
        gtsam::LevenbergMarquardtOptimizer opt(graph,initial,params);
        const auto solution=opt.optimize();out.iterations=opt.iterations();out.final_error=graph.error(solution);
        if(!std::isfinite(out.initial_error)||!std::isfinite(out.final_error)||
           out.final_error>out.initial_error+1e-9*std::max(1.,out.initial_error))return fail(Status::numerical_failure);
        std::unique_ptr<gtsam::Marginals> marginals;
        if(o.marginal_covariances)marginals=std::make_unique<gtsam::Marginals>(graph,solution);
        out.states.reserve(keys.size());
        for(const auto& item:keys){
            GtsamBatchState state;state.stamp=item.first;state.state=solution.at<gtsam::Vector6>(item.second);
            if(!valid_x(state.state))return fail(Status::numerical_failure);
            if(marginals){
                const gtsam::Matrix raw=marginals->marginalCovariance(item.second);
                if(raw.rows()!=6||raw.cols()!=6)return fail(Status::numerical_failure);
                PlanarCovariance cov=.5*(raw+raw.transpose());if(!spd(cov))return fail(Status::numerical_failure);
                state.covariance=cov;
            }
            out.states.push_back(std::move(state));
        }
        out.status=Status::ok;return out;
    }catch(const std::exception& e){
#ifdef LIBODOM_GRAPH_TEST_DIAGNOSTICS
        std::cerr<<"GTSAM batch exception: "<<e.what()<<'\n';
#endif
        return fail(Status::numerical_failure);
    }
}
}
} // namespace odom::graph
namespace odom {
GtsamBatchResult optimize_gtsam_batch(const GtsamBatchInput& input,GtsamBatchOptions o){return graph::batch(input,o);}
}
