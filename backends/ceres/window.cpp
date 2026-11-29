#include "window.hpp"
#include "marginal.hpp"
#include <ceres/ceres.h>
#include <ceres/covariance.h>
#include <Eigen/Cholesky>
#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <set>
#include <stdexcept>
namespace odom::ceres_graph {
namespace {
using graph_math::pi;
using graph_math::valid_state;
using Row=Eigen::Matrix<double,Eigen::Dynamic,Eigen::Dynamic,Eigen::RowMajor>;
using Params=std::map<Stamp,PlanarState>;
constexpr std::uint64_t epoch_limit_ns=604800000000000ULL;
std::uint64_t distance(Stamp hi,Stamp lo){return std::uint64_t(hi)-std::uint64_t(lo);}
bool spd(const Eigen::MatrixXd& p){
    return p.rows()>0&&p.rows()==p.cols()&&p.allFinite()&&p.isApprox(p.transpose(),1e-9)&&
        Eigen::LLT<Eigen::MatrixXd>(p).info()==Eigen::Success;
}
Eigen::MatrixXd whitening(const Eigen::MatrixXd& p){
    return Eigen::LLT<Eigen::MatrixXd>(p).matrixL().solve(Eigen::MatrixXd::Identity(p.rows(),p.cols()));
}
// Cost instances are immutable and shared by candidate/committed snapshots.
// No Ceres Problem or mutable parameter storage survives a transaction.
using Fn=std::function<bool(double const* const*,Eigen::VectorXd&,std::vector<Eigen::MatrixXd>&,bool)>;
class Cost final:public ceres::CostFunction {
public:
    Cost(int n,std::size_t blocks,Fn fn):fn_(std::move(fn)){
        set_num_residuals(n);mutable_parameter_block_sizes()->assign(blocks,6);
    }
    bool Evaluate(double const* const* x,double* residual,double** jacobians)const override{
        try{
            Eigen::VectorXd e;std::vector<Eigen::MatrixXd> j;
            if(!fn_(x,e,j,jacobians!=nullptr)||e.size()!=num_residuals()||!e.allFinite())return false;
            if(jacobians){
                if(j.size()!=parameter_block_sizes().size())return false;
                for(std::size_t i=0;i<j.size();++i){
                    if(j[i].rows()!=num_residuals()||j[i].cols()!=6||!j[i].allFinite())return false;
                    if(jacobians[i])Eigen::Map<Row>(jacobians[i],num_residuals(),6)=j[i];
                }
            }
            Eigen::Map<Eigen::VectorXd>(residual,num_residuals())=e;return true;
        }catch(const std::exception&){return false;}
    }
private:Fn fn_;
};
struct Factor {
    std::vector<Stamp> keys;
    std::shared_ptr<Cost> cost;
};
using Factors=std::vector<Factor>;
Factor affine(std::vector<Stamp> keys,std::vector<PlanarState> ref,Eigen::MatrixXd A,Eigen::VectorXd b){
    const auto n=b.size();const auto blocks=keys.size();
    auto c=std::make_shared<Cost>(n,blocks,[ref=std::move(ref),A=std::move(A),b=std::move(b)]
        (double const* const* x,Eigen::VectorXd& e,std::vector<Eigen::MatrixXd>& j,bool want){
        e=b;
        for(std::size_t i=0;i<ref.size();++i){
            const PlanarState v=Eigen::Map<const PlanarState>(x[i]);
            if(!valid_state(v)||std::abs(v(2)-ref[i](2))>=pi)return false;
            auto block=A.middleCols(6*i,6);e.noalias()+=block*(v-ref[i]);
            if(want)j.emplace_back(block);
        }return true;
    });
    return {std::move(keys),std::move(c)};
}
Factor motion_factor(Stamp a,Stamp b,std::shared_ptr<const IMotionModel> motion,double dt,const PlanarCovariance& q){
    return {{a,b},std::make_shared<Cost>(6,2,[motion=std::move(motion),dt,W=whitening(q)]
        (double const* const* x,Eigen::VectorXd& e,std::vector<Eigen::MatrixXd>& j,bool want){
        PlanarState error;PlanarCovariance H;
        if(!graph_math::motion_error(*motion,dt,Eigen::Map<const PlanarState>(x[0]),Eigen::Map<const PlanarState>(x[1]),error,H))return false;
        e=W*error;if(want){j.emplace_back(W*H);j.emplace_back(W);}return true;
    })};
}
Factor observation(Stamp t,ObservationFunction fn,const Eigen::MatrixXd& r){
    return {{t},std::make_shared<Cost>(r.rows(),1,[fn=std::move(fn),W=whitening(r)]
        (double const* const* x,Eigen::VectorXd& e,std::vector<Eigen::MatrixXd>& j,bool want){
        const PlanarState v=Eigen::Map<const PlanarState>(x[0]);if(!valid_state(v))return false;
        auto o=fn(v);if(!o||o->residual.size()!=W.rows()||o->jacobian.rows()!=W.rows()||
          o->jacobian.cols()!=6||!o->residual.allFinite()||!o->jacobian.allFinite())return false;
        e=-W*o->residual;if(want)j.emplace_back(W*o->jacobian);return true;
    })};
}
Factor relative_factor(Stamp a,Stamp b,const Eigen::Vector3d& z,const Eigen::Matrix3d& r){
    return {{a,b},std::make_shared<Cost>(3,2,[z,W=whitening(r)]
        (double const* const* x,Eigen::VectorXd& e,std::vector<Eigen::MatrixXd>& j,bool want){
        const PlanarState a=Eigen::Map<const PlanarState>(x[0]),b=Eigen::Map<const PlanarState>(x[1]);
        if(!valid_state(a)||!valid_state(b))return false;
        auto p=relative_prediction(a,b);Eigen::Vector3d error=p.value-z;
        error(2)=std::remainder(error(2),2.*pi);
        if(!error.allFinite()||std::abs(error(2))>=pi-1e-6)return false;
        e=W*error;if(want){j.emplace_back(W*p.first);j.emplace_back(W*p.second);}return true;
    })};
}
std::unique_ptr<ceres::Problem> problem(Params& values,const Factors& factors){
    ceres::Problem::Options opts;opts.cost_function_ownership=ceres::DO_NOT_TAKE_OWNERSHIP;
    auto p=std::make_unique<ceres::Problem>(opts);
    for(auto& item:values)p->AddParameterBlock(item.second.data(),6);
    for(const auto& f:factors){
        std::vector<double*> blocks;for(auto t:f.keys)blocks.push_back(values.at(t).data());
        p->AddResidualBlock(f.cost.get(),nullptr,blocks);
    }
    return p;
}
bool within(const Params& v,const Factors& f,const CeresWindowOptions& o){
    if(v.size()>o.max_nodes||f.size()>o.max_factor_slots)return false;
    std::size_t n=0;for(const auto& x:f)n+=x.cost->num_residuals();
    return n<=o.max_residual_rows;
}
bool solve(Params& values,const Factors& factors,const CeresWindowOptions& o){
    auto p=problem(values,factors);
    ceres::Solver::Options options;options.linear_solver_type=ceres::DENSE_QR;
    options.max_num_iterations=o.max_iterations;options.num_threads=1;
    options.logging_type=ceres::SILENT;
    options.function_tolerance=1e-10;options.gradient_tolerance=1e-10;options.parameter_tolerance=1e-10;
    ceres::Solver::Summary summary;ceres::Solve(options,p.get(),&summary);
    if(!summary.IsSolutionUsable()||!std::isfinite(summary.initial_cost)||!std::isfinite(summary.final_cost)||
       summary.final_cost>summary.initial_cost+1e-10*std::max(1.,summary.initial_cost))return false;
    for(const auto& item:values)if(!valid_state(item.second))return false;
    return true;
}
Query covariance(Params values,const Factors& factors,Stamp t){
    if(!values.count(t))return {Status::history_unavailable,{}};
    auto p=problem(values,factors);
    ceres::Covariance::Options o;o.algorithm_type=ceres::DENSE_SVD;o.null_space_rank=0;
    o.min_reciprocal_condition_number=1e-16;o.num_threads=1;
    ceres::Covariance cov(o);double* x=values.at(t).data();
    if(!cov.Compute(std::vector<std::pair<const double*,const double*>>{{x,x}},p.get()))return {Status::numerical_failure,{}};
    Eigen::Matrix<double,6,6,Eigen::RowMajor> raw;
    if(!cov.GetCovarianceBlock(x,x,raw.data()))return {Status::numerical_failure,{}};
    PlanarCovariance v=.5*(raw+raw.transpose());if(!spd(v))return {Status::numerical_failure,{}};
    return {Status::ok,State{t,values.at(t),v}};
}
// Linearize ONLY selected factors, ordered eliminated first. Existing
// unaffected nonlinear factors must not be counted twice.
MarginalQuery compress(const Params& values,const Factors& factors,const std::set<Stamp>& expired,
                       const std::set<Stamp>& keys,std::vector<Stamp>& retained,std::vector<PlanarState>& ref){
    Params local;std::vector<Stamp> order;retained.clear();ref.clear();
    for(auto t:keys)if(expired.count(t))order.push_back(t);
    const auto removed=order.size()*6;
    for(auto t:keys)if(!expired.count(t)){order.push_back(t);retained.push_back(t);ref.push_back(values.at(t));}
    if(!removed||retained.empty())return {Status::invalid_measurement,{}};
    for(auto t:order)local.emplace(t,values.at(t));
    auto p=problem(local,factors);ceres::Problem::EvaluateOptions opts;opts.apply_loss_function=false;
    for(auto t:order)opts.parameter_blocks.push_back(local.at(t).data());
    ceres::CRSMatrix crs;std::vector<double> residual;
    if(!p->Evaluate(opts,nullptr,&residual,nullptr,&crs))return {Status::numerical_failure,{}};
    if(crs.num_cols!=static_cast<int>(order.size()*6)||crs.num_rows!=static_cast<int>(residual.size())||
       crs.num_rows>16384||crs.num_cols>1536)return {Status::numerical_failure,{}};
    Eigen::MatrixXd J=Eigen::MatrixXd::Zero(crs.num_rows,crs.num_cols);
    for(int i=0;i<crs.num_rows;++i)for(int k=crs.rows[i];k<crs.rows[i+1];++k)J(i,crs.cols[k])=crs.values[k];
    return marginalize(std::move(J),Eigen::Map<const Eigen::VectorXd>(residual.data(),residual.size()),removed);
}
Status prune(Params& values,Factors& factors,Stamp latest,const CeresWindowOptions& o){
    std::set<Stamp> expired;
    for(const auto& item:values)if(distance(latest,item.first)>std::uint64_t(o.lag_ns))expired.insert(item.first);
    if(expired.empty())return Status::ok;
    Factors connected,untouched;std::set<Stamp> keys;
    for(const auto& f:factors){
        if(std::any_of(f.keys.begin(),f.keys.end(),[&](Stamp t){return expired.count(t)!=0;})){
            connected.push_back(f);keys.insert(f.keys.begin(),f.keys.end());
        }else untouched.push_back(f);
    }
    std::vector<Stamp> retained;std::vector<PlanarState> ref;
    auto q=compress(values,connected,expired,keys,retained,ref);
    if(q.status!=Status::ok){
        // A relative factor may connect to an underconstrained local
        // blanket. Expand to the complete bounded graph rather than invent
        // a prior. All consumed factors are then replaced exactly once.
        keys.clear();for(const auto& item:values)keys.insert(item.first);
        q=compress(values,factors,expired,keys,retained,ref);untouched.clear();
    }
    if(q.status!=Status::ok||!q.prior)return Status::numerical_failure;
    untouched.push_back(affine(std::move(retained),std::move(ref),std::move(q.prior->jacobian),std::move(q.prior->residual)));
    for(auto t:expired)values.erase(t);
    factors=std::move(untouched);return Status::ok;
}
}
struct Window::Data {
    Params values;Factors factors;Stamp origin{};State latest;
    Status refresh(Stamp t,const CeresWindowOptions& o){
        if(!within(values,factors,o))return Status::queue_overflow;
        if(!solve(values,factors,o))return Status::numerical_failure;
        // Check posterior before eliminating. All changes are on this copy.
        auto before=covariance(values,factors,t);if(before.status!=Status::ok)return before.status;
        auto s=prune(values,factors,t,o);if(s!=Status::ok)return s;
        if(!within(values,factors,o))return Status::queue_overflow;
        auto after=covariance(values,factors,t);if(after.status!=Status::ok)return after.status;
        // Schur-equivalent prior must preserve current marginal at the
        // linearization point. Never publish a silently corrupted prior.
        if((before.state->p-after.state->p).norm()>1e-6*std::max(1.,before.state->p.norm()))return Status::numerical_failure;
        latest=*after.state;return Status::ok;
    }
};
Window::Window(CeresWindowOptions o,std::shared_ptr<const IMotionModel> motion):options_(o),motion_(std::move(motion)){
    if(o.lag_ns<10000000||o.lag_ns>10000000000LL||o.min_step_ns<100000||
       o.max_step_ns>100000000||o.min_step_ns>o.max_step_ns/2||o.max_step_ns>o.lag_ns||
       o.max_advance_ns<o.max_step_ns||o.max_advance_ns>5000000000LL||
       o.max_advance_ns/o.max_step_ns>256||o.max_nodes<2||o.max_nodes>128||
       o.max_factor_slots<o.max_nodes||o.max_factor_slots>1024||o.max_residual_rows<12||
       o.max_residual_rows>8192||!o.max_iterations||o.max_iterations>100)
        throw std::invalid_argument("invalid Ceres window limits");
    if(!motion_)motion_=make_constant_body_velocity_model();
    if(!motion_->state_layout()||std::string(motion_->state_layout())!=planar_state_layout)
        throw std::invalid_argument("incompatible Ceres motion layout");
}
Status Window::initialize(Stamp t,const PlanarState& x,const PlanarCovariance& p){
    if(data_||!valid_state(x)||!spd(p)||std::sqrt(6.*p(2,2))>=pi)return Status::invalid_configuration;
    try{
        auto n=std::make_shared<Data>();n->origin=t;n->values.emplace(t,x);
        n->factors.push_back(affine({t},{x},whitening(p),PlanarState::Zero()));
        auto s=n->refresh(t,options_);if(s!=Status::ok)return s;
        data_=std::move(n);return Status::ok;
    }catch(const std::exception&){return Status::numerical_failure;}
}
Status Window::append(Stamp t){
    if(!data_)return Status::uninitialized;
    const auto from=data_->latest.stamp;
    if(t<from)return Status::out_of_order;if(t==from)return Status::ok;
    const auto span=distance(t,from);
    if(span>std::uint64_t(options_.max_advance_ns)||distance(t,data_->origin)>epoch_limit_ns)return Status::time_gap;
    const auto max_step=std::uint64_t(options_.max_step_ns),steps=(span+max_step-1)/max_step;
    if(span/steps<std::uint64_t(options_.min_step_ns))return Status::unsupported;
    try{
        auto n=std::make_shared<Data>(*data_);Stamp prev=from;
        for(std::uint64_t i=0;i<steps;++i){
            const auto step=span/steps+(i<span%steps?1:0);const double dt=step*1e-9;
            const auto x=n->latest.x;auto m=motion_->transition(x,dt);auto q=motion_->process_noise(x,dt);
            if(!valid_state(m.state)||!m.jacobian.allFinite()||!spd(q)||std::abs(m.state(2)-x(2))>=pi)return Status::numerical_failure;
            const Stamp next=prev+static_cast<Stamp>(step);
            n->values.emplace(next,m.state);n->factors.push_back(motion_factor(prev,next,motion_,dt,q));
            auto s=n->refresh(next,options_);if(s!=Status::ok)return s;
            prev=next;
        }
        data_=std::move(n);return Status::ok;
    }catch(const std::exception&){return Status::numerical_failure;}
}
Status Window::observe(Stamp t,ObservationFunction fn,const Eigen::MatrixXd& r){
    if(!data_)return Status::uninitialized;if(!data_->values.count(t))return Status::history_unavailable;
    if(!fn||r.rows()>6||!spd(r))return Status::invalid_measurement;
    try{
        auto prior=fn(data_->values.at(t));
        if(!prior||prior->residual.size()!=r.rows()||prior->jacobian.rows()!=r.rows()||
           prior->jacobian.cols()!=6||!prior->residual.allFinite()||!prior->jacobian.allFinite())return Status::invalid_measurement;
        auto n=std::make_shared<Data>(*data_);n->factors.push_back(observation(t,std::move(fn),r));
        auto s=n->refresh(n->latest.stamp,options_);if(s!=Status::ok)return s;
        data_=std::move(n);return Status::ok;
    }catch(const std::exception&){return Status::numerical_failure;}
}
Status Window::observe_relative(const RelativeBasePose& z){
    if(!data_)return Status::uninitialized;if(z.start>=z.end)return Status::invalid_measurement;
    if(!data_->values.count(z.start)||!data_->values.count(z.end))return Status::history_unavailable;
    const auto& tf=z.start_base_from_end_base;const auto& q=tf.rotation_xyzw;
    const Eigen::Vector3d value(tf.translation[0],tf.translation[1],std::atan2(2.*q[3]*q[2],1.-2.*q[2]*q[2]));
    const Eigen::Matrix3d r=Eigen::Map<const Eigen::Matrix<double,3,3,Eigen::RowMajor>>(z.covariance.data());
    if(!value.allFinite()||!spd(r))return Status::invalid_measurement;
    try{
        auto prior=relative_prediction(data_->values.at(z.start),data_->values.at(z.end));
        if(std::abs(std::remainder(prior.value(2)-value(2),2.*pi))>=pi-1e-6)return Status::invalid_measurement;
        auto n=std::make_shared<Data>(*data_);n->factors.push_back(relative_factor(z.start,z.end,value,r));
        auto s=n->refresh(n->latest.stamp,options_);if(s!=Status::ok)return s;
        data_=std::move(n);return Status::ok;
    }catch(const std::exception&){return Status::numerical_failure;}
}
Query Window::at(Stamp t)const{
    if(!data_)return {};
    if(t==data_->latest.stamp)return latest();
    try{return covariance(data_->values,data_->factors,t);}catch(const std::exception&){return {Status::numerical_failure,{}};}
}
Query Window::latest()const{return data_?Query{Status::ok,data_->latest}:Query{};}
std::optional<Stamp> Window::oldest()const noexcept{return data_?std::optional<Stamp>(data_->values.begin()->first):std::nullopt;}
std::size_t Window::node_count()const noexcept{return data_?data_->values.size():0;}
std::size_t Window::factor_slots()const noexcept{return data_?data_->factors.size():0;}
}
