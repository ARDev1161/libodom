#include "odom/planar_motion_model.hpp"
#include <cmath>
#include <stdexcept>
#include <utility>
namespace odom {
namespace {
class ConstantBodyVelocity final:public IMotionModel {
public:
    ConstantBodyVelocity(double linear,double angular):linear_(linear),angular_(angular){
        if(!std::isfinite(linear)||linear<=0.||!std::isfinite(angular)||angular<=0.)
            throw std::invalid_argument("invalid motion noise");
    }
    MotionPrediction transition(const PlanarState& state,double dt)const override{
        double mid=state(2)+.5*state(5)*dt,c=std::cos(mid),s=std::sin(mid);
        double dx=(c*state(3)-s*state(4))*dt,dy=(s*state(3)+c*state(4))*dt;
        MotionPrediction m{state,PlanarCovariance::Identity()};
        auto& f=m.jacobian;
        f(0,2)=-dy;f(1,2)=dx;f(0,3)=c*dt;f(0,4)=-s*dt;f(1,3)=s*dt;f(1,4)=c*dt;
        f(0,5)=-dy*dt*.5;f(1,5)=dx*dt*.5;f(2,5)=dt;
        m.state(0)+=dx;m.state(1)+=dy;m.state(2)+=state(5)*dt;
        return m;
    }
    PlanarCovariance process_noise(const PlanarState& x,double dt)const override{
        double mid=x(2)+.5*x(5)*dt,c=std::cos(mid),s=std::sin(mid);
        PlanarCovariance q=PlanarCovariance::Zero();
        Eigen::Matrix3d b=Eigen::Matrix3d::Identity(),d=Eigen::Matrix3d::Zero();
        b(0,0)=c;b(0,1)=-s;b(1,0)=s;b(1,1)=c;
        d(0,0)=d(1,1)=std::pow(linear_,2);d(2,2)=std::pow(angular_,2);
        q.topLeftCorner<3,3>()=b*d*b.transpose()*(dt*dt*dt/3.);
        q.topRightCorner<3,3>()=b*d*(dt*dt/2.);
        q.bottomLeftCorner<3,3>()=q.topRightCorner<3,3>().transpose();
        q.bottomRightCorner<3,3>()=d*dt;
        return q;
    }
private:
    double linear_,angular_;
};
bool positive(double v){return std::isfinite(v)&&v>0.;}
bool valid_noise(const PlanarMotionNoise& n){return positive(n.longitudinal)&&positive(n.lateral)&&positive(n.angular);}
PlanarCovariance axis_noise(const PlanarMotionNoise& n,double heading,double dt){
    const double c=std::cos(heading),s=std::sin(heading);
    Eigen::Matrix3d B=Eigen::Matrix3d::Identity(),D=Eigen::Matrix3d::Zero();
    B(0,0)=c;B(0,1)=-s;B(1,0)=s;B(1,1)=c;
    D.diagonal()<<n.longitudinal*n.longitudinal,n.lateral*n.lateral,n.angular*n.angular;
    PlanarCovariance q=PlanarCovariance::Zero();
    q.topLeftCorner<3,3>()=B*D*B.transpose()*(dt*dt*dt/3.);
    q.topRightCorner<3,3>()=B*D*(dt*dt/2.);
    q.bottomLeftCorner<3,3>()=q.topRightCorner<3,3>().transpose();
    q.bottomRightCorner<3,3>()=D*dt;
    return q;
}
class Omnidirectional final:public IMotionModel {
public:
    explicit Omnidirectional(PlanarMotionNoise n):n_(n){
        if(!valid_noise(n))throw std::invalid_argument("invalid omnidirectional noise");
    }
    MotionPrediction transition(const PlanarState& x,double dt)const override{
        // Exact constant body twist integration; stable near zero yaw rate.
        const double u=x(5)*dt,u2=u*u;
        double A,B,dA,dB;
        if(std::abs(u)<1e-3){
            A=1.-u2/6.+u2*u2/120.; B=u*(.5-u2/24.+u2*u2/720.);
            dA=u*(-1./3.+u2/30.); dB=.5-u2/8.+u2*u2/144.;
        }else{
            A=std::sin(u)/u; B=(1.-std::cos(u))/u;
            dA=(u*std::cos(u)-std::sin(u))/u2;
            dB=(u*std::sin(u)-(1.-std::cos(u)))/u2;
        }
        const double c=std::cos(x(2)),s=std::sin(x(2));
        Eigen::Matrix2d R,T,dT;R<<c,-s,s,c;T<<A,-B,B,A;dT<<dA,-dB,dB,dA;
        const Eigen::Vector2d delta=dt*R*T*x.segment<2>(3);
        MotionPrediction m{x,PlanarCovariance::Identity()};
        m.state.head<2>()+=delta;m.state(2)+=u;
        m.jacobian(0,2)=-delta.y();m.jacobian(1,2)=delta.x();
        m.jacobian.block<2,2>(0,3)=dt*R*T;
        m.jacobian.block<2,1>(0,5)=dt*dt*R*dT*x.segment<2>(3);
        m.jacobian(2,5)=dt;return m;
    }
    PlanarCovariance process_noise(const PlanarState& x,double dt)const override{
        return axis_noise(n_,x(2)+.5*x(5)*dt,dt);
    }
private:PlanarMotionNoise n_;
};
class Ackermann final:public IMotionModel {
public:
    explicit Ackermann(AckermannMotionOptions o):o_(o){
        if(!positive(o.wheelbase_m)||!std::isfinite(o.rear_axle_distance_m)||o.rear_axle_distance_m<0.||
           o.rear_axle_distance_m>o.wheelbase_m||!positive(o.max_steer_rad)||o.max_steer_rad>=1.5||
           !positive(o.lateral_relaxation_s)||!positive(o.yaw_relaxation_s)||!valid_noise(o.noise))
            throw std::invalid_argument("invalid Ackermann geometry/noise");
        curvature_=std::tan(o.max_steer_rad)/o.wheelbase_m;
        if(!positive(curvature_))throw std::invalid_argument("invalid Ackermann curvature");
    }
    MotionPrediction transition(const PlanarState& x,double dt)const override{
        using Row=Eigen::Matrix<double,1,6>;
        const auto I=PlanarCovariance::Identity().eval();
        const double limit=curvature_*std::abs(x(3));
        const double kw=-std::expm1(-dt/o_.yaw_relaxation_s),ky=-std::expm1(-dt/o_.lateral_relaxation_s);
        double target=x(5);Row dtarget=I.row(5);
        // Project only the target, not the actual yaw state. Slip relaxes
        // smoothly in time; the piecewise curvature envelope has a kink.
        if(std::abs(target)>limit){
            const double sign=target>0.?1.:-1.;
            target=sign*limit;dtarget.setZero();
            dtarget(3)=sign*curvature_*(x(3)>0.?1.:x(3)<0.?-1.:0.);
        }
        const double w=(1.-kw)*x(5)+kw*target;
        const Row dw=(1.-kw)*I.row(5)+kw*dtarget;
        const double y=(1.-ky)*x(4)+ky*o_.rear_axle_distance_m*w;
        const Row dy=(1.-ky)*I.row(4)+ky*o_.rear_axle_distance_m*dw;
        const double wm=.5*(x(5)+w),ym=.5*(x(4)+y);
        const double mid=x(2)+.5*dt*wm,c=std::cos(mid),s=std::sin(mid);
        const double dx=dt*(c*x(3)-s*ym),dy_pose=dt*(s*x(3)+c*ym);
        const Row dwm=.5*(I.row(5)+dw),dym=.5*(I.row(4)+dy);
        const Row dmid=I.row(2)+.5*dt*dwm;
        MotionPrediction m{x,I};
        m.state(0)+=dx;m.state(1)+=dy_pose;m.state(2)+=dt*wm;
        m.state(4)=y;m.state(5)=w;
        m.jacobian.row(0)=I.row(0)+dt*(c*I.row(3)-s*dym)-dy_pose*dmid;
        m.jacobian.row(1)=I.row(1)+dt*(s*I.row(3)+c*dym)+dx*dmid;
        m.jacobian.row(2)=I.row(2)+dt*dwm;m.jacobian.row(4)=dy;m.jacobian.row(5)=dw;
        return m;
    }
    PlanarCovariance process_noise(const PlanarState& x,double dt)const override{
        // Local short-step white acceleration approximation, not an exact
        // discretization of the nonlinear relaxation dynamics.
        const auto p=transition(x,dt);
        return axis_noise(o_.noise,.5*(x(2)+p.state(2)),dt);
    }
private:AckermannMotionOptions o_;double curvature_{};
};
}
std::unique_ptr<const IMotionModel> make_constant_body_velocity_model(double linear,double angular){
    return std::make_unique<ConstantBodyVelocity>(linear,angular);
}
Status MotionModelRegistry::add(MotionModelInfo info,MotionModelFactory factory){
    if(info.id.empty()||info.state_layout.empty()||!factory||entries_.count(info.id))
        return Status::invalid_configuration;
    auto id=info.id;
    entries_.emplace(std::move(id),Entry{std::move(info),std::move(factory)});
    return Status::ok;
}
std::vector<MotionModelInfo> MotionModelRegistry::available() const{
    std::vector<MotionModelInfo> out;
    for(const auto& entry:entries_)out.push_back(entry.second.info);
    return out;
}
std::unique_ptr<const IMotionModel> MotionModelRegistry::create(const std::string& id,
    const std::string& required_layout) const{
    auto it=entries_.find(id);
    if(it==entries_.end()||it->second.info.state_layout!=required_layout)return nullptr;
    auto model=it->second.factory();
    if(!model||!model->state_layout()||required_layout!=model->state_layout())return nullptr;
    return model;
}
std::unique_ptr<const IMotionModel> make_omnidirectional_model(PlanarMotionNoise n){return std::make_unique<Omnidirectional>(n);}
std::unique_ptr<const IMotionModel> make_ackermann_model(AckermannMotionOptions o){return std::make_unique<Ackermann>(o);}
MotionModelRegistry default_motion_models(double linear,double angular,std::optional<AckermannMotionOptions> ackermann){
    MotionModelRegistry registry;
    registry.add({"planar.constant_body_velocity",planar_state_layout},
        [linear,angular]{return make_constant_body_velocity_model(linear,angular);});
    registry.add({"planar.omnidirectional",planar_state_layout},
        [linear,angular]{return make_omnidirectional_model({linear,linear,angular});});
    // Do not invent vehicle geometry for an Ackermann selection.
    if(ackermann){
        auto validated=make_ackermann_model(*ackermann);
        (void)validated;
        registry.add({"planar.ackermann",planar_state_layout},[o=*ackermann]{return make_ackermann_model(o);});
    }
    return registry;
}
}
