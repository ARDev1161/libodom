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
MotionModelRegistry default_motion_models(double linear,double angular){
    MotionModelRegistry registry;
    registry.add({"planar.constant_body_velocity",planar_state_layout},
        [linear,angular]{return make_constant_body_velocity_model(linear,angular);});
    return registry;
}
}
