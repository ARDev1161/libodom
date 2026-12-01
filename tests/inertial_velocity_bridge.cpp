#include "odom/inertial_velocity_bridge.hpp"
#include <cmath>
#include <limits>
#include <stdexcept>
using namespace odom;
void check(bool x){if(!x)throw std::runtime_error("inertial velocity bridge");}
int main(){
    InertialVelocityBridge b;
    check(!b.prediction()&&!b.advance({0,0.,0.,0.}));
    check(b.reset({0,{.2,0.},.03},{0,1.,0.,0.}));
    for(int i=1;i<=50;++i)check(b.advance({i*10000000LL,1.,0.,0.}));
    auto p=b.prediction();
    check(p&&p->usable&&std::abs(p->body_velocity.x()-.7)<1e-12&&std::abs(p->body_velocity.y())<1e-12);
    check(p->velocity_error_m_s>.03+.15*.5);
    check(!b.advance({p->stamp+30000000,1.,0.,0.})&&!b.prediction()->usable);
    check(!b.advance({p->stamp+10000000,1.,0.,0.}));
    // Constant body velocity through a turn: centripetal acceleration
    // integrated in initial frame must yield the original body velocity.
    check(b.reset({0,{.4,0.},.03},{0,0.,.4,1.}));
    for(int i=1;i<=100;++i)check(b.advance({i*10000000LL,0.,.4,1.}));
    p=b.prediction();check(p&&p->usable&&std::abs(p->relative_yaw_rad-1.)<1e-12);
    check((p->body_velocity-Eigen::Vector2d(.4,0.)).norm()<1e-5);
    check(!b.advance({1000000000,0.,.4,1.})&&!b.prediction()->usable);
    // No interpolation of a gap, no revival without external anchor.
    check(b.reset({0,{0.,0.},.03},{0,0.,0.,0.}));
    for(int i=1;i<=200;++i)check(b.advance({i*10000000LL,0.,0.,0.}));
    check(!b.advance({2010000000,0.,0.,0.})&&!b.prediction()->usable);
    InertialVelocityBridgeOptions o;o.max_velocity_error_m_s=.06;
    InertialVelocityBridge bounded(o);
    check(bounded.reset({0,{0.,0.},.05},{0,0.,0.,0.}));
    for(int i=1;i<=6;++i)check(bounded.advance({i*10000000LL,0.,0.,0.}));
    check(!bounded.advance({70000000,0.,0.,0.}));
    check(!b.reset({0,{0.,0.},.03},{1,0.,0.,0.})&&!b.prediction());
    check(!b.reset({0,{0.,0.},0.},{0,0.,0.,0.}));
    check(b.reset({0,{0.,0.},.03},{0,0.,0.,0.}));
    check(!b.advance({10000000,std::numeric_limits<double>::quiet_NaN(),0.,0.})&&!b.prediction()->usable);
}
