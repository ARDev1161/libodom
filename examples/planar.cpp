#include "odom/backends/mherb.hpp"
#include <cmath>
#include <iostream>
#include <string>
using namespace odom;
class IdentityTf final:public ITransformProvider{
public:
    std::optional<Transform> lookup(const FrameId& p,const FrameId& c,Stamp)const override{
        if(p=="base"&&c=="base")return Transform{};
        return std::nullopt;
    }
};
int main(int argc,char** argv){
    BackendRegistry registry;
#ifdef ODOM_EXAMPLE_EKF
    if(register_mherb_ekf(registry)!=Status::ok)return 1;
#endif
#ifdef ODOM_EXAMPLE_UKF
    if(register_mherb_ukf(registry)!=Status::ok)return 1;
#endif
    const auto available=registry.available();
    if(available.empty())return 1;
    const std::string id=argc>1?argv[1]:available.front().id;
    auto backend=registry.create(id);
    if(!backend){std::cerr<<"Unavailable backend: "<<id<<"\n";return 2;}
    Fusion fusion("base",std::move(backend),std::make_shared<IdentityTf>());
    if(fusion.add_source({"twist","wheel_planar_twist","base","odom"})!=Status::ok)return 3;
    auto source=fusion.source("twist");
    if(!source)return 3;
    for(unsigned i=0;i<=100;++i){
        if(fusion.submit({*source,static_cast<Stamp>(i)*10000000LL,{},i,{.5,0.,0.},
            {.001,0.,0.,0.,.001,0.,0.,0.,.001}})!=Status::ok)return 4;
    }
    auto e=fusion.snapshot();
    std::cout<<id<<" x="<<e.odom_from_base.translation[0]<<" vx="<<e.body_twist[0]<<"\n";
    return e.local_valid&&std::abs(e.odom_from_base.translation[0]-.5)<.02?0:5;
}
