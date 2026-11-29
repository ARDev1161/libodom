#include "window.hpp"
#include "../graph_estimator.hpp"
namespace odom {
Status register_gtsam_fixed_lag(BackendRegistry& registry,GtsamWindowOptions w,PlanarOptions o){
    try{
        auto factory=[w,o]{return std::make_unique<graph_adapter::Estimator<graph::Window,GtsamWindowOptions>>(w,o);};
        return registry.add({"gtsam.fixed_lag",BackendFamily::fixed_lag,planar_state_layout,false,true,false,factory()->capabilities()},factory);
    }catch(const std::invalid_argument&){return Status::invalid_configuration;}
}
}
