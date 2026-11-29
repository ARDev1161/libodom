#include "odom/backends/mherb.hpp"
namespace odom {
Status register_mherb_ekf(BackendRegistry& r,PlanarOptions o,PlanarModelRegistry m){
    auto factory=[o,m]{return std::make_unique<PlanarEstimator>(make_mherb_ekf(),o,m);};
    auto capabilities=factory()->capabilities();
    return r.add({"mherb.ekf",BackendFamily::recursive_gaussian,"planar6",false,true,false,capabilities},factory);
}
}
