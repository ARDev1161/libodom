#include "odom/backends/mherb.hpp"
namespace odom {
Status register_mherb_ekf(BackendRegistry& r,PlanarOptions o,PlanarModelRegistry m){
    return r.add({"mherb.ekf",BackendFamily::recursive_gaussian,"planar6",false,false,false},
        [o,m]{return std::make_unique<PlanarEstimator>(make_mherb_ekf(),o,m);});
}
}
