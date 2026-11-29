#pragma once
#include "odom/backends/mherb.hpp"
namespace odom::test {
inline std::unique_ptr<const IPlanarFilter> make_filter(){
#ifdef TEST_SQUARE_ROOT
#ifdef TEST_UKF
    return make_mherb_sr_ukf();
#else
    return make_mherb_sr_ekf();
#endif
#else
#ifdef TEST_UKF
    return make_mherb_ukf();
#else
    return make_mherb_ekf();
#endif
#endif
}
}
