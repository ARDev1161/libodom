#pragma once
#include "odom/backends/mherb.hpp"
#include "odom/backends/mrpt.hpp"
namespace odom::test {
inline std::unique_ptr<const IPlanarFilter> make_filter(){
#if defined(TEST_CKF)
    return make_cubature_ckf();
#elif defined(TEST_MRPT_IEKF)
    return make_mrpt_iekf();
#elif defined(TEST_MRPT_EKF)
    return make_mrpt_ekf();
#elif defined(TEST_SQUARE_ROOT)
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
