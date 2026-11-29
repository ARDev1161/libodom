#include <odom/backend_registry.hpp>
#include <odom/backends/mherb.hpp>
#include <odom/backends/mrpt.hpp>
#include <odom/backends/imm.hpp>
#include <odom/backends/linear.hpp>
#include <odom/backends/gtsam.hpp>
#include <odom/backends/ceres.hpp>
#include <odom/backends/mrpt_particles.hpp>
#include <odom/backends/mrpt_mixture.hpp>
#include <odom/global_hypotheses.hpp>
#include <odom/spatial_motion.hpp>
#include <odom/spatial_gaussian.hpp>
#include <odom/backends/spatial.hpp>
#include <odom/inertial_gaussian.hpp>
#include <odom/backends/inertial.hpp>
#include <stdexcept>
using namespace odom;
void require(Status s){if(s!=Status::ok)throw std::runtime_error("installed backend registration");}
int main(){
    BackendRegistry registry;
#ifdef HAS_inertial_motion
    InertialBackendOptions io;io.session.core_imu_stream="imu";require(register_inertial_backend(registry,io));
    InertialInterval imu{0,10000000,{0,0,9.81},{0,0,0}};
    auto inertial=predict_inertial_combined(InertialPosterior{},imu,InertialNoise{});
    if(inertial.status!=Status::ok)return 1;
    InertialObservation z{imu.end,InertialObservationKind::reference_velocity,{0,0,0},{1,0,0,0,1,0,0,0,1}};
    if(correct_inertial_gaussian(inertial.prediction->posterior,z).status!=Status::ok)return 1;
#endif
#ifdef HAS_spatial_gaussian
    if(predict_spatial_gaussian(SpatialGaussianPosterior{},.1).status!=Status::ok)return 1;
    require(register_spatial_gaussian(registry));
#endif
#ifdef HAS_spatial_motion
    auto spatial=predict_spatial_constant_twist(SpatialState{},.1);
    if(spatial.status!=Status::ok)return 1;
#endif
#ifdef HAS_mherb
    require(register_mherb_ekf(registry));
#endif
#ifdef HAS_mherb_ukf
    require(register_mherb_ukf(registry));
#endif
#ifdef HAS_mherb_sr_ekf
    require(register_mherb_sr_ekf(registry));
#endif
#ifdef HAS_mherb_sr_ukf
    require(register_mherb_sr_ukf(registry));
#endif
#ifdef HAS_cubature_ckf
    require(register_cubature_ckf(registry));
#endif
#ifdef HAS_imm
    require(register_boxplus_imm(registry));
#endif
#ifdef HAS_linear_kf
    require(register_linear_kf(registry,"base"));
#endif
#ifdef HAS_mrpt_ekf
    require(register_mrpt_ekf(registry));
#endif
#ifdef HAS_mrpt_iekf
    require(register_mrpt_iekf(registry));
#endif
#ifdef HAS_gtsam_graph
    require(register_gtsam_fixed_lag(registry));
#endif
#ifdef HAS_ceres_graph
    require(register_ceres_fixed_lag(registry));
#endif
#ifdef HAS_mrpt_particles
    GlobalParticleEstimator particles;
    if(particles.posterior_at({0,0,"map","base",1}).status!=Status::uninitialized)return 1;
#endif
#ifdef HAS_mrpt_mixture
    GlobalGaussianMixtureEstimator mixture;
    if(mixture.posterior_at({0,0,"map","base",1}).status!=Status::uninitialized)return 1;
#endif
    for(const auto& b:registry.available()){
        auto instance=registry.create(b.id);
        if(!instance)return 1;
        (void)instance->snapshot();
    }
    return validate_global_posterior({0,0,"map","base",1},{})==Status::invalid_configuration?0:1;
}
