# Composable estimation backends

libodom is a library for building an application from independently selected modules, not a single estimator. No backend may impose a specific mandatory sensor on the core. A backend may explicitly declare additional requirements; the application must reject incompatible configurations rather than silently switch estimators or fabricate data.

## Extension tiers

- IEstimatorBackend: general estimator API. Recursive filters, graph smoothers, particle estimators and complete external fusion engines plug in here. History, posterior representation and state layout belong to the selected backend.
- IPlanarFilter: current six-state Gaussian numerical strategy (state and covariance, one nonlinear transition, one observation callback). EKF/UKF and compatible variants reuse PlanarEstimator and the same measurement models. This interface is not a universal graph or particle abstraction.
- BackendRegistry: application-owned explicit factory catalog. Only linked and explicitly registered implementations appear. Unknown IDs return null. No global registry, runtime dlopen ABI, or silent fallback. Current metadata describes family, state layout, core IMU requirement, delayed measurement support and multiple-hypothesis capability. M7.01 adds explicit semantic state layout, actual model IDs, output and temporal contracts, optional required enabled-model groups and innovation/adaptive-noise capability negotiation; runtime switching remains future work.
- Motion and measurement models, source lifecycle, health/trust, correlation, transforms, time and diagnostics remain independent components. M2.05 extracts IMotionModel for six-state planar transition/Jacobian and process covariance, with a constructor-injected default model. M2.06 implementation adds application-owned MotionModelRegistry with explicit IDs and semantic layout metadata, checked against the actual factory result and direct PlanarEstimator injection; CI pending. Selection is construction-time; unknown or incompatible IDs return null and callers must reject that result before constructor injection. Arbitrary cross-layout composition is not supported.

## Candidate module catalog

| Backend ID (actual or reserved design name) | Algorithm | Dependency | Intended purpose | Status |
|---|---|---|---|---|
| mherb.ekf | Extended KF | mherb/kalman | Default low overhead planar | Implemented; GCC/Clang CI passed |
| mherb.ukf | Unscented KF | mherb/kalman | Nonlinear planar | Implemented; GCC/Clang CI passed |
| mherb.sr_ekf | Square-root EKF | mherb/kalman | Covariance conditioning | Implemented; CI passed |
| mherb.sr_ukf | Square-root UKF | mherb/kalman | Nonlinear conditioning | Implemented; CI passed |
| mrpt.iekf | Iterated EKF | MRPT 3.6.2 | Relinearized observation update | Implemented; CI passed |
| mrpt.ekf | EKF | MRPT 3.6.2 | Alternative independent implementation / A/B | Implemented; CI passed |
| mrpt.ukf | UKF | MRPT | Alternative independent implementation | No implementation in inspected Bayes API; not registered |
| linear.kf | Linear KF | joslo2345/kalman-cpp | Strict affine reference-frame profile | Implemented; CI passed |
| cubature.ckf | Cubature KF | mherb/kalman | Spherical-radial cubature weights | Implemented; CI passed |
| error_state.ekf | Error-state KF | External library TBD | SE(3), manifold and bias estimation | Candidate |
| imm.boxplus | Interacting multiple model | Boxplus-IMM | Mode changes with separate motion hypotheses | Implemented; full CI passed |
| gtsam.fixed_lag | Incremental fixed-lag smoother / iSAM2 | GTSAM 4.3.0 | Sensor-agnostic temporal factors, delayed data | Instantaneous graph adapter WAIT CI; native delay/interval next |
| gtsam.batch | Batch factor graph | GTSAM | Offline reference | Candidate |
| gaussian_sum | Gaussian Sum Filter | External implementation TBD | Optional bounded mixture, competing fault/pose hypotheses | Planned evaluation/integration in M8 |
| mrpt.particle | Particle filter | MRPT | Ambiguous global localization / radio hypotheses | Planned |
| holistic.fusion | Complete external engine | Holistic Fusion + GTSAM | IMU-centric advanced SE(3) configuration | Candidate; requires core IMU, must not be default |
| ceres.window | Nonlinear least squares | Ceres | Alternative window optimizer | Candidate; marginalization and uncertainty contract needed |

Candidate names are not registered factories or a promise of availability. Do not ship a stub as a supported backend. Evaluate dependency licenses, version pinning, cross-compilation, fault behavior and numeric stability before promoting a candidate. Prefer existing math, not homegrown filter recursions. KF is only meaningful for linear compatible state/observation models; IEKF here means iterated, not invariant EKF. Higher computation does not guarantee higher accuracy.

## Build and choose

```cpp
#include "odom/backends/mherb.hpp"
odom::BackendRegistry registry;
odom::register_mherb_ekf(registry);
odom::register_mherb_ukf(registry);
auto backend = registry.create("mherb.ekf");
// Validate non-null before passing it into Fusion.
```

Default build enables EKF only. Enable UKF with `-DLIBODOM_WITH_MHERB_UKF=ON`. Link odom::odom plus the selected targets odom::mherb and/or odom::mherb_ukf. Disable both optional modules to build without mherb headers. Configure LIBODOM_KALMAN_INCLUDE_DIR for pinned offline builds. Other modules must follow the same pattern with separate optional build targets. Registration is explicit, not automatically discovered.

## Compatibility and safety

A recursive Gaussian posterior cannot losslessly represent several location hypotheses or a graph history. Do not force all algorithms into a mean/covariance-only interface. A local recursive estimator and a separate global graph/particle estimator may run concurrently in a future composition; they must account for shared evidence and publish one coherent odom/map chain. Runtime switching is not supported yet: it needs compatible posterior transfer, time/frame alignment, rollback and continuity checks. No requirement to run every backend simultaneously. Some configurations cannot observe every axis; never claim full validity merely because a source is present.

UKF initial local pose covariance is strictly positive; angular observations declare periodic rows. The current UKF adapter uses local angle charts, refreshes upstream sigma points at every correction and rejects excessive angular spread. It is not a global circular-distribution estimator. Square-root methods require further conditioning and zero-dt checks.

## Verification

Use identical timestamped normalized observation replay for all compatible backends: nominal trajectories, source-only configurations, dropout, slip, conflicting sensors, recovery, delayed updates, covariance consistency, CPU/RAM and tail latency. Compare accuracy and failure modes, not theoretical method rankings. Run core-only, EKF-only, UKF-only and multi-module build configurations. Budget history/particle count explicitly for advanced backends.

References: [mherb/kalman](https://github.com/mherb/kalman), [MRPT Bayes](https://www.mrpt.org/Kalman_Filters), [GTSAM fixed lag](https://borglab.github.io/gtsam/fixedlagsmoother/), [Ceres](https://ceres-solver.org/), [Boxplus-IMM](https://github.com/TomLKoller/Boxplus-IMM), [Holistic Fusion](https://github.com/leggedrobotics/holistic_fusion).

Optional source belief fusion and density diagnostics must distinguish Bayesian likelihood, posterior and reliability-weighted support scores; see [probabilistic fusion](probabilistic_fusion.md).

M6.10 verified: `make_omnidirectional_model(PlanarMotionNoise)` uses exact constant-body-twist SE(2) integration (stable at zero yaw rate) with separate positive longitudinal/lateral/yaw acceleration densities; `make_ackermann_model(AckermannMotionOptions)` requires explicit wheelbase, rear-axle distance and maximum steer angle. It retains the planar6 layout and softly relaxes yaw rate toward the feasible curvature envelope and lateral velocity toward the rear-axle rolling geometry. Slip is not forced to zero and process covariance remains positive. No steering state, actuator command or hard vehicle-state constraint. Piecewise envelope derivative and midpoint trajectory/short-step noise approximation are not calibrated vehicle dynamics. Registry offers planar.omnidirectional, and planar.ackermann only with supplied geometry. Original default unchanged. Analytic finite-difference, covariance and EKF/UKF slip tests passed [CI 46264589603](https://github.com/ARDev1161/libodom/actions/runs/46264589603); [ab3f98c](https://github.com/ARDev1161/libodom/commit/ab3f98c86e54d10ee05b3eb1afcd6957b5a0f951).

M7.01 verified: `BackendCapabilities` describes actual supported model IDs, semantic layout, temporal flags, innovation/adaptive-noise support and output contracts; required model groups are AND of ORs over enabled models, not runtime freshness or observability guarantees. `BackendRegistry::create(id, BackendRequirements)` checks actual factory capabilities and optional declared metadata; unknown/incompatible results are null, no fallback. `Fusion::check_backend_requirements` also rejects fixed-lag coordinator requests pending M7.15. Fusion source configuration validates required groups and descriptor layout before mutating active state. Legacy backends without explicit capabilities retain old API but cannot satisfy explicit requirements. [858269a](https://github.com/ARDev1161/libodom/commit/858269afae197dcd6c907fe626b9a9785f983fc2); [CI 46267335196](https://github.com/ARDev1161/libodom/actions/runs/46267335196) success (all nine jobs).

M7.02/03 verified: `LIBODOM_WITH_MHERB_SR_EKF` / `LIBODOM_WITH_MHERB_SR_UKF` default OFF, independently link `odom::mherb_sr_ekf` / `odom::mherb_sr_ukf` and register explicit IDs. Pinned [mherb/kalman 9f40c2f](https://github.com/mherb/kalman/tree/9f40c2f7bedb08e964297a00a2b9360036590896), unmodified MIT headers and existing notice. SR-EKF upstream [source](https://github.com/mherb/kalman/blob/9f40c2f7bedb08e964297a00a2b9360036590896/include/kalman/SquareRootExtendedKalmanFilter.hpp) uses QR for prediction and innovation but reconstructs/refactorizes subtractive posterior; not fully square-root correction. SR-UKF [source](https://github.com/mherb/kalman/blob/9f40c2f7bedb08e964297a00a2b9360036590896/include/kalman/SquareRootUnscentedKalmanFilter.hpp) uses QR and Cholesky rank updates but public failure paths assert; wrapper invokes same protected operations with checked results, refreshed sigma points and continuous angle chart. Both require SPD prior and nonzero-step process noise, exact identity/zero-noise is no-op, preserve caller state on reported failure, use dense stateless posterior contract (refactorization per step). Common replay, innovation, fault, heterogeneous, quality and observability tests plus conditioning and same-time updates. No permanent root representation, target CPU or superior conditioning claim. [398e3c0](https://github.com/ARDev1161/libodom/commit/398e3c05018c300c15dd5385c989795da9aa84a5); [CI 46267623057](https://github.com/ARDev1161/libodom/actions/runs/46267623057) success (all eleven jobs).

M7.04 [MRPT review](mrpt_backend_review.md) (WAIT CI): conditional approval of 3.6.2 IEKF/EKF only, exact source pinned; older 2.x iterations do not relinearize, MRPT Bayes provides no UKF despite legacy prose. No MRPT backend yet; CMake and replay in M7.05/06.

M7.05/06 pending: separate opt-in MRPT targets require exact installed mrpt_bayes 3.6.2. Both use CKalmanFilterCapable upstream iteration, not custom filter recursion; IEKF bounded 2–10 iterations (default 5), batch EKF single step, prior innovation, full R, angle residual chart and rollback. Common replay and independent build profiles authored, [b930be2](https://github.com/ARDev1161/libodom/commit/b930be2f9def2e5138c9b2ec2c31c7d69a3635a7); [08ea5ff](https://github.com/ARDev1161/libodom/commit/08ea5ffed790018465470099865bd86309d3994f); [CI 46268577180](https://github.com/ARDev1161/libodom/actions/runs/46268577180) pending. No verified size or performance claim.

M7.07 independent [draft candidate comparison](linear_ckf_review.md): no new dependency selected for implementation yet; strict reference-frame affine motion versus nonlinear body-frame planar6, and exact spherical-radial parameterization of existing upstream UKF reviewed. M7.05/06 acceptance remains prerequisite.

MRPT acceptance [CI 46270318624](https://github.com/ARDev1161/libodom/actions/runs/46270318624) 13/13 jobs green. M7.07 selected linear/CKF candidates in [review](linear_ckf_review.md), site CI pending. Neither new filter registered yet.

M7.08 pending: `register_linear_kf(registry, base_frame, options)` creates `linear.kf`, layout `planar6.reference_velocity` (x,y,unwrapped yaw,vx_ref,vy_ref,wz); fixed constant reference velocity model, distinct normalized base-origin `reference_position_xy`, `reference_velocity_xy`, `reference_heading`, `reference_yaw_rate` IDs. No custom motion/models, cross-validation or anchors; reject sensor frame other than declared base and nonidentity resolved transform. Input covariance already in measurement frame; nearest periodic heading lift. Body output covariance and instantaneous observability transformed through local Jacobian; heading evidence additionally required. Standard replay, coast/gap/reset and adaptive noise retained. Optional `odom::linear_kf` uses pinned MIT upstream LinearFilter, Joseph correction and checked posterior, private C++20/Eigen 3.4. No cross-layout switching. [639b298](https://github.com/ARDev1161/libodom/commit/639b298f9ca4bb067692b4be2413859632fc6d9d); [CI 46272853681](https://github.com/ARDev1161/libodom/actions/runs/46272853681) pending.

M7.08 accepted [CI 46272853681](https://github.com/ARDev1161/libodom/actions/runs/46272853681) all fourteen jobs. M7.09 pending: LIBODOM_WITH_CUBATURE_CKF=ON, odom::cubature_ckf, register_cubature_ckf, cubature.ckf. Same pinned mherb recursion with 12 weighted off-center points and a zero-weight center evaluation per transform; no new dependency. Standard UKF and CKF correction call upstream protected operations, validate innovation SPD before gain, no extra sigma-point pass. Independent analytical nonlinear moment and wrap tests plus common replay. [c90482c](https://github.com/ARDev1161/libodom/commit/c90482c9616d6eafdf3829af08f868747627dbba); [CI 46273171951](https://github.com/ARDev1161/libodom/actions/runs/46273171951) pending.

M7.09 accepted [CI 46273171951](https://github.com/ARDev1161/libodom/actions/runs/46273171951) 15/15 jobs, CKF-only 16/16. M7.10 [IMM candidate review](imm_backend_review.md) conditional GO, not an implemented backend. Stateful mode bank contract first, then pinned upstream adapter and replay (M7.11a–c).

M7.10 audit [site CI 46273579893](https://github.com/ARDev1161/libodom/actions/runs/46273579893) green. M7.11a [CI 46273826928](https://github.com/ARDev1161/libodom/actions/runs/46273826928) 15/15 green: immutable optional numerical bank carried by all state transactions/checkpoints/forecasts, clear on gap/reset; separate motion_modes output (not multiple location hypotheses). M7.11b pending: optional `odom::imm` with pinned Boxplus-IMM/ADEKF headers and existing mherb EKF strategy, two explicitly configured stock motion modes and continuous-time transition rates, local unwrapped angular chart and mode-specific likelihoods, upstream mixture covariance, same-stamp correction without transition. No single-Gaussian NIS gate; mode probabilities in Estimate::motion_modes. Defaults not calibrated. [4d9f2c4](https://github.com/ARDev1161/libodom/commit/4d9f2c447701090865ffb1ba819b2b3b70c0856c); [CI 46274213409](https://github.com/ARDev1161/libodom/actions/runs/46274213409) pending.

IMM smoke standalone green after C++ template-shadow fix [01f110b](https://github.com/ARDev1161/libodom/commit/01f110b30ad56a1b42e068dd73e0769e4abb4ef7); full [CI 46274444343](https://github.com/ARDev1161/libodom/actions/runs/46274444343) pending (15/16 green). M7.11c extended functional replay not yet accepted.

M7.11b [CI 46274444343](https://github.com/ARDev1161/libodom/actions/runs/46274444343) all sixteen jobs green. M7.11c extended replay [7dddbcd](https://github.com/ARDev1161/libodom/commit/7dddbcdb52875ce4980d6950db1c9ecf7eead2a7); [CI 46274749984](https://github.com/ARDev1161/libodom/actions/runs/46274749984) pending. No target hardware claims.

M7.11 parent accepted [CI 46274749984](https://github.com/ARDev1161/libodom/actions/runs/46274749984) 16/16. M7.12 dependency only: LIBODOM_WITH_GTSAM=ON, odom::gtsam_dependency, find_package(GTSAM 4.3.0 EXACT CONFIG REQUIRED), isolated pinned prefix, no core linkage. Stable iSAM2 fixed-lag API and real smoke test; no backend registration yet. [8126026](https://github.com/ARDev1161/libodom/commit/812602620688db3a2188e56a1dd4183fa511eeb5); [CI 46275970207](https://github.com/ARDev1161/libodom/actions/runs/46275970207) pending. [Graph review](gtsam_backend_review.md).

M7.12 accepted [CI 46282810638](https://github.com/ARDev1161/libodom/actions/runs/46282810638) 17/17. Isolated GTSAM installed dependency prefix 19M in CI; fix runtime search path [10445cc](https://github.com/ARDev1161/libodom/commit/10445ccdac3d0a04f2b861eca77e5d4a0bc4ad0d). M7.13 numerical window [4b70cc0](https://github.com/ARDev1161/libodom/commit/4b70cc0c3a6cd6d7770c290068d12b3dc62eea72); [CI 46283246324](https://github.com/ARDev1161/libodom/actions/runs/46283246324) pending. No sensor backend registered yet. M7.14 detached draft pending prerequisite.

M7.13 [CI 46283246324](https://github.com/ARDev1161/libodom/actions/runs/46283246324) 17/17 green. M7.14 [f760b65](https://github.com/ARDev1161/libodom/commit/f760b6571b9fef61a24303a56331b091407a87b2); [CI 46283532677](https://github.com/ARDev1161/libodom/actions/runs/46283532677) pending. Optional odom::gtsam_graph and explicit register_gtsam_fixed_lag; current capability limited to instantaneous stock velocity/gyro/flow/twist/pseudo models, no mandatory IMU, NIS, forecast, native delayed policy or joint intervals yet. Historical pose/velocity graph states retained internally. Full covariance and source transforms frozen at admission, local validity derived from actual recent sensor evidence, no prior-only validity.

M7.14 build fixed [859295e](https://github.com/ARDev1161/libodom/commit/859295e182599a54b651bcdce1f8672e06e4cbe0); long sensor trajectory currently fails at update, diagnostic retry [CI 46283953393](https://github.com/ARDev1161/libodom/actions/runs/46283953393); not accepted. M7.15 native admission draft not pushed.

M7.14 factor sign corrected [a722e75](https://github.com/ARDev1161/libodom/commit/a722e75b0e0bb0d583e64eba1f6cdbdb4ad6f6b7); [CI 46284143344](https://github.com/ARDev1161/libodom/actions/runs/46284143344) pending. No graph sensor acceptance before exact green.