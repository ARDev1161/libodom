# Development roadmap
Status vocabulary: PLANNED / IN PROGRESS / PASS / BLOCKED. PASS requires implementation, acceptance evidence, commit and relevant green CI. Top-down first: facade and an end-to-end synthetic path before detailed algorithm work; unsupported capabilities return explicit errors. Functionality first; tests focused on failure modes and regressions.
| ID | Scope | Acceptance | Initial status |
|---|---|---|---|
| M0 | Architecture, measurement semantics, configuration, branch separation | Reviewed contracts and roadmap | IN PROGRESS |
| M1 | Compilable facade, source registry, clock/geometry contracts, injected backend, demo | Two same-type instances, runtime enable/disable, explicit status, deterministic smoke; GCC/Clang CI | PASS |
| M2 | Planar EKF + motion model, wheel twist, gyro, offset optical flow | Straight/turn, offset signs, covariance PSD, slip scenario vs wheel-only baseline | IN PROGRESS |
| M3 | Runtime transactions, bounded timestamp queue/history, delay/replay | Invalid config rollback, stale generations, out-of-order replay or explicit rejection | PLANNED |
| M4 | Global alignment, absolute pose and reset/relocalization interface | Global correction never jumps local pose; no global validity before anchor | PLANNED |
| M5 | Health, innovation gating, correlated input policy, fault recovery | Outlier, timeout, sensor disagreement, no false certainty under dropout | PLANNED |
| M6 | Relative pose, VIO, ArUco, range/bearing/position models | Endpoint transforms, epoch reset, correct residuals, capabilities | PLANNED |
| M7 | Optional sensor-agnostic GTSAM fixed-lag backend and A/B harness | Same replay data, accuracy and latency comparison, bounded memory | PLANNED |
| M8 | Particle/global hypotheses, radio fingerprinting | Ambiguous rooms retain hypotheses; no unjustified correction | PLANNED |
| M9 | odom_ros2 separate repository, TF2/pluginlib/Nav2, BeerBot Yocto | Hardware replay then operator-supervised trials; no TF conflicts | PLANNED |
| M10 | SE(3) / additional motion models | 3D trajectory and orientation tests; no regressions in planar mode | PLANNED |
Release readiness requires actual hardware evidence, install/export consumer test, performance and diagnostics. No automatic main merge.

## Implementation evidence
- M1 initial facade: [7b39254](https://github.com/ARDev1161/libodom/commit/7b3925407a2f0f20ee73c7fc982a0f1f7436d778). Registry, per-instance generation, timestamped transforms, injectable fixture backend, runtime enable/disable, covariance validation and one smoke scenario. [GCC/Clang CI passed](https://github.com/ARDev1161/libodom/actions/runs/46198778419). Not a production estimator; transactional configuration remains open; model registry and EKF started in M2. M0 review remains pending.

- M2 first EKF: [83a4761](https://github.com/ARDev1161/libodom/commit/83a4761264813032a8a347d993a6cef1ae573f41). Eigen, six planar states, rigid sensor extrinsics, injectable models for wheel twist, gyro, flow and aligned AHRS yaw, Joseph covariance update, synthetic arc and timeout scenario. [CI](https://github.com/ARDev1161/libodom/actions/runs/46201517943) queued at recording. Full observability, slip comparison, adaptive gating, IMU bias, correlation handling and hardware validation remain open. AHRS yaw must be aligned to the local reference; do not fuse it as independent of its own raw gyro.

- M2 refactor: [c11b1a3](https://github.com/ARDev1161/libodom/commit/c11b1a32cbf84834d53b7d0b8705eee882304e8a) removes in-house Kalman prediction/correction and delegates to pinned MIT mherb/kalman. Previous EKF build passed GCC/Clang, [Replacement GCC/Clang CI passed](https://github.com/ARDev1161/libodom/actions/runs/46201855582). M2 remains IN PROGRESS. Slip baseline, global circular statistics and runtime backend switching remain open.

- M2 modular backend catalog: [5d22ed4](https://github.com/ARDev1161/libodom/commit/5d22ed4b2f85b88dcde8570df441a92994dccbe3). Application-owned BackendRegistry, optional upstream UKF module, EKF/UKF common scenario, same-time correction and angular wrap regression. [GCC/Clang CI passed](https://github.com/ARDev1161/libodom/actions/runs/46203581420); M2 remains IN PROGRESS. See [backend catalog](backends.md) for candidate square-root, iterated, cubature, error-state, IMM, graph and particle modules. Prioritize M5 health/trust and M3 lifecycle before expanding advanced backends; no fake factories.

- Independent build profiles and lightweight default: [e5be85b](https://github.com/ARDev1161/libodom/commit/e5be85bc29405ecb606b7e2a11cfc8450f58d28f), EKF default, UKF opt-in, compiler CI tests both and extra jobs test core-only, EKF-only and UKF-only. [CI](https://github.com/ARDev1161/libodom/actions/runs/46203726870) in_progress at recording.
