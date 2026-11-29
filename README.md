# libodom
Middleware-independent C++17 multi-sensor odometry and localization fusion.
Design: [documentation](https://github.com/ARDev1161/libodom/tree/documentation).

Experimental planar estimator: wheel twist, gyro, scaled optical flow and aligned AHRS yaw. Rigid extrinsics and injectable measurement registry. Filter numerical operations are delegated to a separate backend via IPlanarFilter; the initial backend is unmodified upstream mherb/kalman EKF. Select at construction: PlanarEstimator(make_mherb_ekf()). An optional (enable with `-DLIBODOM_WITH_MHERB_UKF=ON`) upstream UKF adapter and application-owned BackendRegistry allow selection at construction. GTSAM is not implemented yet. No global estimator, bias estimation, correlation handling or delayed replay yet. Do not fuse AHRS and its own gyro as independent evidence. Planar local validity requires recent support of all planar twist axes and no unresolved trajectory gap. See planar_observability for separate physical and assumption-supported axes; this is instantaneous local rank, not global pose observability. Not validated for autonomous operation.

Requires Eigen3. Build: `cmake -S . -B build && cmake --build build && ctest --test-dir build --output-on-failure`. For offline/Yocto, supply pinned upstream headers with `-DLIBODOM_KALMAN_INCLUDE_DIR=/path/to/kalman/include`. Disable optional backends independently with `-DLIBODOM_WITH_MHERB=OFF -DLIBODOM_WITH_MHERB_UKF=OFF` and inject another implementation. Link `odom::mherb` and/or `odom::mherb_ukf`, include `odom/backends/mherb.hpp`, register the desired factories and call `registry.create("mherb.ekf")` or `registry.create("mherb.ukf")`. Unknown IDs return null; no silent fallback. UKF uses local Gaussian yaw charts; broad heading uncertainty is rejected. No hot-switching of active posterior yet. See THIRD_PARTY.md.

Planar motion is independently injectable via `IMotionModel` (transition/Jacobian and process covariance); `PlanarEstimator` accepts it as the optional fourth constructor argument. The existing constant-body-velocity model is the default. Custom models own their process noise; select custom models using an application-owned MotionModelRegistry.

## License
Project-authored code is licensed under [Apache-2.0](LICENSE). Third-party components retain their original licenses; see [THIRD_PARTY.md](THIRD_PARTY.md). RF2O is GPLv3 and is not linked or bundled into libodom; future optional integration will use a separate ROS 2 executable.

Motion selection: `auto models=odom::default_motion_models(); auto motion=models.create("planar.constant_body_velocity");` Check the result before passing it to PlanarEstimator; null from the registry means selection failed, while an omitted/null constructor argument intentionally selects the default. Register custom factories with explicit `planar6` layout; incompatible declared or actual layouts are rejected. No runtime switching of an active posterior.

## Runnable example
Build with default EKF (or enable UKF with `-DLIBODOM_WITH_MHERB_UKF=ON`). Run `./build/odom_planar_example mherb.ekf` or `./build/odom_planar_example mherb.ukf`. Install executable via `cmake --install build --prefix /tmp/libodom-example`. Core package export is planned separately. This is a synthetic one-second straight-line example, not hardware validation.

## Source configuration
`configure_sources` atomically replaces the full desired source set. Unchanged configurations retain their handle and diagnostics. Changed configurations and explicit `reset_source` issue a fresh generation; stale handles are rejected and sequence numbering can restart. Pose/posterior and the global time cursor are not reset. Changes apply only at serialized caller boundaries. `config_revision()` identifies successful configuration changes; a failed/no-op transaction does not increment it. Source transport lifecycles and delayed replay are not implemented yet.

Long outages: bounded coast (default 1 s, also limited by max_time_gap), then hold the last committed pose, mark trajectory_gap and omit accumulated pose covariance. Resume incremental velocity estimation in a conditional local chart without claiming a continuous known trajectory. An explicit reset_local_origin starts a new valid gauge. No automatic global reanchor.

## Fault replay and CPU benchmark
Use `-DLIBODOM_BUILD_BENCHMARKS=ON` (and enable UKF if desired). Run `./build/odom_benchmark_ekf healthy 3000` and `./build/odom_benchmark_ekf degraded 3000`, or use the UKF executable. Synthetic 100 Hz groups, up to three metric twist sources, quality and cross-validation, one snapshot per group, warmup excluded. Reports CPU time per simulated second, p95/p99 group wall latency and Linux process peak RSS. CI runs both profiles; not a target hardware benchmark or a full ROS/RF2O/SLAM pipeline. No wall-time pass threshold on shared CI hardware.
