# libodom
Middleware-independent C++17 multi-sensor odometry and localization fusion.
Design: [documentation](https://github.com/ARDev1161/libodom/tree/documentation).

Experimental planar estimator: wheel twist, gyro, scaled optical flow and aligned AHRS yaw. Rigid extrinsics and injectable measurement registry. Filter numerical operations are delegated to a separate backend via IPlanarFilter; the initial backend is unmodified upstream mherb/kalman EKF. Select at construction: PlanarEstimator(make_mherb_ekf()). UKF and GTSAM are not implemented yet. No global estimator, bias estimation, correlation handling or delayed replay yet. Do not fuse AHRS and its own gyro as independent evidence. Local validity indicates freshness, not observability. Not validated for autonomous operation.

Requires Eigen3. Build: `cmake -S . -B build && cmake --build build && ctest --test-dir build --output-on-failure`. For offline/Yocto, supply pinned upstream headers with `-DLIBODOM_KALMAN_INCLUDE_DIR=/path/to/kalman/include`. Disable optional backend with `-DLIBODOM_WITH_MHERB=OFF` and inject another implementation. See THIRD_PARTY.md.
