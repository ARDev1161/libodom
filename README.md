# libodom
Middleware-independent C++17 multi-sensor odometry and localization fusion.
Design: [documentation](https://github.com/ARDev1161/libodom/tree/documentation).

Experimental planar EKF: wheel twist, gyro, scaled optical flow velocity and aligned AHRS yaw. Per-sensor rigid extrinsics and injected model registry. No global estimator, bias estimation, correlation handling or delayed replay yet. Do not combine AHRS and gyro from the same IMU as independent evidence. Local validity currently means fresh accepted data, not full observability. Unobserved axes in the planar output use large placeholder covariance. No deployment on a robot until validated.

Requires Eigen3. Build: `cmake -S . -B build && cmake --build build && ctest --test-dir build --output-on-failure`.
