# libodom
Middleware-independent C++17 multi-sensor odometry and localization fusion.
Design: [documentation](https://github.com/ARDev1161/libodom/tree/documentation).
Initial M1 facade, source registry and injectable backend. No production estimator yet; only a test backend in the smoke scenario. No ROS dependency.
Build: `cmake -S . -B build && cmake --build build && ctest --test-dir build --output-on-failure`.
