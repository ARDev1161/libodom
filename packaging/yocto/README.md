# Initial Yocto integration

Copy the recipe into the owning robot's existing Yocto layer; this directory is not a standalone layer. It pins a libodom source commit and its MIT header-only numerical dependency. The layer must provide Eigen (e.g. the appropriate meta-openembedded layer for that Yocto release). No ROS is required. The default package enables EKF only; additional supported lightweight components are optional PACKAGECONFIG features. Graph, MRPT, IMM and spatial dependencies remain deliberately OFF until separately audited and pinned for that build.

Example layer configuration:

```conf
PACKAGECONFIG:pn-libodom = "ekf ukf encoder imu-evidence"
```

Fetch while network access is authorized, populate the shared DL_DIR/premirror, then set BB_NO_NETWORK = "1" and rebuild. CMake fetches are disabled regardless of BitBake network policy. Static library archives belong to libodom-staticdev; headers/CMake imports to libodom-dev; notices to libodom. A dependent recipe uses DEPENDS += "libodom" and links selected installed odom:: targets using find_package(libodom CONFIG REQUIRED COMPONENTS odom mherb). For SDK consumer builds install libodom-dev and libodom-staticdev in the target SDK along with Eigen development headers. The recipe is pinned to the verified export implementation; later source revision updates must be intentional.

Validation boundary: this recipe is prepared for integration, not a tested BitBake build against the actual QCM6490/RB3 SDK. The CI ARM64 GNU/QEMU cross build is an architecture smoke test, not a Yocto image or hardware validation. Confirm Yocto release, layer availability, actual SDK and package QA before deployment; no automatic flashing.
