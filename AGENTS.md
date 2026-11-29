# Development
Work in dev, main release-only. See documentation branch for architecture and roadmap. Keep implementation out of documentation. Top-down: facade, contracts, end-to-end path, then algorithms. Add functional tests for significant behavior; do not mark milestones PASS without evidence. No ROS dependencies in core. Keep unsupported capabilities explicit. Do not merge main automatically.

Project-authored code: Apache-2.0. Preserve all upstream license and copyright notices; review new dependency licenses before integration. RF2O GPLv3 must remain separate from libodom targets; never vendor/link it. Keep main release-only.

Platform boundary: libodom is ordinary portable CMake; odom_ros2 is ordinary ROS 2/ament. Validate x86-64 and AArch64 independently of a robot OS. Robot-specific SDK, Yocto/BitBake recipes, image integration and deployment are out of scope; no platform-specific packaging gates. Keep generic install/export and offline cross-build support.
