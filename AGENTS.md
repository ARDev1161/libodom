# Development
Work in dev, main release-only. See documentation branch for architecture and roadmap. Keep implementation out of documentation. Top-down: facade, contracts, end-to-end path, then algorithms. Add functional tests for significant behavior; do not mark milestones PASS without evidence. No ROS dependencies in core. Keep unsupported capabilities explicit. Do not merge main automatically.

Project-authored code: Apache-2.0. Preserve all upstream license and copyright notices; review new dependency licenses before integration. RF2O GPLv3 must remain separate from libodom targets; never vendor/link it. Keep main release-only.
