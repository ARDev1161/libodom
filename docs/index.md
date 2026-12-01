# libodom

Extensible multi-sensor odometry and localization fusion library in C++.

Middleware-independent core for continuous local odometry and global pose correction. Multiple sensor instances, timestamped extrinsics and runtime configuration are first-class design requirements.

Project-authored code and documentation: [Apache-2.0](https://github.com/ARDev1161/libodom/blob/dev/LICENSE). Third-party licenses remain separate; [dependency notices](https://github.com/ARDev1161/libodom/blob/dev/THIRD_PARTY.md).

## Mathematical foundations

The Russian-language [AMR theory handbook](https://github.com/ARDev1161/amr_architecture/tree/main/docs/theory) is the central reference for probability, SE(2)/SE(3), sensor models, Bayesian estimation, NIS/NEES, observability, source correlation, fault recovery and LiDAR quality. This repository remains the source of truth for libodom implementation contracts, configuration and validation.

## Project goals

**Lightweight, fault-tolerant, sensor-agnostic odometry fusion.**

libodom prioritizes continuity of usable odometry under sensor degradation and failure, with low and predictable computational overhead. Its initial target is mobile ground robots sharing compute resources with navigation, perception and other workloads.

- **No mandatory sensor:** no IMU, wheel encoder, camera or other specific sensor is required by the core architecture. Any compatible source or combination of sources may initialize and sustain the observable components of odometry.
- **Graceful degradation:** tolerate loss, timeout, corruption or degradation of individual sources without restarting the estimator. Continue with the remaining informative measurements, including a single sufficiently informative odometry source.
- **Uncertainty and adaptive trust:** keep measurement covariance, source health and runtime trust distinct. Use quality indicators, freshness, innovation consistency and independent leave-one-source-out cross-validation with provenance to adjust effective uncertainty or reject invalid measurements. Support optional source-local beliefs and multimodal backends; see [probabilistic fusion](probabilistic_fusion.md). Disagreement alone does not identify the faulty source.
- **Explicit observability:** never invent unmeasured motion or claim full odometry when only partial motion is observable. Report uncertainty, freshness and component validity; the application decides whether continued motion is safe.
- **Runtime reconfiguration:** add, disable, remove and recover compatible sensor instances while preserving local pose continuity, subject to backend capabilities and valid time/frame alignment.
- **Low overhead:** prefer small state vectors, bounded history and predictable processing; avoid mandatory graph optimization, GPU, or sensor-specific SDKs. Reuse existing numerical filters behind interchangeable backend interfaces rather than reimplementing them.

### Target use case

A ground-facing tracking camera provides metric optical or visual odometry when texture and tracking quality permit. Wheel odometry provides redundancy; gyro and other sources contribute independently observable quantities. During wheel slip or camera tracking loss, the estimator should adapt to available evidence; after camera disconnection, it should continue with usable wheel measurements, and vice versa when camera odometry is sufficient. A gyro alone cannot observe translation.

Unlike IMU-centric factor-graph systems such as Holistic Fusion, the lightweight default backend must not depend on a designated propagation sensor. Advanced graph-based estimators may be optional, but must declare their own sensor requirements and must not impose them on the core.

These are design targets, not claims of implemented or validated behavior. Acceptance requires replayable fault-injection scenarios (including single-source operation, dropout, misleading measurements and recovery), uncertainty/continuity checks, and CPU, memory and latency measurements on representative hardware. No accuracy or performance superiority is claimed without comparative evidence.

[Source code (dev)](https://github.com/ARDev1161/libodom/tree/dev) · [Repository](https://github.com/ARDev1161/libodom)

```{toctree}
:maxdepth: 2
:caption: Design and development

architecture
backends
mrpt_backend_review
mrpt_particles_review
gaussian_sum_review
ros2_integration
operator_validation
global_recovery_comparison
spatial_contract_draft
m11_benchmark
m11_integrity_review
linear_ckf_review
imm_backend_review
gtsam_backend_review
ceres_backend_review
holistic_fusion_review
backend_comparison
measurements
probabilistic_fusion
track_fusion_review
lidar_odometry_review
sensor_producer_contract
model_quality_profiles
runtime_configuration
roadmap
execution_plan
baseline_audit
validation
adr/0001-scope
adr/0002-numerical-backends
```
