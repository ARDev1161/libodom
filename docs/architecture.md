# Architecture
## Current versus target
This page describes target architecture unless explicitly identified as implemented. See [M0.03 baseline audit](baseline_audit.md) for verified API and tracked gaps. Prior to M5.09 local_valid was freshness only; the new local rank and gap contract is described below. Neither is permission to move.
## Goal
Continuous robot odometry and independent global localization from heterogeneous, asynchronous observations, for mobile robots. First release planar; SE(3) frame and pose contracts from the outset. No manipulation, mapping, driver or planner functionality.
## Top-down data flow
```mermaid
flowchart TD
 A[Application / future odom_ros2] --> F[Fusion facade]
 F --> R[Source registry / config transaction]
 F --> T[Timestamped transform provider]
 F --> Q[Validation / bounded time queue]
 Q --> H[Health / innovation gate]
 H --> L[Local estimator]
 H --> G[Global estimator]
 L --> G
 L --> O[Continuous odom state]
 G --> P[Map correction and validity]
 F --> D[Diagnostics and replay]
```
Public facade: configure, submit, advance, snapshot, diagnostics, reset. Source instance IDs are arbitrary unique strings, independent of sensor type. Model registry resolves a measurement model ID to implementation. A single model can serve many source instances with independent calibration, noise, timing and health. Core receives normalized observations, not ROS messages. ROS adapter/pluginlib belongs in odom_ros2. C++ registration/factory injection first; stable binary plugin ABI not promised.
## Estimation
Local state is pose, body twist, covariance, timestamp and observability/validity. Initial planar backend estimates x,y,yaw,vx,vy,yaw_rate; optional biases later. No hard nonholonomic constraint unless configured. Local pose is continuous across global corrections and source changes. Global state combines absolute observations with local trajectory to estimate map alignment; T_map_odom = T_map_base * inverse(T_odom_base), at a common timestamp. No valid global output before initialization. Global corrections may jump; expose event and uncertainty. ROS wrapper owns exactly one TF publisher per edge.
## Extension boundaries
Measurement model provides residual, Jacobian(s), requirements and supported state layout. Relative factors can reference multiple time states; hypothesis distributions require a capable backend, never flattened silently. Estimator backend exposes capability negotiation, predict, update, snapshot and controlled reset. M2.05 implementation: IMotionModel is a stateless six-state planar transition/Jacobian and process covariance interface, injected via PlanarEstimator constructor; the existing constant-body-velocity model is default. Motion model owns process noise, and must support arbitrary candidate states. M2.06 adds construction-time MotionModelRegistry and semantic planar6 compatibility checks (CI pending). Differential, omnidirectional, Ackermann and 6DoF models remain planned. Transform provider resolves T_base_sensor(t), reference frames and optional extrinsic covariance; dynamic mount requires relative twist/acceleration where needed. No identity fallback for missing TF.
## Correlation
Track provenance, correlation group, upstream source IDs, reset epoch and sequence. VIO IMU and fused SLAM odometry may share inputs. Default policy rejects known duplicate evidence / unsupported correlations; later conservative fusion or explicit cross covariance. Do not claim independence from different topic names. Global health monitors consistency, cannot identify a bad sensor from two disagreeing sensors alone.
## Boundaries
C++17, Eigen for production numerical backends, CMake, Linux x86_64/arm64, Yocto friendly, optional GTSAM. No compulsory ROS, network, GPU or sensor SDK. One serialized engine writer initially; immutable snapshot copies. Bounded queues/history; explicit status on overflow, stale data, missing TF, invalid covariance and unsupported model. No real-time guarantee until measured.

## Numerical filter backend policy
Prefer existing third-party implementations; no in-house Kalman recursion. PlanarEstimator owns motion/measurement models, chronology and state output; IPlanarFilter is an injectable numerical strategy with nonlinear callbacks and posterior transfer. The first optional backend target odom::mherb wraps the upstream EKF. External library headers stay private to the adapter. An optional UKF adapter uses a local angular chart and refreshed sigma points; it requires separate verification. Future graph and particle backends implement IEstimatorBackend directly, rather than forcing their history or multi-modal posteriors through IPlanarFilter. See [Composable estimation backends](backends.md). Construction-time selection is available; runtime replacement and safe posterior transfer are future work.

## Source ownership, uncertainty and independent trust
Target SensorInstance owns an IDataSource lifecycle, configuration/state, measurement model, optional uncertainty model and trust policy. TemporalCoordinator supports bounded asynchronous processing; forecast is read-only. Independent peer-based validation excludes tested and dependent evidence, including history. Optional per-source beliefs and multimodal backends retain uncertainty and distinct peaks without imposing full per-source filters on the default. See [probabilistic source fusion](probabilistic_fusion.md).

## Sensor producer boundary
Upstream nodes or optional stock ISourceProcessor modules produce physical observations/covariance and objective typed evidence. Core performs generic consistency, timing, uncertainty and final trust. Stock numeric modules handle common wheel/IMU/GNSS/LiDAR inputs without requiring custom user plugins; CV remains upstream and full scan registration separately optional. See [sensor producer contract](sensor_producer_contract.md).

Optional local LiDAR processor estimates relative motion from consecutive scans only. External SLAM owns map-based localization, map construction and loop closure. Shared scans and fused motion priors must be reflected in provenance; do not feed dependent SLAM corrections back as independent local measurements.

Default resource profile targets a fraction of one RK3588 Cortex-A55 core; bounded workloads, no compulsory heavy backend, density raster or per-source full estimator. See [validation](validation.md) for provisional CPU budget and measurements.

Owner accepts up to 50% of one A55 for default enabled odometry pipeline; optimize toward 10%. Optional RF2O is a separate ROS 2 process selected by a future build profile, not a linked core backend.

M3.02a/b/c verified: SensorInstance now owns IDataSource and optional ISourceProcessor; callbacks use a weak mailbox, bounded event count and generation checks. Fusion drains on serialized caller thread. Direct submit remains. Raw NumericSample and separate QualityEvidence are accepted transport envelopes; evidence currently returned, not fused. [442cc26](https://github.com/ARDev1161/libodom/commit/442cc2629e505da7e0fb3dc278afda81137954d6); [CI 46212048212](https://github.com/ARDev1161/libodom/actions/runs/46212048212) success (five jobs).

M3.03/04/05/05a verified: TemporalCoordinator owned by Fusion provides acquisition-time reorder and immediate policy selection, bounded queue and inclusive watermark; direct submit compatibility. Replay/fixed lag not yet available. [28421a2](https://github.com/ARDev1161/libodom/commit/28421a2f27a07832a326459291a220e8ea56fcd3); [CI 46212312930](https://github.com/ARDev1161/libodom/actions/runs/46212312930) success (all five jobs).

M3.06/07/07a/07b verified: opaque immutable backend checkpoints, opt-in bounded suffix replay on compatible deterministic Gaussian estimators, no TF lookup changes for historical events. Forecast exposes read-only future estimate/trajectory; not a new observation. [77415b2](https://github.com/ARDev1161/libodom/commit/77415b2582f8e7c74a4cf6236174aac55b225252); [CI 46216652909](https://github.com/ARDev1161/libodom/actions/runs/46216652909) success (five jobs).

M3.08/09 verified: explicit timeline_epoch in estimates, reset modes preserve local pose or deliberately reset origin. All previous generations/checkpoints invalidated. No silent local reset or backward time inference. [1e4aa69](https://github.com/ARDev1161/libodom/commit/1e4aa69400d0ca378eb1d625585a9bd88d4c798f); [CI 46216834041](https://github.com/ARDev1161/libodom/actions/runs/46216834041) success (five jobs).

M5.01/01a/02 verified: per-source health diagnostics and bounded schema-validated quality evidence cache in Fusion registry. Motion and evidence statuses separate; no trust/gating policy yet. [9bdab5f](https://github.com/ARDev1161/libodom/commit/9bdab5f782a3613ab475d34771d52ef54032aae2); [CI 46217081042](https://github.com/ARDev1161/libodom/actions/runs/46217081042) success (five jobs).

M5.03/04 verified: optional innovation reports and gate using backend-specific moments. Default path skips extra diagnostics. No independent attribution from NIS. [4dd20e4](https://github.com/ARDev1161/libodom/commit/4dd20e425981f65749b62c26b8f810d4c747ba12); [CI 46217359665](https://github.com/ARDev1161/libodom/actions/runs/46217359665) success (five jobs).

M5.05 verified: optional adaptive covariance multiplier tracked separately from source health, configured scale and future cross-source trust. No independent fault attribution. [bc20b51](https://github.com/ARDev1161/libodom/commit/bc20b515206cb6638ce42920a7a9a81c59b9111d); [CI 46217605729](https://github.com/ARDev1161/libodom/actions/runs/46217605729) success (five jobs).

M5.06/07/08 verified: conservative provenance admission and evidence ledger precede correction; same-time pair consistency diagnostic separate from fused prior. No automatic trust change yet. [214d157](https://github.com/ARDev1161/libodom/commit/214d15711d99ae8538233950beb600f5750396fe); [CI 46217916315](https://github.com/ARDev1161/libodom/actions/runs/46217916315) success (all five jobs).

M5.09/10/11 verified: planar_observability contains physical and assumption-supported coordinate axes and ranks from recent effective-noise-whitened Jacobians, plus posterior standard deviations. The state order is odom x/y/yaw and body vx/vy/wz; this is local instantaneous rank, not a proof of global or historical observability. Source removal/reset invalidates its recent information but not old posterior contributions. local_valid now requires all three current twist directions supported, some physical evidence and no unresolved gap. Coasting is limited by min(coast_timeout (default 1 s), max_time_gap); after the budget, hold last committed pose and mark prediction_held/trajectory_gap. Unknown skipped motion is not a zero-velocity measurement. Pose covariance absent (pose standard deviations infinite), while a conditional local chart with uncertain velocity can resume incremental estimation. motion_valid may recover independently; local_valid stays false until deliberate reset/reanchor. Pose-dependent observations reject during unresolved gap; M4 global alignment is separate. Checkpoint/replay includes these flags and recent evidence. No guarantee of full trajectory accuracy after partial observations or of production safety. [4c47987](https://github.com/ARDev1161/libodom/commit/4c4798762226bdde5c04ac6b2547695f54ab908d); [CI 46257216599](https://github.com/ARDev1161/libodom/actions/runs/46257216599) success (all five jobs).

M5 acceptance distinguishes a validated synthetic planar prototype from physical safety; see [validation](validation.md) for measured fault replay and benchmark evidence, limitations and M11/M12 boundaries.

M4.01/02 pending CI: optional LocalPoseHistory in Fusion (capacity zero disables it), bounded count/age and interpolation gap, exact samples retain covariance; interpolated mean uses linear translation and quaternion slerp, with no invented covariance. Local validity and trajectory gaps constrain interpolation; successful delayed replay invalidates superseded historical poses. GlobalAnchor names map/odom/base and epoch, observation time and observed axes; compose_global_pose is read-only, requires a compatible complete anchor and valid local pose, with conservative first-order covariance 2*(Ja Pa Ja^T + Jl Pl Jl^T) for unknown cross-correlation. Geometry-only composition is explicitly not a valid global estimate. No global estimator, source admission, anchor freshness or correction-event policy yet. [4925d09](https://github.com/ARDev1161/libodom/commit/4925d0949000f1bac6da12c9463226f34c2b789b); [CI 46258273624](https://github.com/ARDev1161/libodom/actions/runs/46258273624) pending.
