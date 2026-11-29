# Probabilistic source fusion and adaptive trust

Owner-approved design direction, 2026-11-29. These are target contracts, not existing implemented features. Keep default EKF lightweight. Implement gradually through [execution plan](execution_plan.md); no detailed fault thresholds or new algorithms are frozen here.

## Independent components

Each SensorInstance owns a transport-independent IDataSource lifecycle (ROS 2 topic, file, serial or application implementation), instance configuration/state, an IMeasurementModel, an optional IUncertaintyModel and an ITrustPolicy. Shared stateless models are allowed; state and calibration are per instance. Direct submit remains supported. ROS 2 subscriptions, message decoding and perception algorithms live outside the core. The TemporalCoordinator serializes timestamped observations and manages bounded late-data policies. Read-only forecast queries must not advance the committed estimator cursor.

IUncertaintyModel supplies observation covariance conditioned on time, geometry, calibration, quality and context, and optionally source-belief propagation for independently estimated odometry. Separate measurement noise R, motion process noise Q, source-belief covariance P_i, and trust t_i. Never repeatedly correct with stale samples. A source belief at a later timestamp is a prediction, not fresh independent evidence.

An optional source-local belief provider may expose Gaussian, mixture or particle beliefs with acquisition/estimate timestamps, frame, covariance or weighted hypotheses, observed subspace, lineage and reset epoch. Sources measuring only angular velocity, range, etc. supply likelihoods/constraints on observed quantities, not fabricated full odometry. Full per-source filtering is not mandatory, nor is a raster probability map.

## Adaptive cross-validation

For source i, compare its observation to an independent reference constructed without i and without dependent evidence (including previous fused contributions of i, shared upstream IMU/VIO, reused priors or duplicated data). Use same-time, same-frame and common observable components; account for uncertainty in both estimates and cross covariance when known. A normal fused-state innovation can be useful for gating but cannot by itself prove independent consistency.

A lightweight path uses independently comparable observations or a trusted independent reference and bounded evaluation budgets. A more expensive optional path can maintain leave-one-source/group-out estimates or bounded replay. Do not require one filter per source or N^2 full replays in the default. If exclusion cannot be established, label the evidence correlated/unknown and do not use it to confidently assign blame.

Use peer reliability from a previous evaluation snapshot rather than simultaneous circular trust updates. Assess quality of the reference itself, independent evidence groups, temporal/geometry support, and intrinsic quality of the tested sensor. If peers disagree, evidence is sparse, or a common-mode fault is possible, report ambiguity instead of automatically punishing the minority. A single remaining sufficient source may still contribute; absence of peers is not proof of failure or correctness. Maintain separate health, calibration uncertainty, and trust. Decrease trust on sustained independent inconsistency or intrinsic fault indicators; increase gradually on sustained agreement with adequate independent evidence and restored quality. Configurable asymmetric hysteresis, bounded updates and recovery probes even when excluded from fusion. No exact gains/thresholds until replay/calibration.

## Examples of context and evidence

| Source | Candidate degradation signals | Independent checks and limits |
|---|---|---|
| Wheel/encoder | Slip, lifted wheel, blocked wheel, abrupt changes | Compare metric floor flow, visual/lidar displacement, available angular/inertial evidence at compatible times; motor current/commands are context, not proof of movement. |
| LiDAR odometry | Dynamic crowd, too few static features, low inlier count, degeneracy, residuals | Static-point fraction or camera-derived dynamic mask statistics may arrive from external perception; independent camera odometry and wheel/IMU evidence only where observable. Dynamic masking may itself leave insufficient geometry. |
| Floor flow/camera | Height/depth uncertainty, low texture, blur, lighting, scale errors | Height/extrinsic and quality context changes observation covariance via geometry/uncertainty propagation; compare metric motion from independent sources. |
| IMU | Saturation, vibration, bias drift, timestamp errors, inconsistent gravity, temperature effects | Gyro vs independent yaw change, accelerometer vs independent velocity change with gravity/lever-arm correction. Accelerometer cannot distinguish rest from constant velocity by itself. AHRS and VIO using same IMU are not independent witnesses. |
| VIO/SLAM | Track loss, loop closure/reset, scale/geometry degeneracy | Quality statistics, independent odometry and provenance; distinguish global correction from local motion. |
| UWB/radio | NLOS, multipath, poor geometry | Quality/anchor consistency; preserve competing hypotheses rather than false precision. |

Use typed optional context with time, validity and provenance; missing context must not masquerade as good quality. Sensor-specific numeric processing and objective metric extraction may use built-in optional processors; expensive image processing and full scan matching are outside the default core. Core consumes normalized evidence via the [sensor producer contract](sensor_producer_contract.md). Final trust is not delegated to producer scores.

## Probability densities and peaks

A covariance ellipse is a contour of a probability density, not a uniform filled area. Its shape and orientation arise from covariance and projection into common state/frame/time. In a Gaussian the normalized peak height also depends on covariance determinant, so it cannot independently equal a trust coefficient. For diagnostic visualization define a separate reliability-weighted support score, e.g. sum of t_i times each normalized-to-unit-peak comparable source density. Coincident peaks reinforce visually; label this as a support score, not a normalized posterior probability. Plot posterior density separately when backend can expose it; projection/marginalization and normalization must be explicit. Do not render missing state axes as measured coordinates.

For statistically independent simultaneous observations, combine likelihoods with a prior once: p(x|z) proportional to p_prior(x) times product of L_i(z_i|x). For competing hypotheses, use a normalized weighted mixture. A robust likelihood example is t_i L_good + (1-t_i) L_fault, provided both models are calibrated and t_i is actually a calibrated reliability probability; otherwise treat trust as a policy score and use justified bounded covariance scaling/gating. Do not conflate a support heatmap with Bayesian inference or apply both a trust penalty and the same evidence-based noise penalty twice without justification. Source posteriors can share priors/history; never multiply them as independent likelihoods. Consider cross covariance, common-information removal, or conservative Covariance Intersection for compatible Gaussian estimates with unknown correlation. No universal fusion of arbitrary dependent densities is promised.

The default EKF/UKF returns a Gaussian approximation. Optional Gaussian Sum Filter/particle backends can retain multiple peaks and weights; GTSAM alone is not a guarantee of multi-hypothesis output. Do not force a mixture into one mean when that mean lies between incompatible hypotheses. Global ambiguity must not silently jump continuous local odometry. Diagnostic heatmaps are on demand, not a mandatory real-time raster computation.

## Acceptance and sequencing

First implement generic uncertainty/quality interfaces, chronology and independent trust policy with replay. Test known slip, contradictory independent peers, correlated witnesses, absence of peers, repeated/stale evidence, context changes, and recovery. After all extended sensor mechanisms exist, review per-model trust criteria and implement calibrated policies separately. Built-in numeric processors and standard metric mappings avoid requiring custom plugins for common sensors. Advanced multimodal estimation and diagnostic density sampling follow in M8. Benchmark CPU/RAM and latency against fixed-covariance baseline. Hardware-dependent thresholds require recorded data; no new sensor is mandatory in core.

M2.08a initial implementation verified: per-source immutable observation covariance hook with resolved geometry, native covariance and timestamp, no trust or source-belief covariance yet. Native noise remains default; configured noise_scale applied once to effective noise. [5a4a740](https://github.com/ARDev1161/libodom/commit/5a4a740486db1f1ef296312df3ad760c1ce185d3); [CI 46210100844](https://github.com/ARDev1161/libodom/actions/runs/46210100844) success (all five jobs).

M5.01/01a/02 pending CI: health state/reasons and typed objective evidence validation are implemented as diagnostics, not trust. Configured noise_scale unchanged, no per-sensor health-based covariance change until later policies. [9bdab5f](https://github.com/ARDev1161/libodom/commit/9bdab5f782a3613ab475d34771d52ef54032aae2); [CI 46217081042](https://github.com/ARDev1161/libodom/actions/runs/46217081042) queued at recording.
