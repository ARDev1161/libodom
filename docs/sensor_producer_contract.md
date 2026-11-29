# Sensor producer and quality evidence contract

Owner-approved boundary, 2026-11-29. Target contract, not implemented API. libodom core is sensor-agnostic. Typed numeric sensor preprocessing may be supplied by built-in optional modules; expensive image processing, hardware access, object detection and full scan matching stay outside the default core. Final trust is always computed by libodom, not delegated to an upstream quality score. No mandatory OpenCV, PCL, vendor SDK, ROS, or sensor-specific processing dependency in core. Sensor nodes may use any existing implementation and need not be modified if their existing outputs can be mapped by an adapter.

## Built-in sensor processing modules (refined design)

Do not make every sensor-node developer write a plugin or accept a self-reported quality score as truth. Ship reusable, configurable sensor processing modules as part of libodom, independently selectable at build/construction time. An IDataSource receives typed data from ROS 2, file or other transport. An optional ISourceProcessor turns typed numeric samples into normalized observations and objective quality/context evidence; SensorInstance owns its per-source processor state. A direct normalized-observation path remains available. Fusion core remains independent of device/transport and optional processing dependencies. Keep processors in separate targets with transport-neutral contracts. Exact names and module dependencies are provisional.

| Built-in profile (target) | Typed inputs | Computation / boundary |
|---|---|---|
| Wheel | Encoder ticks, joint position or angular velocity, timestamp, wheel geometry, optional current/contact | Tick wrap/reset, conversion and interval covariance, individual-wheel model, rate/acceleration plausibility. Slip attribution needs independent motion evidence; current alone does not prove slip. |
| IMU | Angular velocity, specific force, covariance, optional range/temperature/status | Bounded rolling numerical statistics, clipping when configured full scale is known, bias/noise checks, vibration indicators where sampling supports them. Gravity and bias observability depend on state/model; do not infer stationarity from low acceleration alone. |
| GNSS | Fix latitude/longitude/altitude, covariance, status and optional satellite/DOP metadata | Convert to configured local tangent frame with reusable geodesy implementation, covariance/frame mapping, jump and consistency checks. Receiver RF/pseudorange solution stays upstream; unknown metadata stays unknown. |
| LiDAR | Typed ranges/angles, limits, timestamp, optional normalized odometry and registration evidence | Low-cost finite/valid range fraction, coverage and simple geometry diagnostics. Raw scans alone do not establish motion, static-point fraction, people labels or scan-matching quality. Optional lightweight scan-to-scan motion processor (RF2O / sparse feature candidate), never full map-based registration in core. External LiDAR odometry remains supported; scope/dependency choice requires scheduled review. |
| Optical flow / VIO | Metric twist/delta or pose, covariance, objective feature/track/image metrics and optional height | Pixel/feature tracking, image masking, blur/occlusion estimation and other CV stay outside core. Built-in configurable mappings consume documented metrics, geometry and independent consistency; no OpenCV requirement. |

Raw here means typed numerical samples from existing drivers, not hardware access, camera pixels, raw GNSS RF, or mandatory point-cloud processing. Low-cost processing modules may use existing numerical libraries; heavyweight computer vision, scan registration or other large dependencies must not be linked into the default core. No raw SLAM/map building. Driver responsibilities stay external.

## Objective evidence instead of opaque quality

Prefer measurable evidence with known units/semantics over generic quality scores: e.g. fraction of image flagged as persistently occluded, valid pixel/feature count, tracking inlier fraction, reprojection residual in pixels, sensor height and its variance. A static pixel is not by itself proof of lens contamination (stationary camera, textureless floor, rotation/geometry and exposure can cause similar results). Upstream image analysis supplies the metric and its validity; libodom maps it to uncertainty/trust via calibrated, configurable policies and checks against independent peers. A claimed occluded area of 20 percent does not imply 80 percent reliability or a universal covariance multiplier.

Prefer stock profiles and declarative mappings of existing ROS messages/diagnostic keys to documented typed metric IDs. Common configurations require no custom C++ plugin; custom processors are for new measurement semantics or unsupported algorithms. No hardcoded universal thresholds. Missing evidence remains unknown, and producer-reported quality never overrides independent inconsistency, freshness or observable-subspace limits. Preserve covariance provenance to avoid duplicate penalties.

## Three input categories

- Motion observation: normalized physical measurement or pose belief with source handle, acquisition timestamp/interval, frame, model, observed components, covariance/likelihood, sequence/epoch and provenance. Existing conventional odometry/twist/IMU topics remain supported through adapters.
- Optional quality evidence: timestamped typed metrics and status associated with a specific source instance, measurement identity/interval when available, producer, validity duration, unit/schema, uncertainty if meaningful, and provenance. May accompany observations or arrive asynchronously on a separate stream.
- Optional auxiliary context: timestamped facts such as camera height, wheel contact, motor current, static-point fraction or motion commands. Context is not itself a pose estimate or independent confirmation of motion. Use only where a configured policy declares its meaning and evidence dependencies.

Minimum observation fields are sufficient to use a compatible legacy source. Quality absence is unknown, not zero trust, perfect quality or a reason to reject by default. Required metrics are policy-specific, not globally mandated. Producer-reported validity or quality is evidence, not libodom's final trust. A producer may provide a calibrated reliability probability, but uncalibrated quality scores must not be interpreted as probabilities.

## Extensible quality schema

Define a bounded, versioned, transport-neutral typed metric envelope with stable namespaced metric IDs, declared type, units and semantics. Typical types: finite scalar, bool, enum, bounded vector/matrix where justified. A policy declares supported metric IDs, ranges, validity/age requirements and optional/required flags. Unknown metrics are ignored or surfaced diagnostically, never silently assigned a meaning. Invalid, stale or mismatched metrics cannot affect trust. Avoid unbounded arbitrary JSON, raw image/scan blobs or hardcoded universal sensor fields in core. Exact C++ types, ROS message layout and standard-message compatibility are deferred to implementation steps.

Associate evidence by source instance and epoch plus acquisition stamp or explicit sample identity; no accidental pairing of an old quality sample with a new sensor epoch. For asynchronous context use configurable validity windows, correct clock domain and explicit missing/stale status. Process repeated evidence once for trust updates; never pretend the quality topic is an independent odometry sensor. Preserve lineage even when several nodes share one camera, IMU or upstream estimator.

## Example producer profiles

| Producer | Motion data | Optional upstream quality/context |
|---|---|---|
| Optical flow / tracking camera | Metric velocity, twist or relative pose, covariance | Tracked feature count, inlier ratio, tracking state, blur/texture score, height and height uncertainty, scale validity |
| Wheel odometry | Velocity/twist or relative pose, covariance | Encoder fault flags, contact/slip indicator, motor current, commanded velocity |
| LiDAR odometry | Relative/absolute pose, covariance | Registration residual, inlier fraction, static-point count, degeneracy or convergence status |
| IMU | Angular velocity, specific force, orientation where available, covariance | Saturation flags, vibration indicator, bias estimate/uncertainty, temperature, self-test |
| VIO | Pose/twist or relative motion, covariance | Tracking state, reprojection error, inlier count, reset/scale status, upstream sensor IDs |
| UWB | Range or position, covariance | NLOS indicator, signal quality, anchor geometry |

Examples are optional producer profiles, not universal mandatory fields or numerical thresholds. Definitions, units, calibration and valid ranges must be specified when adopting a profile. Do not compare arbitrary vendor quality scores as if they shared a scale.

## Responsibility and data flow

Sensor node or selected built-in processor estimates physical measurements and supplies objective metrics/uncertainty. External reported quality is evidence only, never final trust. IDataSource receives typed samples or normalized observations and optional evidence; SensorInstance owns its lifecycle and optional processor. An optional independently supplied evidence provider can attach contextual data from another node, with provenance. IUncertaintyModel applies only justified geometry/noise mapping or fallback covariance. ITrustPolicy consumes validated quality/context plus independent cross-validation results. Fusion handles clocks, transforms, provenance, observability, covariance and backend inference.

If producer covariance already accounts for reported poor tracking, do not automatically penalize it again from the same quality indicator. Separate intrinsic measurement uncertainty, health status, and cross-source reliability; account for shared evidence. Missing quality metadata does not break legacy data ingestion. No automatic claim of independence from distinct topics.

## ROS 2 integration

Prefer existing nav_msgs/Odometry, geometry_msgs/TwistWithCovarianceStamped, sensor_msgs/Imu and other applicable standard messages for observations. Standard diagnostic_msgs may supply device status and key-value diagnostics through explicit typed mappings; it is not automatically synchronized with observations and is not a universal calibrated quality message. Define a versioned quality/evidence message only if existing message mappings are insufficient. Topic names, message conversions, QoS, subscriptions and evidence synchronization belong in odom_ros2, not libodom. Nodes with no extra quality topic must still work using covariance, freshness and independent consistency. Do not alter external sensor repositories without owner authorization.

## Acceptance

Replay normal observations without quality, embedded quality, separate delayed quality, invalid/stale/unknown metrics, reset epoch changes, shared upstream evidence, and covariance already adapted upstream. Demonstrate the same generic core handling several sensor types without raw data-processing dependencies. Document producer-specific quality profiles after the corresponding sensor mechanisms exist; do not implement raw computer vision or signal analysis in libodom.

## Lightweight planar LiDAR odometry

Keep map construction, scan-to-map localization, loop closure and global optimization in external SLAM/localization. Optional stock LiDAR motion processor should estimate only relative planar motion from consecutive 2D range scans, with a small bounded history and no map. Feature tracking across scans is itself a form of scan-to-scan registration; do not conflate it with SLAM. Prefer evaluating existing RF2O (range flow, no explicit correspondence search) and a sparse geometric feature baseline, rather than implementing full registration machinery from scratch. References: [RF2O implementation](https://github.com/MAPIRlab/rf2o_laser_odometry/tree/ros2), [ICRA 2016 paper](https://cvai.cit.tum.de/_media/spezial/bib/jaimez2016icra.pdf). Candidate only; license/API/dependency audit and target replay required. Report relative transform or metric twist, interval and covariance/observable subspace, valid beam count, residual and geometric degeneracy where available. Corridor along-axis ambiguity, open space, moving objects, scan distortion and large inter-scan displacement must not generate false confidence. The processor must work without mandatory wheel/IMU prior; if a prior or deskew uses other sources, track lineage and correlation. SLAM and relative odometry using the same scans cannot be counted as independent witnesses. Prefer external SLAM map-to-odom correction over feeding a fused-prior-dependent SLAM pose back as independent local evidence. Keep external precomputed LiDAR odometry and optional cheap scan diagnostics supported. No new mandatory PCL/OpenCV/SLAM dependency.

RF2O upstream code is GPLv3; do not link or vendor it pending owner licensing decision. Prefer external ROS 2 odometry process for evaluation, with applicable GPL compliance; review permissive alternatives for in-process integration. Benchmark on RK3588 A55 under concurrent SLAM load. See [validation](validation.md).

### Optional RF2O build/deployment profile

Owner requests an optional RF2O component controlled by CMake, OFF by default. Implement `ODOM_ROS2_WITH_RF2O=ON` in the future ROS 2 integration/superbuild rather than linking GPL code to middleware-independent libodom. Name is a proposed API convention. When ON, resolve a pinned separately built/installed upstream GPLv3 ROS 2 executable (explicit dependency/error if unavailable), enable its launch/configuration and verify process startup, normalized odometry topic and missing-dependency handling. Do not use target_link_libraries or add RF2O sources to any libodom target. OFF must build/test offline without RF2O or ROS-specific dependencies in core. A build switch is not a runtime enable flag; launch/runtime settings independently select use and input topic, and disable RF2O TF publication when libodom owns odom->base_link. Audit upstream output covariance, relative intervals/velocity, timestamp and provenance before accepting; absent or unreliable uncertainty requires explicit conservative handling. Preserve native GPL notices, source availability/other distribution obligations, and review actual distribution. No fake no-op option before integration exists. Apache-2.0 is recommended for libodom (explicit patent grant and permissive commercial use), but owner confirmation and rights/third-party review are required before adding LICENSE. No license change made by this documentation edit.
