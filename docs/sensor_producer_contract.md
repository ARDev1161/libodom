# Sensor producer and quality evidence contract

Owner-approved boundary, 2026-11-29. Target contract, not implemented API. libodom is sensor-agnostic: raw sensor processing, image quality, scan matching, signal processing, hardware self-tests, object detection and device-specific fault detection belong to upstream sensor/perception nodes or external plugins. No mandatory OpenCV, PCL, vendor SDK, ROS, or sensor-specific processing dependency in core. Sensor nodes may use any existing implementation and need not be modified if their existing outputs can be mapped by an adapter.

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

Sensor node estimates measurement and uncertainty from its own raw data and can publish diagnostic metrics. IDataSource receives and normalizes observation and optional evidence; SensorInstance owns its lifecycle. An optional independently supplied evidence provider can attach contextual data from another node, with provenance. IUncertaintyModel applies only justified geometry/noise mapping or fallback covariance. ITrustPolicy consumes validated quality/context plus independent cross-validation results. Fusion handles clocks, transforms, provenance, observability, covariance and backend inference.

If producer covariance already accounts for reported poor tracking, do not automatically penalize it again from the same quality indicator. Separate intrinsic measurement uncertainty, health status, and cross-source reliability; account for shared evidence. Missing quality metadata does not break legacy data ingestion. No automatic claim of independence from distinct topics.

## ROS 2 integration

Prefer existing nav_msgs/Odometry, geometry_msgs/TwistWithCovarianceStamped, sensor_msgs/Imu and other applicable standard messages for observations. Standard diagnostic_msgs may supply device status and key-value diagnostics through explicit typed mappings; it is not automatically synchronized with observations and is not a universal calibrated quality message. Define a versioned quality/evidence message only if existing message mappings are insufficient. Topic names, message conversions, QoS, subscriptions and evidence synchronization belong in odom_ros2, not libodom. Nodes with no extra quality topic must still work using covariance, freshness and independent consistency. Do not alter external sensor repositories without owner authorization.

## Acceptance

Replay normal observations without quality, embedded quality, separate delayed quality, invalid/stale/unknown metrics, reset epoch changes, shared upstream evidence, and covariance already adapted upstream. Demonstrate the same generic core handling several sensor types without raw data-processing dependencies. Document producer-specific quality profiles after the corresponding sensor mechanisms exist; do not implement raw computer vision or signal analysis in libodom.
