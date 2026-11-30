# odom_ros2 integration contract (M9.01)

Proposed initial CI distribution: ROS 2 Jazzy / Ubuntu 24.04, C++17, ament_cmake. Keep middleware code in a separate owner-authorized repository; libodom remains a normal CMake package. Do not require ROS or create a repository as part of this document. Distribution choice is the initial CI baseline, not an OS-specific runtime dependency. Build and test on x86-64 and native AArch64 where supported. Robot-specific Yocto/BitBake, SDK, system services and image/deployment integration belong to the robot project and are explicitly out of scope. Use standard ament/CMake dependencies and install/export; do not impose Ubuntu-only runtime logic.

## Package boundary

- `odom_ros2`: executable lifecycle node, typed ROS adapters, TF2 provider and parameter translation; link imported `odom::odom` plus explicitly enabled backend and processor targets. Select installed targets at configure time, register only those factories. Fail configuration on unavailable backend, model or component; never silently select EKF.
- Start with `rclcpp_lifecycle`, `tf2_ros`, `geometry_msgs`, `nav_msgs`, `sensor_msgs`, `diagnostic_msgs`, `std_srvs`. Add versioned custom interfaces only for genuinely missing semantics (interval start/end, typed quality and provenance, explicit estimate status); do not encode these in unrelated standard fields. Keep wrapper messages outside core.
- Default profile: planar local EKF, global alignment and particle/mixture provider optional, no mandatory sensor. No requirement for IMU unless selected backend explicitly requires it. Gaussian mixture is a bounded diagnostic/global estimator, not a local Fusion strategy or automatic map-alignment input.

## Time and TF

All normalized `Stamp` values are signed int64 nanoseconds in one ROS clock domain. Convert header sec/nanosec with checked arithmetic; reject nanosec >= 1e9 and unset stamps unless explicitly permitted for a synthetic epoch. Receive stamp comes from the same node clock, not a steady-clock latency counter. On clock jump backwards, stop admission, discard transport mailboxes, invoke explicit reset_timeline(preserve_local_pose) or configured reset_local_origin, rotate handles, rebuild subscriptions with new generation and clear pending global/interval state. No silent time adjustment or fallback to latest TF. Simulation time changes are handled at serialized boundary, and inactive/paused simulation never triggers physical extrapolation by wall time.

ITransformProvider::lookup(parent, child, stamp) uses tf2 buffer lookup at exact acquisition stamp; unavailable or malformed transform returns nullopt. Do not block indefinitely waiting for TF in the only executor thread. Static calibrated transforms are allowed; identity only for identical frame IDs. Optional moving mount velocity requires a real acquisition-time provider; no zero fallback or TF differencing. For relative observations resolve both endpoint transforms separately.

## Input mappings (initial planar profile)

| ROS message / adapter | Core model / path | Semantic rules |
|---|---|---|
| nav_msgs/Odometry, geometry_msgs/TwistWithCovarianceStamped | wheel_twist / wheel_planar_twist / metric_twist_se2 / camera_twist_se2 / vio_twist_se2 / lidar_twist_se2 | Only measured components; twist frame is child_frame_id for Odometry. Select rows x, y, yaw-rate or x, yaw-rate by model; retain cross covariance. Never treat absent vy as a zero constraint. A producer's pose and twist derived from the same evidence are not independent. |
| sensor_msgs/Imu | gyro_z or gyro_xyz; optional ahrs_yaw as separate configured source | Respect covariance[0] == -1 as unavailable and all-zero unknown covariance; require calibrated override or reject. Use actual angular velocity; planar AHRS yaw requires calibrated reference frame, quaternion validity and a justified yaw covariance. Do not fuse angular velocity and AHRS as independent when sharing evidence. Raw acceleration is not a planar acceleration model. |
| geometry_msgs/PoseWithCovarianceStamped | explicit map-relative submit_global_pose or configured local position/heading observation | Exact frame, mount and planar covariance rows 0,1,5; do not feed a fused global pose as independent local data. No fabricated heading from a position-only fix. |
| sensor_msgs/NavSatFix | optional GNSS numeric processor / submit_global_position | Explicit surveyed reference origin, covariance type and valid fix, preserve ENU and source lineage. No automatic arbitrary map origin. |
| sensor_msgs/JointState, sensor_msgs/LaserScan | optional encoder/LiDAR numeric processors | Explicit named joint calibration / scan schema and timestamp. LiDAR metrics are evidence only, not scan odometry. No device-specific SDK in wrapper. |
| Relative SE(2) interval interface | relative_pose_se2 | Both acquisition endpoints, start-sensor tangent covariance, epoch and evidence IDs; backend must advertise native joint intervals. No delta-to-instantaneous-twist shortcut. |

Map covariance submatrices by row/column, not by copying consecutive entries. Validate finite values, symmetry, positive definiteness for observations and model-specific units. Invalid/unknown covariance rejects unless a documented calibrated per-source override is provided; do not substitute arbitrary default variance. Standard topics without upstream IDs can use a configured stable stream, transport generation and monotonically assigned arrival sequence for local duplicate tracking, but this cannot detect replays after restart or establish independence. For shared scans/IMU/priors require explicit lineage in configuration or a versioned envelope. Unknown lineage is not independent.

Optional quality/context: map objective standard-message fields or numeric processors into QualityEvidence, not final trust. Additional versioned evidence transport carries source ID, source generation/producer epoch, acquisition stamp, optional sequence, producer, metric, unit, schema version, typed value, validity duration and provenance. Match current source handle and schema; stale, unknown, malformed or mismatched evidence is diagnostic/rejected. Legacy sensors do not require optional metadata. Do not fuse a diagnostic message as a physical observation.

## Configuration and lifecycle

Example logical YAML (parameter adapter flattens lists into declared ROS parameters; not yet a runnable launch file):

```yaml
odom:
  ros__parameters:
    backend: mherb.ekf
    frames.base: base_link
    frames.odom: odom
    frames.map: map
    publish.local_tf: true
    publish.global_tf: false
    temporal.policy: reject_late
    temporal.capacity: 64
    temporal.reorder_window_ns: 0
    sources: [wheel, imu]
    source.wheel.topic: /wheel/odom
    source.wheel.adapter: odometry_twist
    source.wheel.model: wheel_twist
    source.wheel.sensor_frame: base_link
    source.wheel.reference_frame: odom
    source.wheel.enabled: true
    source.wheel.noise_scale: 1.0
    source.imu.topic: /imu/data
    source.imu.adapter: imu_gyro
    source.imu.model: gyro_z
    source.imu.sensor_frame: imu_link
    source.imu.reference_frame: odom
    source.imu.enabled: true
    source.imu.noise_scale: 1.0
```

Arbitrary IDs, repeated models and empty source set. Parameters include QoS, timeout, target, explicit covariance override, evidence schemas, provenance, optional model and health policies, motion model, bounded temporal/history capacities, global alignment and backend options. Validate all names, capabilities, queue bounds and calibrated values before activation; no implicit default physical sensor data. Example values are illustrative, not BeerBot calibration.

One serialized engine writer (mutually exclusive callback group or dedicated event consumer); subscriptions enqueue bounded generation-tagged events, never race with config/reset/snapshot. Separate receive/processing time. Configure builds candidate registry, backend, source configs, TF and subscriptions; activation enables admission; deactivate stops/drains callbacks and suppresses publication; cleanup releases state. For live source parameter updates prepare candidate resources before serialized commit, call configure_sources once, install handles/subscriptions only after success. Reject updates requiring active backend/layout/frame change, unsupported resource transaction or history policy; compatible EKF/UKF switch only via explicit service, with replay boundary. Backend replacement otherwise lifecycle reconfigure, not seamless. Failures preserve old configuration; publish revision/status. Use explicit services for source reset, timeline reset and global relocalization; not arbitrary parameter side effects. ROS parameter callbacks must not report success before application commit.

## Outputs and ownership

- Local `nav_msgs/Odometry`: header.frame_id=odom, child_frame_id=base_link, acquisition stamp of estimate (not publication now); pose in odom, body twist in base. Publish only valid estimates with covariance; planar unobserved z/roll/pitch use explicit configured large variance (not zero confidence) and documented mask via status. Do not publish held/invalid state as fresh valid odometry; status continues, even when odometry suppressed. Never fill missing pose/twist covariance with zero or fabricate a pose.
- TF odom->base_link only when configured owner and local estimate valid. map->odom only when configured owner, full fresh anchor and valid local composition. Global correction events can jump map->odom; never rewrite local history/TF as a global correction. External SLAM, RF2O and libodom cannot simultaneously own the same edge. A stopped TF publisher does not erase cached transforms: consumers must enforce age/validity.
- `diagnostic_msgs/DiagnosticArray` with source generation, counters, freshness, status, innovation/NIS, configured/adaptive noise and trust separately; node status reports local/global validity, prediction_held, trajectory_gap, physical/supported axes, epoch, revision, queue pressure and actual estimate stamp. Typed status interface required before consumers can rely on masks; diagnostics not a substitute for safety supervisor.
- Optional global pose, anchor/relocalization events, hypothesis distributions and on-demand fields are separate outputs. No posterior-to-local feedback, no implicit maximum/mean flattening. Forecast is explicitly separate from actual estimate.

## RF2O and test boundary

OFF by default. ON must resolve a pinned separately installed executable at audited commit b38c68e46387b98845ecbfeb6660292f967a00d3 or a separately approved fixed fork, not link GPLv3 sources. Current upstream lacks usable published covariance, hardcodes lateral velocity, and has initialization/scan-shape issues; do not advertise a compatible producer until actual interval/covariance/provenance and startup fixes are verified. Disable its TF and ground-truth seeding. Retain license/distribution review. Missing compatible executable must fail explicitly. See [LiDAR review](lidar_odometry_review.md).

Acceptance: ROS 2 CI builds core via installed package, tests configure/activate/deactivate, exact timestamp TF and missing TF, unknown covariance rejection, multiple instances, generation rotation, time jump, disabled sources, dropout and valid/invalid output. Synthetic bag fixture uses no live hardware; record deterministic replay and output stamps/frames, validate no duplicate TF owner. Real robot, deployment and target performance deferred to owner-controlled M12. This is a design contract, no ROS package implementation or hardware claims.

## Implementation tracking (2026-11-30)

Owner-created public odom_ros2 is now the authorized wrapper repository. Initial implementation [odom_ros2 PR #1](https://github.com/ARDev1161/odom_ros2/pull/1) c1d1b724, [Jazzy CI 46326774755](https://github.com/ARDev1161/odom_ros2/actions/runs/46326774755) pending. Actual features and limitations are described in the PR and README; the broader contract above remains the acceptance target, not a claim of completed implementation. No robot OS scope.

Initial implementation verification: [odom_ros2 PR #1](https://github.com/ARDev1161/odom_ros2/pull/1) [CI 46326774755](https://github.com/ARDev1161/odom_ros2/actions/runs/46326774755) 2/2 x86/AArch64 with actual ROS graph smoke, merged f9f9d0c3. Missing TF, invalid covariance, valid acquisition-stamped output, stale suppression and lifecycle reset verified. [odom_ros2 PR #2](https://github.com/ARDev1161/odom_ros2/pull/2) adds explicit runtime controls and provenance/NIS options; [CI 46327210530](https://github.com/ARDev1161/odom_ros2/actions/runs/46327210530) pending. Remaining design contract is not yet implemented.

Runtime controls PR #2 verified 2/2 both architectures and integrated dev. PR #3 adds versioned typed evidence/status and real SQLite rosbag fixture with /clock and rotated TF; [CI 46327898369](https://github.com/ARDev1161/odom_ros2/actions/runs/46327898369) pending. Global alignment and additional source adapters not yet exposed.

PR #3 [CI 46327898369](https://github.com/ARDev1161/odom_ros2/actions/runs/46327898369) verified typed quality/status and real serialized rosbag replay (21 samples, 2s, rotated rigid TF, sim time pause/rewind/reset); merged 308440ad. PR #4 optional installed backend catalog is draft [CI 46328154032](https://github.com/ARDev1161/odom_ros2/actions/runs/46328154032). Global alignment and standard processor bridges remain open.

Integrated ARM discovery timeout (not a numerical failure) reopened TF/replay acceptance. PR #6 isolates graph domains and launches installed executable directly; actual cause not confirmed until repeat verification. PR #4 adds selection of installed estimator modules, optional heavy backend branches not yet verified in ROS CI. PR #5 adds explicit map alignment/global pose and TF without local feedback. Both stacked drafts contain isolation fix; CI pending.

## M9 integrated implementation and acceptance boundary

The actual installed ROS 2 package now exposes configurable local source adapters for planar twist, partial metric motion, gyro and AHRS, GNSS, encoders, LiDAR quality, and native relative intervals. Adaptive noise/cross-validation are explicit and provenance checked. Lifecycle services, TF2 and bag replay run natively on x86-64 and AArch64. Global pose/alignment is separate from local state; correction revision and TF freshness are explicit; weighted particles and Gaussian mixture outputs remain complete distributions, and calibrated particle selection requires an explicit service request. No implicit feedback or mandatory IMU. See odom_ros2 README and execution plan for the exact parameter/API matrix and CI evidence.

RF2O is an optional separate process (OFF by default), not a linked library. Its calibrated pair-local output uses actual scan endpoints and nonoverlapping acquisitions. Core fixed-lag graph can create exact future endpoint keys through motion factors, but does not invent missing historical states; asynchronous intervals with absent past keys reject. The native GTSAM installed launch/graph test on x86-64 now passes repeated independent intervals including reset, with deterministic /clock. Wrapper PR #15 e1312fd, CI 46341563942 3/3 green, merged fac2629; integrated dev CI 46342062972 3/3 PASS. Core #17 991e3fb 20/20 native matrix and ARM64/QEMU green, merged f76b179. RF2O #5 997c5ea 3/3 green, merged 64a994f and integrated dev 3/3 green. Real covariance calibration and asynchronous multi-sensor replay/performance remain owner-led M11/M12; no production accuracy or heavy-backend ROS ARM graph claim. No OS-specific packaging.


M9 automated implementation PASS (2026-11-30). Final merged code: libodom dev f76b179b2fea3557c25781c4e26ec3241c940722 [CI 46341879809](https://github.com/ARDev1161/libodom/actions/runs/46341879809) 20/20, [ARM64 CI 46341879820](https://github.com/ARDev1161/libodom/actions/runs/46341879820) 1/1; RF2O dev 64a994f285a0b8d4f44822ba93440db73573efb6 [CI 46341372384](https://github.com/ARDev1161/rf2o_laser_odometry/actions/runs/46341372384) 3/3; odom_ros2 dev fac262920e969a2908872c617b3f5713fde6fe59 [CI 46342062972](https://github.com/ARDev1161/odom_ros2/actions/runs/46342062972) 3/3, RELATIVE_GRAPH_PASS and RF2O_GRAPH_END_TO_END_PASS. Exact tested PR trees equal merged trees. M9.10/M9.12 remain TODO until owner-led M12; M9.09b NOT APPLICABLE by owner decision. Missing historical graph keys still reject; no real calibration or hardware accuracy claim. M10 draft next; no release or main changes.
