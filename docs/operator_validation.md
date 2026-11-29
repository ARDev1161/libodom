# Operator-supervised hardware validation protocol (M9.11)

This protocol is preparation only. No automatic deployment, physical motion or safety certification. Owner/operator approves each run, controls independent emergency stop and drive enable, and decides when motion is safe.

## Preconditions

- Record robot hardware/firmware, OS/ROS distribution, libodom exact commit/build options, calibrated wheel geometry, sensor mounting transforms, clocks, sample rates and covariance/provenance configuration. Check TF ownership before enabling any motion. Record independent ground truth when available; without it, report consistency and relative repeatability, not absolute accuracy.
- Use a controlled empty test area with adequate clearance, physical barriers where appropriate, an operator within reach of hardware stop, validated independent motor watchdog and brake, and conservative limits set by owner. Check stop mechanism and command timeout with wheels stationary. The odometry library does not authorize motion. Start with motors disabled, then only owner-supervised low-speed tests after stationary acceptance.
- Record ROS bags including original measurements, TF/static TF, clock, estimator outputs, diagnostics, actual wheel feedback and independent reference where available. Preserve acquisition timestamps and build metadata. Avoid storing unrelated personal data.

## Ordered tests

1. Offline bag replay: deterministic normalized measurements, clock reset, duplicates, missing TF/covariance, invalid data, time gaps, correlated streams and source disable/re-enable. No motor commands or live deployment.
2. Stationary robot, drives disabled: inspect noise, frame signs, quaternion normalization, covariance, local/global flags, source freshness, CPU/RSS and timestamps. Disconnect/reconnect one approved input at a time only while stationary; verify invalidity/held state and operator-visible diagnostics.
3. Owner-supervised low-speed translation and rotations: compare wheel-only vs configured fusion, forward/reverse, turn, stop; lateral motion only if platform supports it. Record ATE/RPE with declared alignment, velocity/yaw error and reference uncertainty, NIS/NEES only with valid statistical assumptions.
4. Repeat with recorded or safe controlled disturbances: wheel slip, camera occlusion, LiDAR degeneracy, sensor dropout. Prefer injected offline faults; never deliberately impair active collision avoidance or drive safety. Test global alignment changes while stationary before moving; local odometry must remain continuous, map correction explicit.
5. Benchmark complete enabled process set on target A55/A76 (or actual QCM6490 core type), record affinity, clocks, compiler, load, CPU seconds per second, RSS, p95/p99 latency, queues and drops, separately idle and concurrent SLAM. RK3588 default pipeline design budget <=500 CPU ms/s per A55, goals <=100 and <=50; no claim for QCM6490 without measurement.

Stop immediately for unexpected movement, loss of independent stop/watchdog, invalid/stale estimate during motion, unresolved trajectory gap, missing TF, unexpected map correction, divergence, queue overflow, thermal/power alarms, or operator concern. Use independent hardware stop; do not depend on estimator status as the sole stop mechanism. Keep drives disabled until cause identified and owner authorizes restart.

Record per run: exact configuration and raw log references, reference accuracy, observed deviations and failures, acceptance thresholds agreed before test, pass/fail by criterion, residual risks. No universal safety threshold invented. M9.10 and M9.12 remain manual M12 gates; M11 simulator and M12 real robot remain interactive owner-led work.
