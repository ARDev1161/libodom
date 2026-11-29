# Model-specific evidence and quality profiles

M6.11a review. This is a producer/consumer contract and implementation selection, not universal calibration. M5 distinguishes intrinsic observation uncertainty (R and bounded adaptive noise multiplier) from independently attributable trust (peer comparison, provenance and separate trust score). The selected M6.11b profiles reuse the intrinsic-noise mechanism; they do not convert a quality metric into an independence claim or overwrite peer trust. No automatic weighting or thresholds for legacy sources.

## Producer profiles

All metrics are optional unless the integrator deliberately configures a required schema. Evidence is typed, finite, versioned, namespaced, associated with acquisition stamp, source generation and preferably exact sequence. A sample with unknown or invalid metric is not a good or bad vote. Quality evidence is not another odometry observation. The producer must define validity and calibration, and avoid using an estimator's own output as supposedly independent truth.

| Source | Metric (unit) / producer | Meaning and limitations | Selected policy |
|---|---|---|---|
| Wheel | wheel.status (enum), wheel.peak_rate (rad/s), wheel.interval_s (s), libodom.encoder | Numeric plausibility and interval validity, not slip proof. Current/contact are optional external evidence. | Reject/diagnose at producer; no generic slip from rate/current. |
| Wheel | wheel.contact_confidence (scalar 0..1, 1), external calibrated contact estimator | Higher means more reliable rolling contact under that producer's calibration; not a probability unless validated. No contact estimate from raw encoder alone. | Optional low-is-worse intrinsic profile; independent wheel-slip attribution remains M5 peer validation. |
| LiDAR | lidar.valid_fraction (scalar 0..1, 1), libodom.lidar_scan | Fraction of valid returns; insufficient coverage can impair registration, but valid fraction does not prove static geometry. | Optional low-is-worse profile, calibrated to sensor/registration environment. |
| LiDAR | lidar.static_fraction (scalar 0..1, 1), external registration/classifier | Estimated static usable correspondences divided by defined candidate set; moving-object rejection/degeneracy remains upstream. | Optional low-is-worse profile; no assumption that raw scan evidence estimates static fraction. |
| Optical flow | optical.texture_support_fraction (scalar 0..1, 1), external tracker | Fraction of calibrated usable textured samples in valid ROI, not raw brightness or confidence probability. Height (m), orientation and height variance are geometry context. | Optional low-is-worse texture profile. Height requires model-specific uncertainty propagation, not a universal monotonic threshold. |
| VIO / camera motion | vio.inlier_fraction (scalar 0..1, 1), external tracking estimator | Accepted inlier tracks / declared candidate set in a valid measurement interval; no inference of independent IMU/vision evidence. | Optional low-is-worse profile; tracking status/relocalization/reset stays explicit upstream. |
| IMU | imu.gyro_saturated, imu.accel_saturated (bool); imu.gyro_variance ((rad/s)^2), imu.accel_variance ((m/s^2)^2), libodom.imu_numeric | Clipping flags only with calibrated full scale; variance contains real motion as well as vibration. Temperature is context. | Diagnostic only by default; reject actually clipped observations upstream, not merely inflate the next update. |
| IMU | imu.excess_vibration_score (scalar 0..1, 1), external calibrated processor | Excess vibration relative to the declared operating/motion regime, higher worse. Do not directly relabel raw variance as excess vibration or infer rest. | Optional high-is-worse profile; omit outside calibrated regime. |
| UWB | uwb.nlos_score (scalar 0..1, 1), external receiver/estimator | Calibrated indicator of NLOS risk, higher worse; not a universal probability. No LOS guarantee from zero score. | Optional high-is-worse range profile. NLOS bias may need explicit rejection or later bias modelling, not only covariance inflation. |

## Configuration and validity

- Profiles select a model-compatible metric, exact producer/version/unit/type, and threshold direction. The application supplies both good and bad thresholds inside the metric range, age, bounded maximum inflation, streak lengths and recovery parameters. No default thresholds or implicit activation.
- Use one explicitly selected metric per source policy initially; existing generic custom policies and independent cross-validation remain available. A profile cannot silently replace an existing adaptive policy or conflicting schema. Configuration is atomic, source generation changes through the existing Fusion API.
- Require a declaration that the selected metric is not already accounted for in native or context covariance. If it already affects upstream R, do not inflate a second time. If two sources share evidence or priors, preserve lineage and do not claim independence.
- Valid fresh distinct evidence paired to a normalized observation can update the bounded multiplier for subsequent updates (not retrospectively or as immediate rejection). Stale, missing, mismatched and repeated evidence never votes; no missing-data improvement. Peer trust remains a separate score and the existing conservative maximum inflation policy avoids multiplying overlapping penalties.
- Raw CV, scan registration, RF, IMU bias estimation, motor current analysis and actuator control stay outside default core. Quality calibration and target-hardware acceptance remain M11/M12.

## Implementation order

M6.11b1: configuration foundation and wheel/LiDAR profiles. M6.11b2: optical/VIO profiles. M6.11b3: IMU/UWB profiles. M6.11b4: heterogeneous profile replay, evidence gates and acceptance. Parent M6.11b only closes after child CI evidence. Each profile must demonstrate a synthetic bad-to-good sequence, bounded inflation, incompatible model/schema rejection and missing evidence behavior. No synthetic test certifies a threshold for a real sensor.
