# M0.03 — Architecture baseline audit

Reviewed 2026-11-29 against [dev e5be85b](https://github.com/ARDev1161/libodom/commit/e5be85bc29405ecb606b7e2a11cfc8450f58d28f) and approved goals. Static source review, not hardware validation. [CI 46203726870](https://github.com/ARDev1161/libodom/actions/runs/46203726870): GCC, Clang, core-only, EKF-only, UKF-only all success. No implementation changes in this step.

## Verified baseline

Fusion accepts normalized observations, arbitrary distinct source IDs, repeated models, generation-based enable/remove/re-add, acquisition-time rigid transform lookup and explicit status. The planar estimator has no mandatory sensor and delegates numerical prediction/correction to optional upstream EKF/UKF modules. BackendRegistry provides explicit construction-time factories; core-only build is green. Existing scenario tests exercise two offset flow sources plus gyro and sequential same-time gyro corrections; they do not demonstrate fault-tolerant autonomous driving.

## Gaps and owning substeps

| Finding | Required action / owner |
|---|---|
| Motion transition and process noise are embedded in PlanarEstimator. | M2.05–06: extract injected planar motion interface, preserve default model and numerical behavior. |
| Model registry is a string-to-callback map; supports() only checks name, target, reference and rigid mount. The filter only supports measurement dimensions 1–3; malformed model dimensions fail at submit, not configuration. | M2.07–08: descriptors and explicit capability validation, separate prediction/residual/Jacobian. M7.01: general backend capabilities. |
| Model input covariance currently has payload dimension; future quaternion poses use distinct tangent covariance dimension. Current validation cannot accept a 7-value pose with 6x6 covariance. | M2.07 establishes descriptor-defined dimensions; M6.01 and M10.01 specify pose and tangent conventions before pose models. No padding fake observations. |
| wheel_twist measures sensor-frame forward speed and yaw rate, not raw wheel RPM; lateral velocity is not observed. wheel_planar_twist already accepts metric sensor-frame vx, vy, wz independent of hardware. | M2.09 optional uncertain nonholonomic constraint; M5.11 test complete wheel and camera metric twist using existing model, not future camera image processing. M6.03–04 extend camera contracts. |
| local_valid currently means only a recent accepted observation, including gyro-only. No per-axis validity, and unmodeled axes have placeholder large covariance. | M5.09–12: observable subspace, uncertainty and dropout acceptance. Never use prototype local_valid as autonomous motion authorization. |
| predict returns time_gap after max_time_gap without advancing the cursor; a long outage may prevent later updates indefinitely. UKF rejects broad yaw uncertainty and lacks recovery policy. | M2.11 numeric limits; M3.08 explicit reset contract; M5.10 bounded outage recovery without silent reset. |
| Full covariance is validated but only fixed configured noise scale is used. No innovation diagnostics, quality, health, dynamic trust or dependency provenance. | M5.01–08, M5.13: health, innovation, covariance scaling, ambiguity and correlation. |
| Source operations are individual; no transactions, reorder queue, checkpoint/restore, epoch field distinct from generation or late replay. | M3.01–09. Failed operation must not change committed estimator/config state. |
| Only local rigid instantaneous measurements supported. start_stamp resolved by Fusion but rejected by planar estimator; no global alignment or map output. | M4 and M6.01–02, M6.09; reject unsupported modes until implemented. |
| Transform provider returns base-from-sensor only, no extrinsic uncertainty or dynamic relative twist. | M6.09 and future compatible model descriptors; no identity fallback. |
| Backend metadata is informational, not enforced general composition. No runtime posterior transfer, global/local combined backend, graph/particle output. | M4, M7.01, M7.21–22, M8.01. Explicit construction-time selection only for now. |
| No measured overhead on arm64, hardware camera evaluation, install/export package or ROS 2 integration. | M5.14, M7.23, M9.02–12. No comparative performance or safety claims. |

## Decisions and boundaries

- A sufficient single source means sufficient for the configured motion dimensions and safety policy, not any arbitrary sensor. Gyro-only cannot observe translation; an unconstrained wheel_twist cannot observe lateral speed. A complete normalized planar twist can be replayed from either wheel or camera without a designated IMU. Camera quality and scale are prerequisites outside the current core.
- The default model is unconstrained planar constant body velocity. Do not impose nonholonomic constraints implicitly. M2.05 is a refactor, not a new filter or motion algorithm.
- Preserve current public measurement IDs during refactoring; describe them by physical observation, not device label. Aliases or API changes require explicit compatibility documentation.
- Core-only means no upstream Kalman dependency, not no Eigen. Optional modules must remain independently buildable.
- Keep covariance, health and adaptive trust separate. No false fault attribution from two inconsistent sources alone. Runtime source changes affect future evidence, not retroactive history deletion.
- Existing documentation describes target contracts unless specifically labeled current implementation. No additional owner decision is required to begin M2.05; unresolved implementation work is tracked above. Hardware tests, license choices for new dependencies, external repo creation and release remain gated by their respective steps.
