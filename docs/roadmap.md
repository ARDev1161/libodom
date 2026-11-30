# Development roadmap

**Goal:** lightweight, fault-tolerant, sensor-agnostic, composable odometry and localization library. The default local estimator must not require any particular sensor. Advanced optional modules advertise their requirements. Prioritize health/trust, observability, and runtime lifecycle before heavyweight backends.

**Execution:** [Detailed execution plan](execution_plan.md) owns substep statuses and next permitted action. Execute in order M0 → M2 → M3 → M5 → M4 → M6 → M7 → M8 → M9 (automated implementation) → M10 (M1 already complete), then M11 owner-approved headless CI simulation and interactive acceptance, M12 manual-only; M5 moves ahead of M4 because fault tolerance is core value. M2 establishes nominal lightweight filters; slip/failure acceptance is deliberately moved to M5. Every milestone requires real evidence, not just scaffolding. No automatic main merge.

| ID | Scope | Acceptance | Status |
|---|---|---|---|
| M0 | Architecture and execution baseline | Approved project direction; documented API, safety, backend and milestone contracts; explicit unresolved decisions | PASS |
| M1 | Core facade and registry foundation | Compilable facade, independent same-type sources, generations, time/TF validation, injectable estimator, compiler CI | PASS |
| M2 | Lightweight recursive estimator and composable model foundation | EKF/UKF from upstream, independent optional build targets, interchangeable motion/model contracts, numerical and nominal trajectory checks | PASS |
| M3 | Runtime configuration, chronology and bounded recovery | Atomic source changes, bounded queues, explicit late/overflow handling, reset epochs and replay capability | PASS |
| M4 | Local/global estimator composition | Independent global alignment, map correction, uncertainty and one continuous odom output | PASS |
| M5 | Fault tolerance, adaptive trust and observability | No mandatory sensor, safe partial validity, independent cross-validation, source-specific uncertainty, source recovery, correlation policy, measurable fault scenarios | PASS |
| M6 | Extended sensor and motion models | Camera/relative odometry, pose/range/bearing models and independent sensor instances | PASS |
| M7 | Optional advanced Gaussian and graph backend modules | Independent dependencies, capability negotiation, reusable replay and measured cost/accuracy | PASS |
| M8 | Multi-hypothesis global localization | Gaussian sum/particle output, radio fingerprints, explicit ambiguity and on-demand probability diagnostics | PASS |
| M9 | Portable ROS 2 integration | Separate odom_ros2 integration, TF ownership, synthetic bag replay, x86-64/AArch64 ROS 2 builds; no robot OS packaging | PASS (automated; hardware deferred) |
| M10 | SE(3) and additional advanced motion models | Extensible 3D state/manifold, optional ESKF, no mandatory IMU for compatible noninertial profiles | PASS |
| M11 | Simulation acceptance | Gazebo Harmonic, four robots × four common worlds, sensor ablation, repeatable fault replay and statistics, GitHub-hosted headless CI | IN PROGRESS (owner-approved) |
| M12 | BeerBot acceptance | Owner-operated real robot, recorded evidence, CPU under SLAM load, fixes and release readiness review | MANUAL ONLY |

Release readiness requires actual hardware evidence, install/export consumer test, performance and diagnostics. Optional algorithm candidates require license/API/footprint review and a verified integration; do not claim all possible combinations work. See [backend catalog](backends.md) and [validation](validation.md).

## Implementation evidence
- M1 initial facade: [7b39254](https://github.com/ARDev1161/libodom/commit/7b3925407a2f0f20ee73c7fc982a0f1f7436d778). Registry, per-instance generation, timestamped transforms, injectable fixture backend, runtime enable/disable, covariance validation and one smoke scenario. [GCC/Clang CI passed](https://github.com/ARDev1161/libodom/actions/runs/46198778419). Not a production estimator; transactional configuration remains open; model registry and EKF started in M2. M0 baseline subsequently audited and closed.

- M2 first EKF: [83a4761](https://github.com/ARDev1161/libodom/commit/83a4761264813032a8a347d993a6cef1ae573f41). Eigen, six planar states, rigid sensor extrinsics, injectable models for wheel twist, gyro, flow and aligned AHRS yaw, Joseph covariance update, synthetic arc and timeout scenario. [CI](https://github.com/ARDev1161/libodom/actions/runs/46201517943) queued at recording. Full observability, slip comparison, adaptive gating, IMU bias, correlation handling and hardware validation remain open. AHRS yaw must be aligned to the local reference; do not fuse it as independent of its own raw gyro.

- M2 refactor: [c11b1a3](https://github.com/ARDev1161/libodom/commit/c11b1a32cbf84834d53b7d0b8705eee882304e8a) removes in-house Kalman prediction/correction and delegates to pinned MIT mherb/kalman. Previous EKF build passed GCC/Clang, [Replacement GCC/Clang CI passed](https://github.com/ARDev1161/libodom/actions/runs/46201855582). M2 remains IN PROGRESS. Slip baseline, global circular statistics and runtime backend switching remain open.

- M2 modular backend catalog: [5d22ed4](https://github.com/ARDev1161/libodom/commit/5d22ed4b2f85b88dcde8570df441a92994dccbe3). Application-owned BackendRegistry, optional upstream UKF module, EKF/UKF common scenario, same-time correction and angular wrap regression. [GCC/Clang CI passed](https://github.com/ARDev1161/libodom/actions/runs/46203581420); M2 remains IN PROGRESS. See [backend catalog](backends.md) for candidate square-root, iterated, cubature, error-state, IMM, graph and particle modules. Prioritize M5 health/trust and M3 lifecycle before expanding advanced backends; no fake factories.

- Independent build profiles and lightweight default: [e5be85b](https://github.com/ARDev1161/libodom/commit/e5be85bc29405ecb606b7e2a11cfc8450f58d28f), EKF default, UKF opt-in, compiler CI tests both and extra jobs test core-only, EKF-only and UKF-only. [CI](https://github.com/ARDev1161/libodom/actions/runs/46203726870) completed successfully (GCC/Clang and core-only, EKF-only, UKF-only profiles).

- M0.03: [Architecture baseline audit](baseline_audit.md) reviewed current dev against goals and mapped concrete gaps to substeps; [Documentation site CI passed](https://github.com/ARDev1161/libodom/actions/runs/46204417442). M0 PASS.

- M2.05: [e9f9c89](https://github.com/ARDev1161/libodom/commit/e9f9c89c4b057bef0bf97a3f0e0aef36f4653088) extracts the existing planar transition/Jacobian and process covariance into IMotionModel, with default constant-body-velocity implementation and optional constructor injection. Common EKF/UKF scenario checks custom motion injection; [CI 46205179835](https://github.com/ARDev1161/libodom/actions/runs/46205179835) in_progress. M2 remains IN PROGRESS.

- M2.05: [CI success](https://github.com/ARDev1161/libodom/actions/runs/46205179835). Owner-approved [probabilistic source fusion and adaptive trust](probabilistic_fusion.md) expands M2/M3/M5/M6/M8 with per-instance uncertainty, source acquisition, independent cross-validation, optional beliefs, forecast, Gaussian sum and diagnostic support maps; no implementation claimed by this design update. M2.06 next.

- Owner-approved sensor producer boundary: [sensor producer contract](sensor_producer_contract.md). M3/M5/M6/M9 include typed optional quality evidence and legacy-compatible ROS mappings; no raw perception or sensor signal processing in core. Current implementation pointer unchanged (M2.06).

- Refined [sensor producer contract](sensor_producer_contract.md): stock optional numeric processors for common typed sensor inputs, configurable objective metric mappings, no mandatory CV/scan-matching dependencies, and final trust evaluated by libodom. Actual optional LiDAR registration dependency subject to review. M2.06 unchanged.

- LiDAR refinement: M6.05b evaluates lightweight scan-to-scan relative planar odometry (RF2O first candidate), not map registration or SLAM. See [sensor producer contract](sensor_producer_contract.md). No backend selection or implementation claimed.

- RK3588 lightweight profile: [validation and CPU budget](validation.md). RF2O upstream GPLv3, external ROS 2 process candidate only pending licensing review; preserve permissive in-process options. No measured target-platform performance yet.

- Owner accepted RK3588 50% of one A55 budget, with 10% optimization goal and 5% stretch. M9.05b adds optional external RF2O CMake profile, default OFF. Apache-2.0 is recommended for core pending owner confirmation; no source license or integration changed yet.

- Owner approved Apache-2.0: [dev commit c2583df](https://github.com/ARDev1161/libodom/commit/c2583df894a59d1468da90fe18572c785fbf8de1), upstream licenses retained, RF2O separate GPLv3 process. No main merge; M2.06 next.

- M2.06 WAIT CI: [497de7c](https://github.com/ARDev1161/libodom/commit/497de7c26560f59ed60e5be07973394809b82d88); [CI 46209091483](https://github.com/ARDev1161/libodom/actions/runs/46209091483) in_progress/pending. Registry checks declared and actual semantic layout, custom model replay on EKF/UKF; construction-time only. Unknown selection returns null; caller must check before passing to constructor (null intentionally defaults).

**Manual handoff:** hourly implementation ends after M10 (M9.10/M9.12 physical validation and release readiness are deferred to M12, not waived). M11 was initiated by the owner on 2026-11-30 and headless CI runs are now authorized; M12 remains manual-only. No automatic release.

**Accelerated prototype delivery:** owner targets implementation through M10 within 72 hours (2026-12-02). Each hourly run verifies/fixes preceding CI and continues compatible implementation immediately; coherent multi-row batches and independent parallel work are permitted. Acceptance evidence remains mandatory; M11 now has separate explicit owner approval for CI simulation, no automatic M12. See execution protocol.

- M2.07/08/08a implementation batch: measurement metadata, common prediction/residual linearizer and optional per-source observation covariance hook. [5a4a740](https://github.com/ARDev1161/libodom/commit/5a4a740486db1f1ef296312df3ad760c1ce185d3); [CI 46210100844](https://github.com/ARDev1161/libodom/actions/runs/46210100844) success (all five jobs). M2 remains in progress.

- M2.09/10/11: optional finite-noise lateral constraint, nominal rotated/offset trajectory acceptance and process-noise PSD checks. [ce64e26](https://github.com/ARDev1161/libodom/commit/ce64e263e368223c2c29e42f706b4fe994162dff); [CI 46210294008](https://github.com/ARDev1161/libodom/actions/runs/46210294008) queued at recording. M2 remains in progress.

- Verified M2.09/10/11 all five CI jobs green (46210294008). M2.12/M3.01/02 runnable example, atomic source configuration and epoch reset implemented. [214c24d](https://github.com/ARDev1161/libodom/commit/214c24d7d483e8521a92396bdcbe5b9b5b0c37d7); [CI 46211803887](https://github.com/ARDev1161/libodom/actions/runs/46211803887) success (five jobs).

- M2 closed after CI 46211803887 (five jobs), runnable synthetic example; M3.01/02 verified. M3.02a/b/c source lifecycle and typed numeric processor handoff awaiting CI. [442cc26](https://github.com/ARDev1161/libodom/commit/442cc2629e505da7e0fb3dc278afda81137954d6); [CI 46212048212](https://github.com/ARDev1161/libodom/actions/runs/46212048212) success (five jobs).

- M3.02a/b/c verified CI 46212048212 all five jobs. M3.03/04/05/05a reorder coordinator, timestamp diagnostics and policy selection awaiting CI. [28421a2](https://github.com/ARDev1161/libodom/commit/28421a2f27a07832a326459291a220e8ea56fcd3); [CI 46212312930](https://github.com/ARDev1161/libodom/actions/runs/46212312930) success (all five jobs).

- M3.03/04/05/05a verified all five CI jobs (46212312930); next M3.06. Replay and fixed lag not implemented yet. M3 remains in progress.

- M3.06/07/07a/07b checkpoint, bounded rewind and read-only forecast batch verified. [77415b2](https://github.com/ARDev1161/libodom/commit/77415b2582f8e7c74a4cf6236174aac55b225252); [CI 46216652909](https://github.com/ARDev1161/libodom/actions/runs/46216652909) success (five jobs).

- M3.08/09 explicit clock epoch reset and recovery scenarios verified. [1e4aa69](https://github.com/ARDev1161/libodom/commit/1e4aa69400d0ca378eb1d625585a9bd88d4c798f); [CI 46216834041](https://github.com/ARDev1161/libodom/actions/runs/46216834041) success (five jobs).

- M3 closed with timeline reset and recovery CI 46216834041 green. M5.01/01a/02 health and quality diagnostics implementation awaiting CI. [9bdab5f](https://github.com/ARDev1161/libodom/commit/9bdab5f782a3613ab475d34771d52ef54032aae2); [CI 46217081042](https://github.com/ARDev1161/libodom/actions/runs/46217081042) success (five jobs).

- M5.01/01a/02 verified; M5.03/04 opt-in innovation statistics and NIS gate pending CI. [4dd20e4](https://github.com/ARDev1161/libodom/commit/4dd20e425981f65749b62c26b8f810d4c747ba12); [CI 46217359665](https://github.com/ARDev1161/libodom/actions/runs/46217359665) success (five jobs).

- M5.03/04 verified, M5.05 adaptive-noise implementation awaiting CI. [bc20b51](https://github.com/ARDev1161/libodom/commit/bc20b515206cb6638ce42920a7a9a81c59b9111d); [CI 46217605729](https://github.com/ARDev1161/libodom/actions/runs/46217605729) success (five jobs).

- M5.05 verified. M5.06/07/08 provenance admission, evidence ledger and ambiguous pair comparison verified. [214d157](https://github.com/ARDev1161/libodom/commit/214d15711d99ae8538233950beb600f5750396fe); [CI 46217916315](https://github.com/ARDev1161/libodom/actions/runs/46217916315) success (all five jobs).

- M5.08a/b/c independent reference and bounded cross-validation trust verified. [1d4bf31](https://github.com/ARDev1161/libodom/commit/1d4bf31d9521a5c7546e55d4b59aa9d2347f6710); [CI 46255893491](https://github.com/ARDev1161/libodom/actions/runs/46255893491) success (all five jobs).

- M5.08d/e optional source-local belief and contextual observation covariance diagnostics implemented and verified. [be6fbdb](https://github.com/ARDev1161/libodom/commit/be6fbdb181b86ba7ebbd255bc27e6dc19146c751); [CI 46256223230](https://github.com/ARDev1161/libodom/actions/runs/46256223230) success (all five jobs).

- M5.08f candidate review: [track fusion review](track_fusion_review.md). No new dependency or runtime CI fusion selected; review site CI 46256667578 successful.

- M5.09/10/11 recent observability, bounded outage recovery and single-source scenarios verified. [4c47987](https://github.com/ARDev1161/libodom/commit/4c4798762226bdde5c04ac6b2547695f54ab908d); [CI 46257216599](https://github.com/ARDev1161/libodom/actions/runs/46257216599) success (all five jobs).

- M5.12/13/13a/14 dropout, biased-sensor fault replay and CPU baseline awaiting CI. [77393c6](https://github.com/ARDev1161/libodom/commit/77393c64146135781c9c861426f7be5396c38808); [CI 46257583856](https://github.com/ARDev1161/libodom/actions/runs/46257583856) pending.

- M5.12/13/13a/14 verified all five jobs; actual fault replay and benchmark results in [validation](validation.md). M5.15 synthetic acceptance review pending site CI.

- M5.15 verified, M5 synthetic planar fault-tolerance acceptance PASS. [5dbdcf1](https://github.com/ARDev1161/libodom/commit/5dbdcf14b37f038024ccd22dab4f8243180b3cf7); [site CI 46257855217](https://github.com/ARDev1161/libodom/actions/runs/46257855217) success. M4 active.

- M4.01/02 local/global composition and bounded history verified. [4925d09](https://github.com/ARDev1161/libodom/commit/4925d0949000f1bac6da12c9463226f34c2b789b); [CI 46258273624](https://github.com/ARDev1161/libodom/actions/runs/46258273624) success (all five jobs).

- M4.03/04 absolute pose and conservative map alignment verified. [2de15dc](https://github.com/ARDev1161/libodom/commit/2de15dc251067d014f85004a0a8bfe1523ee1027); [CI 46258769204](https://github.com/ARDev1161/libodom/actions/runs/46258769204) success (all five jobs).

- M4.05/06/07 position-only, relocalization and local/global example verified. [4a19ee3](https://github.com/ARDev1161/libodom/commit/4a19ee35a47ec6c695a75c69093dafd602fe144b); [CI 46259128037](https://github.com/ARDev1161/libodom/actions/runs/46259128037) success (all five jobs).

- M4 complete; M6 active. [4a19ee3](https://github.com/ARDev1161/libodom/commit/4a19ee35a47ec6c695a75c69093dafd602fe144b); [CI 46259128037](https://github.com/ARDev1161/libodom/actions/runs/46259128037) success (all five jobs).

- M6.01–05 interval geometry, explicit joint capability boundary and normalized metric motion adapters verified. [6ab6dae](https://github.com/ARDev1161/libodom/commit/6ab6dae405609f7a315aa4310f62c82ae4ab7733); [CI 46259639784](https://github.com/ARDev1161/libodom/actions/runs/46259639784) failed compilation (descriptor/diagnostics name collision); [73fa1ae](https://github.com/ARDev1161/libodom/commit/73fa1ae1a5a2893b493f0f3ffb2ab4d79137f2d4) fixes it, [CI 46259773092](https://github.com/ARDev1161/libodom/actions/runs/46259773092) success (all five jobs).

- M6.05a optional numerical LiDAR evidence and M6.05b [candidate review](lidar_odometry_review.md) verified. [dfb58c1](https://github.com/ARDev1161/libodom/commit/dfb58c1ebeaa92ceec261f98562ea77b9dbbb938); [CI 46260071130](https://github.com/ARDev1161/libodom/actions/runs/46260071130) success (all six jobs).

- M6.05a/b verified: [dfb58c1](https://github.com/ARDev1161/libodom/commit/dfb58c1ebeaa92ceec261f98562ea77b9dbbb938); [CI 46260071130](https://github.com/ARDev1161/libodom/actions/runs/46260071130) success (all six jobs). [review d0215af](https://github.com/ARDev1161/libodom/blob/d0215afdfee872c149c578b5e9237f2f2b532c9c/docs/lidar_odometry_review.md); [site CI 46260345864](https://github.com/ARDev1161/libodom/actions/runs/46260345864) success. M6.06 next.

- M6.06–08 implementation: surveyed landmark, scalar slant range, horizontal bearing, local absolute position; [f4cc068](https://github.com/ARDev1161/libodom/commit/f4cc06879bc5edf925d4514fc99a4d07bf50f619); [CI 46262289590](https://github.com/ARDev1161/libodom/actions/runs/46262289590) success (all six jobs). Next M6.08a.

- M6.08a optional GNSS processor implemented: [67a0962](https://github.com/ARDev1161/libodom/commit/67a0962e38f7f488ba6b9ac24b10567918f83628); [CI 46262623839](https://github.com/ARDev1161/libodom/actions/runs/46262623839) success (all seven jobs). M6.09 next.

- M6.09 moving-mount twist implementation: [15fc512](https://github.com/ARDev1161/libodom/commit/15fc512498a11824c8aecbf3671806d02b6c9e50); [CI 46263030745](https://github.com/ARDev1161/libodom/actions/runs/46263030745) attempt 2 success (all seven jobs).

- M6.09a/b optional encoder and IMU numerical processors: [3cd4321](https://github.com/ARDev1161/libodom/commit/3cd432108542ff9439361b30c634e8180225a087); [CI 46264296604](https://github.com/ARDev1161/libodom/actions/runs/46264296604) success (all nine jobs).

- M6.10 additional planar motion models: [ab3f98c](https://github.com/ARDev1161/libodom/commit/ab3f98c86e54d10ee05b3eb1afcd6957b5a0f951); [CI 46264589603](https://github.com/ARDev1161/libodom/actions/runs/46264589603) success (all nine jobs).

- M6.11 heterogeneous replay [ff7d75e](https://github.com/ARDev1161/libodom/commit/ff7d75ec8fa05cad3467df0ac5b32e5f8b069b69); [CI 46264822446](https://github.com/ARDev1161/libodom/actions/runs/46264822446) success (all nine jobs). M6.11a [model quality review](model_quality_profiles.md) [site CI 46264980392](https://github.com/ARDev1161/libodom/actions/runs/46264980392) success.

- M6.11b1–b4 implementation: seven calibrated profiles and combined replay, [0cffc63](https://github.com/ARDev1161/libodom/commit/0cffc631137259dfe4cb5396fdf235e61221d82b); [CI 46265203668](https://github.com/ARDev1161/libodom/actions/runs/46265203668) success (all nine jobs). M6 PASS; M7.01 next.

- M6 closed: [0cffc63](https://github.com/ARDev1161/libodom/commit/0cffc631137259dfe4cb5396fdf235e61221d82b), [CI 46265203668](https://github.com/ARDev1161/libodom/actions/runs/46265203668) all nine jobs, GCC/Clang 43/43 tests each. Seven calibrated quality profiles and ideal heterogeneous replay verified. M7 active; target hardware and calibration remain manual.

- M7.01 capability negotiation verified [858269a](https://github.com/ARDev1161/libodom/commit/858269afae197dcd6c907fe626b9a9785f983fc2); [CI 46267335196](https://github.com/ARDev1161/libodom/actions/runs/46267335196) success (all nine jobs). M7.02/03 optional square-root modules [398e3c0](https://github.com/ARDev1161/libodom/commit/398e3c05018c300c15dd5385c989795da9aa84a5); [CI 46267623057](https://github.com/ARDev1161/libodom/actions/runs/46267623057) pending.

- M7.02/03 square-root backends verified [398e3c0](https://github.com/ARDev1161/libodom/commit/398e3c05018c300c15dd5385c989795da9aa84a5); [CI 46267623057](https://github.com/ARDev1161/libodom/actions/runs/46267623057) success (all eleven jobs). M7.04 [MRPT review](mrpt_backend_review.md) pending site CI; select 3.6.2, not older pseudo-iterative variants; no UKF implementation found in MRPT Bayes.

- M7.04 audit verified [site CI 46268139273](https://github.com/ARDev1161/libodom/actions/runs/46268139273); M7.05/06 optional MRPT IEKF/EKF adapters implemented in [b930be2](https://github.com/ARDev1161/libodom/commit/b930be2f9def2e5138c9b2ec2c31c7d69a3635a7), CI dependency install fix [08ea5ff](https://github.com/ARDev1161/libodom/commit/08ea5ffed790018465470099865bd86309d3994f), [CI 46268577180](https://github.com/ARDev1161/libodom/actions/runs/46268577180) pending; not verified backends yet. No MRPT UKF implementation in audited upstream.

- M7.05/06 retry: upstream MRPT scalar-template link issue corrected [dc8335f](https://github.com/ARDev1161/libodom/commit/dc8335f7c7ae4dc6cdaefe97d4b92704f4610176); [CI 46269881546](https://github.com/ARDev1161/libodom/actions/runs/46269881546) pending. Existing eleven profiles passed previous run; MRPT runtime not yet verified. Independent [linear/CKF review draft](linear_ckf_review.md) prepared, M7.07 not accepted.

- MRPT second retry resolved upstream scalar link; analytic test reference link corrected to LLT solve [7e27929](https://github.com/ARDev1161/libodom/commit/7e2792901ef131593c9f7e639014c4686ffbba75); dependency cache saved before adapter tests. [CI 46270318624](https://github.com/ARDev1161/libodom/actions/runs/46270318624) pending; no MRPT PASS yet. Prior x86_64 CI installed dependency prefix 14M, not runtime memory.
- M7.05/06 [CI 46270318624](https://github.com/ARDev1161/libodom/actions/runs/46270318624) all thirteen jobs green; 16/16 tests per MRPT profile. M7.07 selected [linear/CKF candidates](linear_ckf_review.md), site CI pending; M7.08/09 next.

- M7.07 candidate decision [site CI 46272660726](https://github.com/ARDev1161/libodom/actions/runs/46272660726) green; M7.08 strict affine KF [639b298](https://github.com/ARDev1161/libodom/commit/639b298f9ca4bb067692b4be2413859632fc6d9d); [CI 46272853681](https://github.com/ARDev1161/libodom/actions/runs/46272853681) pending. M7.09 next.

- M7.08 [639b298](https://github.com/ARDev1161/libodom/commit/639b298f9ca4bb067692b4be2413859632fc6d9d), [CI 46272853681](https://github.com/ARDev1161/libodom/actions/runs/46272853681) all fourteen jobs green. M7.09 CKF implementation [c90482c](https://github.com/ARDev1161/libodom/commit/c90482c9616d6eafdf3829af08f868747627dbba); [CI 46273171951](https://github.com/ARDev1161/libodom/actions/runs/46273171951) pending. [IMM draft](imm_backend_review.md) prepared, M7.10 awaits acceptance.

- M7.09 [CI 46273171951](https://github.com/ARDev1161/libodom/actions/runs/46273171951) all fifteen jobs green, independent CKF 16/16. M7.10 [IMM review](imm_backend_review.md) conditional GO, site CI pending; split M7.11 into bank contract, adapter, functional replay.

- M7.10 [site CI 46273579893](https://github.com/ARDev1161/libodom/actions/runs/46273579893) green; M7.11a immutable mode state contract [ffd2ff0](https://github.com/ARDev1161/libodom/commit/ffd2ff02dcd4e39b2e52d3d9eee96090257b1500), [CI 46273826928](https://github.com/ARDev1161/libodom/actions/runs/46273826928) 15/15. M7.11b actual Boxplus-IMM adapter [4d9f2c4](https://github.com/ARDev1161/libodom/commit/4d9f2c447701090865ffb1ba819b2b3b70c0856c); [CI 46274213409](https://github.com/ARDev1161/libodom/actions/runs/46274213409) pending. M7.11c functional replay next.

- M7.11b compilation issue corrected [01f110b](https://github.com/ARDev1161/libodom/commit/01f110b30ad56a1b42e068dd73e0769e4abb4ef7); [CI 46274444343](https://github.com/ARDev1161/libodom/actions/runs/46274444343) 15/16 green at check incl standalone IMM 11/11. M7.11c functional replay prepared but not applied until full acceptance.

- M7.11b [CI 46274444343](https://github.com/ARDev1161/libodom/actions/runs/46274444343) all sixteen jobs green, IMM standalone 11/11. M7.11c extended replay [7dddbcd](https://github.com/ARDev1161/libodom/commit/7dddbcdb52875ce4980d6950db1c9ecf7eead2a7); [CI 46274749984](https://github.com/ARDev1161/libodom/actions/runs/46274749984) pending. GTSAM next after parent acceptance.

- M7.11 complete [CI 46274749984](https://github.com/ARDev1161/libodom/actions/runs/46274749984) 16/16, IMM standalone 12/12. M7.12 isolated GTSAM 4.3.0 dependency [8126026](https://github.com/ARDev1161/libodom/commit/812602620688db3a2188e56a1dd4183fa511eeb5); [CI 46275970207](https://github.com/ARDev1161/libodom/actions/runs/46275970207) pending. [Graph review](gtsam_backend_review.md).

- M7.12 [CI 46275970207](https://github.com/ARDev1161/libodom/actions/runs/46275970207) 16/17 green at check, GTSAM build pending. M7.13 detached [40208e8](https://github.com/ARDev1161/libodom/commit/40208e89d6ea9413e5ba71f891d285f71e9b35bc) prepared; not on dev until prerequisite CI green.
- M7.12 [CI 46282810638](https://github.com/ARDev1161/libodom/actions/runs/46282810638) all seventeen jobs green after loader fix; GTSAM dependency 11/11, installed prefix 19M on x86_64 (not RAM). M7.13 [4b70cc0](https://github.com/ARDev1161/libodom/commit/4b70cc0c3a6cd6d7770c290068d12b3dc62eea72); [CI 46283246324](https://github.com/ARDev1161/libodom/actions/runs/46283246324) pending. M7.14 detached draft [f760b65](https://github.com/ARDev1161/libodom/commit/f760b6571b9fef61a24303a56331b091407a87b2) prepared.

- M7.13 [CI 46283246324](https://github.com/ARDev1161/libodom/actions/runs/46283246324) 17/17 green, GTSAM 12/12. M7.14 [f760b65](https://github.com/ARDev1161/libodom/commit/f760b6571b9fef61a24303a56331b091407a87b2); [CI 46283532677](https://github.com/ARDev1161/libodom/actions/runs/46283532677) pending, graph estimator with instantaneous wheel/gyro/flow/twist factors.

- M7.14 header compile fix [859295e](https://github.com/ARDev1161/libodom/commit/859295e182599a54b651bcdce1f8672e06e4cbe0); functional graph trajectory failure still under diagnosis, [92a6e3b](https://github.com/ARDev1161/libodom/commit/92a6e3b65e7c22c7a9b2a1d9cba5bd492b1388fe); [CI 46283953393](https://github.com/ARDev1161/libodom/actions/runs/46283953393) pending. Native fixed-lag admission draft [c5e3966](https://github.com/ARDev1161/libodom/commit/c5e3966fc39bdd901f1334e066dac74f2aecdfa1) not on dev, prerequisite M7.14 not accepted.

- M7.14 numerical cause identified (gyro at 40ms, inconsistent factor Jacobian sign); [a722e75](https://github.com/ARDev1161/libodom/commit/a722e75b0e0bb0d583e64eba1f6cdbdb4ad6f6b7), [CI 46284143344](https://github.com/ARDev1161/libodom/actions/runs/46284143344) pending. M7.15a [94111c6](https://github.com/ARDev1161/libodom/commit/94111c6895160ef142eaf9fb5f2c2325fa9e1b31) detached and not pushed.
- M7.14 [CI 46284143344](https://github.com/ARDev1161/libodom/actions/runs/46284143344) 17/17 green, GTSAM 13/13. M7.15a native dispatch [94111c6](https://github.com/ARDev1161/libodom/commit/94111c6895160ef142eaf9fb5f2c2325fa9e1b31); [CI 46284508048](https://github.com/ARDev1161/libodom/actions/runs/46284508048) pending. M7.15b detached [52c767c](https://github.com/ARDev1161/libodom/commit/52c767c4e00d0a5ceaa1f1a6938d1c74f609064a) prepared; M7.15c joint relative factors next.
- M7.15a [CI 46284508048](https://github.com/ARDev1161/libodom/actions/runs/46284508048) 17/17 green. M7.15b [CI 46284959873](https://github.com/ARDev1161/libodom/actions/runs/46284959873) GTSAM 13/13 green, full matrix pending. M7.15c [a75bb7d](https://github.com/ARDev1161/libodom/commit/a75bb7d388f334370f89724feb5e334771ad6b74) detached.
- M7.15b [CI 46284959873](https://github.com/ARDev1161/libodom/actions/runs/46284959873) 17/17 green. M7.15c [a75bb7d](https://github.com/ARDev1161/libodom/commit/a75bb7d388f334370f89724feb5e334771ad6b74); [CI 46285267117](https://github.com/ARDev1161/libodom/actions/runs/46285267117) pending.
- M7.15 completed [CI 46285267117](https://github.com/ARDev1161/libodom/actions/runs/46285267117) 17/17. M7.16 offline reference [b2237cc](https://github.com/ARDev1161/libodom/commit/b2237cc8b26702ab538d01609590e9766931dd78); [CI 46285574084](https://github.com/ARDev1161/libodom/actions/runs/46285574084) pending.
- M7.16 [CI 46285574084](https://github.com/ARDev1161/libodom/actions/runs/46285574084) 17/17 green, GTSAM 14/14. M7.17 [Ceres/Basalt review](ceres_backend_review.md) conditional GO, site pending. M7.18 split into dependency proof, numerical window, source facade/replay.
- M7.17 [site CI 46286278983](https://github.com/ARDev1161/libodom/actions/runs/46286278983) green. M7.18a [f245308](https://github.com/ARDev1161/libodom/commit/f245308460722a307d2fb70db133dfb981bff3b7); [CI 46286437671](https://github.com/ARDev1161/libodom/actions/runs/46286437671) pending.
- M7.18 PASS: [CI 46293959159](https://github.com/ARDev1161/libodom/actions/runs/46293959159) 18/18 jobs, Ceres 13/13, GTSAM 14/14, merge d97dc8b. M7.19 [Holistic Fusion review](holistic_fusion_review.md) NO-GO for planar contract, M7.20 blocked until M10 spatial/IMU and transactional adapter design. Independent M7.21/22 [PR #2](https://github.com/ARDev1161/libodom/pull/2) pending CI.

- M7.19 review site 46305075427 green; M7.20 BLOCKED until M10 and transactional integration, no fake backend. M7.21/22 CI 46304695763 18/18 green, M7.23 [comparison](backend_comparison.md) CI 46304999046 18/18 green; merges b3f3e027 and d66c7673. M7 remains open only for M7.20; compatible M8 work proceeds independently. M8.01 draft PR #4 CI 46305306460 pending.

- M8.05–07 verified: [CI 46307264800](https://github.com/ARDev1161/libodom/actions/runs/46307264800) and [CI 46307146617](https://github.com/ARDev1161/libodom/actions/runs/46307146617) green. [PR #8](https://github.com/ARDev1161/libodom/pull/8) on-demand density/support verified [CI 46307912889](https://github.com/ARDev1161/libodom/actions/runs/46307912889) 19/19, [PR #9](https://github.com/ARDev1161/libodom/pull/9) calibrated fault likelihood and upstream evidence IDs verified PR [CI 46307552947](https://github.com/ARDev1161/libodom/actions/runs/46307552947) 19/19; combined dev CI pending. [PR #10](https://github.com/ARDev1161/libodom/pull/10) optional MRPT Gaussian mixture, [PR #11](https://github.com/ARDev1161/libodom/pull/11) common recovery replay pending. M8 remains IN PROGRESS; M7.20 blocked until M10. See execution plan for exact row statuses.

- M8.08b/c accepted on exact CI (46308111167 20/20, 46307919502 19/19); M8.09 particle replay passed, combined comparison pending dev 46311908158. Independent M9 contract, operator protocol and CMake packaging prepared; M9.03 blocked on owner repository authorization. See execution plan.

- M8 PASS: integrated [CI 46311908158](https://github.com/ARDev1161/libodom/actions/runs/46311908158) 20/20, [global recovery comparison](global_recovery_comparison.md). M9.01/11 site [CI 46312268355](https://github.com/ARDev1161/libodom/actions/runs/46312268355) green, M9.02 [PR #12](https://github.com/ARDev1161/libodom/pull/12) 20/20, M9.09a [PR #13](https://github.com/ARDev1161/libodom/pull/13) 52/52 QEMU and 20/20 native. [PR #14](https://github.com/ARDev1161/libodom/pull/14) pending; M9.03 blocked on owner repository authorization. Independent [spatial draft](spatial_contract_draft.md) not accepted M10. M7.20 remains blocked.

- #14 native [CI 46312874677](https://github.com/ARDev1161/libodom/actions/runs/46312874677) 20/20 and ARM64 [CI 46312874629](https://github.com/ARDev1161/libodom/actions/runs/46312874629) 53/53, merged 9b6bceb; integration CI pending. Actual BitBake not run. Independent optional spatial numerical motion prototype draft [PR #15](https://github.com/ARDev1161/libodom/pull/15) pending CI, no M10 acceptance. ROS repository authorization still needed.

- #14 integrated 9b6bceb [CI 46317279114](https://github.com/ARDev1161/libodom/actions/runs/46317279114) 20/20 and [CI 46317279125](https://github.com/ARDev1161/libodom/actions/runs/46317279125) 53/53; M9.09b scoped PASS, M9.09 actual BitBake blocked. Draft #15 first spatial-only 15/15; expanded 67748674 models pending CI. No M10 acceptance before M9 gate.

- Independent draft #15 67748674 [CI 46317797685](https://github.com/ARDev1161/libodom/actions/runs/46317797685) 21/21, spatial 16/16; c20289de adds 12D Joseph Gaussian numeric kernel, pending [CI 46318146579](https://github.com/ARDev1161/libodom/actions/runs/46318146579). No spatial estimator or acceptance, no M9 gate bypass.

- Independent draft #15 c20289de 22/22 verified; registered spatial.gaussian 18926a5 isolated 18/18. Latest fde8c371 adds 6DoF replay and spatial ARM64 CI (pending), no M10 merge or acceptance; M9 gates unchanged.

- fde8c371 noninertial draft native 22/22, ARM64 spatial 58/58, ideal 10s replay verified. Conditional inertial candidate uses existing GTSAM Combined IMU plus kalman-cpp, 15D numerical prediction/correction submitted f63538f; CI pending, no lifecycle or M10 merge/acceptance.

- Inertial numeric draft f63538f isolated 17/17; standalone lifecycle and noisy inertial replay in 11a18d4 pending. No Fusion integration, M10 merge or gate acceptance.

- 30fec05 corrected inertial replay, isolated 19/19, noisy final error 8.6mm vs raw 5.656m in fixed synthetic fixture. 4eb0ec6 common Fusion inertial process-interval adapter pending CI; Holistic Fusion transaction blocker confirmed. No M10 acceptance or merge.

- Inertial Fusion adapter 4eb0ec6 isolated 20/20, ARM64 planar/spatial regression 2/2. Full facade trajectory equivalence a5604cc pending; no M10 merge or acceptance.

- Full facade inertial replay a5604cc isolated 20/20, native GTSAM AArch64 CI submitted 0161988; M10 draft not merged.

- 0161988 full native and QEMU regression green; 3f183c0 external rigid mount isolated 20/20, 018fd3a rotated core IMU and native ARM64 CI pending. M10 still draft.

- Native AArch64 baseline 0161988 CI 46323638202 25/25 incl installed consumer, comparison published in spatial_contract_draft.md. Both extrinsics extensions isolated 20/20, latest full checks pending; M10 draft not merged.

- Latest 018fd3a native AArch64 25/25, QEMU 2/2, x86 23/23 green; none remaining. M10 code remains draft; execution gates unchanged.

- 2026-11-30: M7 closed after explicit owner approval of M7.20 NOT APPLICABLE / NO-GO; all retained tasks have verified evidence. Holistic Fusion is not planned for integration; no fork or registered backend. See [final decision](holistic_fusion_review.md). M9 remains active.

- Owner scope clarification (2026-11-30): M9 is ROS 2 only; M9.09 portable ARM64 CMake verification PASS, M9.09b NOT APPLICABLE. Yocto/BitBake/SDK deployment belongs to robot projects, not libodom or odom_ros2. Historical SDK blockers superseded. Cleanup PR #16 pending CI.

- 2026-11-30: owner created [odom_ros2](https://github.com/ARDev1161/odom_ros2); M9.03 authorization resolved. Initial planar lifecycle package and ROS graph smoke in [odom_ros2 PR #1](https://github.com/ARDev1161/odom_ros2/pull/1), [Jazzy CI 46326774755](https://github.com/ARDev1161/odom_ros2/actions/runs/46326774755) pending. Libodom #16 cleanup merged; M9 stays active.

- Initial odom_ros2 package [odom_ros2 PR #1](https://github.com/ARDev1161/odom_ros2/pull/1) [CI 46326774755](https://github.com/ARDev1161/odom_ros2/actions/runs/46326774755) 2/2 and actual ROS graph smoke both architectures PASS, merged f9f9d0c3. M9.03 PASS; runtime [odom_ros2 PR #2](https://github.com/ARDev1161/odom_ros2/pull/2) pending [CI 46327210530](https://github.com/ARDev1161/odom_ros2/actions/runs/46327210530). Remaining M9 integration work is open.

- odom_ros2 runtime PR #2 native 2/2, integrated 2/2, M9.07 PASS. Typed quality/status and rosbag PR #3 pending [CI 46327898369](https://github.com/ARDev1161/odom_ros2/actions/runs/46327898369).

- PR #3 odom_ros2 [CI 46327898369](https://github.com/ARDev1161/odom_ros2/actions/runs/46327898369) 2/2 including real rosbag SQLite fixture and typed status/evidence; merged 308440ad. M9.04/05/08 PASS. Installed backend catalog [odom_ros2 PR #4](https://github.com/ARDev1161/odom_ros2/pull/4) pending [CI 46328154032](https://github.com/ARDev1161/odom_ros2/actions/runs/46328154032). M9 still active.

- Integrated PR #3 ARM discovery timeout; M9.04/08 reopened, isolation [odom_ros2 PR #6](https://github.com/ARDev1161/odom_ros2/pull/6) pending. Catalog [odom_ros2 PR #4](https://github.com/ARDev1161/odom_ros2/pull/4) and global alignment [odom_ros2 PR #5](https://github.com/ARDev1161/odom_ros2/pull/5) stacked drafts pending. No M9 acceptance until regression green.


- M9 automated implementation PASS (2026-11-30). Final merged code: libodom dev f76b179b2fea3557c25781c4e26ec3241c940722 [CI 46341879809](https://github.com/ARDev1161/libodom/actions/runs/46341879809) 20/20, [ARM64 CI 46341879820](https://github.com/ARDev1161/libodom/actions/runs/46341879820) 1/1; RF2O dev 64a994f285a0b8d4f44822ba93440db73573efb6 [CI 46341372384](https://github.com/ARDev1161/rf2o_laser_odometry/actions/runs/46341372384) 3/3; odom_ros2 dev fac262920e969a2908872c617b3f5713fde6fe59 [CI 46342062972](https://github.com/ARDev1161/odom_ros2/actions/runs/46342062972) 3/3, RELATIVE_GRAPH_PASS and RF2O_GRAPH_END_TO_END_PASS. Exact tested PR trees equal merged trees. M9.10/M9.12 remain TODO until owner-led M12; M9.09b NOT APPLICABLE by owner decision. Missing historical graph keys still reject; no real calibration or hardware accuracy claim. M10 draft next; no release or main changes.


- M10 automated acceptance PASS: core dev 6f95b781b6ea9c71e8f0db357ae7f8edc9723d35 [CI 46408684777](https://github.com/ARDev1161/libodom/actions/runs/46408684777) 23/23, [QEMU 46408685019](https://github.com/ARDev1161/libodom/actions/runs/46408685019) 2/2, [native ARM64 46408684788](https://github.com/ARDev1161/libodom/actions/runs/46408684788) 1/1; wrapper dev cd1cf44b2fee76aa106811ba4cdcdac9ed9000f5 [CI 46408939580](https://github.com/ARDev1161/odom_ros2/actions/runs/46408939580) 3/3, actual RF2O and relative graph PASS. M10 6DoF profiles are C++ only; existing ROS adapter planar. No hardware acceptance. [M11 benchmark protocol](m11_benchmark.md), explicitly approved for automatic headless simulation; M12 remains manual.
