# Detailed execution plan

## Current position — update on every run

- Active milestone: **M5 — fault tolerance, adaptive trust and observability**
- Current substep: **M5.05 — WAIT CI**
- Next permitted action: verify M5.05 adaptive noise CI; repair if needed, then M5.06/07/08 disagreement and provenance.
- Last verified implementation: [4dd20e4](https://github.com/ARDev1161/libodom/commit/4dd20e425981f65749b62c26b8f810d4c747ba12); [CI 46217359665](https://github.com/ARDev1161/libodom/actions/runs/46217359665) success (five jobs).
- Pending CI for current step: [bc20b51](https://github.com/ARDev1161/libodom/commit/bc20b515206cb6638ce42920a7a9a81c59b9111d); [CI 46217605729](https://github.com/ARDev1161/libodom/actions/runs/46217605729) queued at recording.
- Blockers: none known; implementation gaps are mapped in the baseline audit.
- Last update: 2026-11-29, M5.03/04 verified PASS; M5.05 adaptive noise WAIT CI.
- Execution order (not numerical order): M0 → M2 → M3 → M5 → M4 → M6 → M7 → M8 → M9 (automated implementation only) → M10 → MANUAL HANDOFF; M1 already PASS. M11/M12 and deferred M9.10/M9.12 require interactive owner approval.

## Execution protocol

This file is the single source of truth for the next permitted substep. Read it, roadmap, relevant architecture/contracts and AGENTS.md on both branches before working. Accelerated execution: do as many compatible substeps as feasible per hourly run, targeting roughly two or more accepted rows per run on average and a prototype through M10 within 72 hours (target, not guarantee). Start by checking previous CI and correcting failures. Once green, immediately implement the next permitted work in the same run; never spend a whole run solely acknowledging green CI when work is feasible. Group coherent dependent steps in a batch, and parallelize independent work when safe. Each row retains its own deliverable, acceptance and evidence. Split large rows into stable child IDs when useful, then continue implementation if feasible. Do not renumber completed IDs. Prioritize functional end-to-end implementation over excessive tests, without weakening acceptance or silently dropping scope.

Status: TODO / IN PROGRESS / WAIT CI / PASS / BLOCKED / NOT APPLICABLE. PASS requires actual implementation or documentation artifact as appropriate, evidence, commit and all relevant green CI. NOT APPLICABLE requires explicit documented reason and owner approval for removing a committed capability. Never mark PASS or build a new dependent batch on unverified or failing prerequisite CI. A coherent batch may implement several related rows before one CI run, with per-row evidence mapped to the tested SHA. While CI is pending, prepare independent work or documentation if safe; avoid idle waits and overlapping edits. Reconcile all pending rows at the next run. If blocked on owner input or hardware, report precisely; continue only genuinely independent authorized work, never bypass a dependency or invent data. Candidate integrations may produce a documented no-go; do not present a rejected candidate as supported. Ask owner before dropping a planned capability or changing scope.

Code and tests in dev; plans/docs/site in documentation; main release-only. Never force-push or overwrite concurrent work. Use latest branch heads, compare-and-set updates where possible. At start verify previous progress/CI and branch heads; if another run has an active change, do not duplicate it. At finish update this header, row status, evidence (commit SHA, workflow links and conclusions, limitations), and roadmap milestone status as appropriate. Record WAIT CI if the run has not finished. If CI fails, repair the affected batch immediately within the current run when feasible, rerun CI and continue if verified green. Do not conceal failures behind unrelated changes. Record all rows in a batch with their tested commit and CI, and all outstanding WAIT CI rows in Current position. Each run reports completed/pending IDs, jobs passed/failed/pending, blockers, next permitted batch and progress toward the 72-hour goal. Do not equate green synthetic tests with production safety. Functionality first, focused tests. No custom filter/optimizer recursion where a suitable upstream implementation exists. No live robot movement, deployment, release or main merge without explicit owner approval. No automatic action in other repositories without permission. Core must remain sensor-agnostic; optional backends may declare stricter requirements. No absolute promise of safe continued movement from insufficient observations.

## Manual acceptance boundary
The hourly task executes only implementation/preparation substeps M0–M10. Existing M9.10 (physical hardware benchmark) and M9.12 (hardware acceptance/release review) remain TODO until owner-led M12; retain their IDs and do not mark PASS or NOT APPLICABLE merely to progress. M9.11 prepares the protocol automatically, not a real-robot test. M9 automatic implementation acceptance is separate from its deferred hardware closure, and M10 may proceed once the automated M9 substeps are complete. After the last permitted automatic step passes, set Current position to MANUAL HANDOFF, enumerate deferred checks and report to owner; pause the hourly task using the available authorized mechanism if possible, otherwise stop making changes and report the pause limitation. Never automatically start M11 or M12, even if they are TODO. Only the owner in an interactive session may initiate them. No automatic simulator setup, new repo, deployment, live movement, or release. Other existing owner/access/architecture blockers remain in force.

## Substeps

### M0 — Architecture and execution baseline
Milestone acceptance: Approved project direction; documented API, safety, backend and milestone contracts; explicit unresolved decisions.

| ID | Status | Deliverable | Acceptance / evidence |
|---|---|---|---|
| M0.01 | PASS | Define scope, branch separation, normalized observations and transform conventions | Existing architecture and contracts; documentation commits 6be0e3e, 3e15fb9. |
| M0.02 | PASS | Approve lightweight, fault-tolerant, sensor-agnostic, composable-backend direction | Owner approved direction in conversation; goals and backends catalog committed. This does not approve unreviewed implementation details. |
| M0.03 | PASS | Audit current dev API against goals and measurement contracts; publish concise gap list and resolve noncontroversial discrepancies in docs | [Baseline audit](baseline_audit.md); exact gaps and owner steps recorded. [Audit commit 68f5c65](https://github.com/ARDev1161/libodom/commit/68f5c659e508d101baf265b083511eadd2e56912); [site CI success](https://github.com/ARDev1161/libodom/actions/runs/46204417442). No implementation changes. |

### M1 — Core facade and registry foundation
Milestone acceptance: Compilable facade, independent same-type sources, generations, time/TF validation, injectable estimator, compiler CI.

| ID | Status | Deliverable | Acceptance / evidence |
|---|---|---|---|
| M1.01 | PASS | Implement Fusion facade, registry, source generation and lifecycle | 7b39254; CI 46198778419. |
| M1.02 | PASS | Validate observations, resolve timestamped extrinsics, reject invalid/stale inputs | 7b39254; CI 46198778419. |
| M1.03 | PASS | Exercise injected backend and duplicate sensor types | 7b39254; CI 46198778419. Full transactional behavior is M3. |

### M2 — Lightweight recursive estimator and composable model foundation
Milestone acceptance: EKF/UKF from upstream, independent optional build targets, interchangeable motion/model contracts, numerical and nominal trajectory checks.

| ID | Status | Deliverable | Acceptance / evidence |
|---|---|---|---|
| M2.01 | PASS | Implement six-state planar estimator with wheel, gyro, local flow and heading models | 83a4761; CI 46201517943; superseded numerical recursion. |
| M2.02 | PASS | Replace in-house EKF with pinned external mherb/kalman adapter | c11b1a3; CI 46201855582. |
| M2.03 | PASS | Implement backend factory registry and upstream UKF adapter | 5d22ed4; CI 46203581420. |
| M2.04 | PASS | Make EKF default, UKF opt-in; validate independent builds | e5be85b; CI 46203726870. |
| M2.05 | PASS | Extract current constant-body-velocity transition and process noise behind IMotionModel; preserve numerical behavior | Default transition/Jacobian and process covariance extracted; optional constructor injection, custom model functional scenario on EKF/UKF. [e9f9c89](https://github.com/ARDev1161/libodom/commit/e9f9c89c4b057bef0bf97a3f0e0aef36f4653088); [CI 46205179835](https://github.com/ARDev1161/libodom/actions/runs/46205179835) success. Motion registry remains M2.06. |
| M2.06 | PASS | Introduce motion-model factory/metadata and state-layout compatibility | [497de7c](https://github.com/ARDev1161/libodom/commit/497de7c26560f59ed60e5be07973394809b82d88); [CI 46209091483](https://github.com/ARDev1161/libodom/actions/runs/46209091483) success (all five jobs). Registry checks declared and actual semantic layout, custom model replay on EKF/UKF; construction-time only. Unknown selection returns null; caller must check before passing to constructor (null intentionally defaults). |
| M2.07 | PASS | Define measurement model descriptor with payload and residual/covariance dimensions, periodic rows, frames, temporal requirements and observed components | MeasurementDescriptor separates payload and residual dimensions, component/frame/time/layout metadata and periodic rows. Planar registration via map; capability and shape checks; legacy backend fallback remains. Custom two-value/one-tangent scenario. [5a4a740](https://github.com/ARDev1161/libodom/commit/5a4a740486db1f1ef296312df3ad760c1ce185d3); [CI 46210100844](https://github.com/ARDev1161/libodom/actions/runs/46210100844) success (all five jobs). |
| M2.08 | PASS | Separate pure observation prediction/residual/Jacobian contract and adapt existing models without regressions | PredictionFunction returns prediction and tangent Jacobian, optional ResidualFunction; shared linearization wraps declared periodic rows. Built-ins adapted, finite-difference nonlinear heading and offset flow tests, EKF/UKF scenarios. [5a4a740](https://github.com/ARDev1161/libodom/commit/5a4a740486db1f1ef296312df3ad760c1ce185d3); [CI 46210100844](https://github.com/ARDev1161/libodom/actions/runs/46210100844) success (all five jobs). |
| M2.08a | PASS | Define IUncertaintyModel and per-instance uncertainty configuration | Optional per-source immutable IUncertaintyModel computes observation covariance from resolved measurement and geometry; default native covariance plus configured noise_scale. Invalid policy output rejected atomically; synthetic height covariance test. Trust and source belief propagation remain later M5. [5a4a740](https://github.com/ARDev1161/libodom/commit/5a4a740486db1f1ef296312df3ad760c1ce185d3); [CI 46210100844](https://github.com/ARDev1161/libodom/actions/runs/46210100844) success (all five jobs). |
| M2.09 | PASS | Add differential-drive constraint as optional uncertain pseudo-observation; retain unconstrained planar default | Optional nonholonomic_lateral model is a zero lateral velocity pseudo-observation in the configured axle/control frame, with finite supplied noise. Explicit descriptor tag; does not refresh physical measurement validity. Default no active constraint; slip and disable/recovery scenario. [ce64e26](https://github.com/ARDev1161/libodom/commit/ce64e263e368223c2c29e42f706b4fe994162dff); [CI 46210294008](https://github.com/ARDev1161/libodom/actions/runs/46210294008) success (five jobs). |
| M2.10 | PASS | Add deterministic nominal replay fixtures for straight, rotation, arc, stationary and rotated/offset sensors | Both EKF/UKF replay stationary, straight, pure rotation and mixed arc with rotated/offset twist and heading; compare analytic truth, angular wrap, velocity and SPD finite covariance. [ce64e26](https://github.com/ARDev1161/libodom/commit/ce64e263e368223c2c29e42f706b4fe994162dff); [CI 46210294008](https://github.com/ARDev1161/libodom/actions/runs/46210294008) success (five jobs). |
| M2.11 | PASS | Check numerical conditioning, covariance PSD and bounded prediction across gaps | Reject indefinite process noise with LDLT, skip zero-duration prediction, validate finite payload even for custom residual. Tests invalid Q rollback, same-stamp correction and bounded gap rollback. Existing external filter math unchanged. [ce64e26](https://github.com/ARDev1161/libodom/commit/ce64e263e368223c2c29e42f706b4fe994162dff); [CI 46210294008](https://github.com/ARDev1161/libodom/actions/runs/46210294008) success (five jobs). |
| M2.12 | PASS | Close M2 baseline with evidence review and installable example for choosing EKF/UKF | Runnable and installable planar example selects available EKF/UKF explicitly; same synthetic straight trajectory via CTest in each enabled profile. Full package export deferred to M9.02; adaptive slip remains M5. [214c24d](https://github.com/ARDev1161/libodom/commit/214c24d7d483e8521a92396bdcbe5b9b5b0c37d7); [CI 46211803887](https://github.com/ARDev1161/libodom/actions/runs/46211803887) success (five jobs). |

### M3 — Runtime configuration, chronology and bounded recovery
Milestone acceptance: Atomic source changes, bounded queues, explicit late/overflow handling, reset epochs and replay capability.

| ID | Status | Deliverable | Acceptance / evidence |
|---|---|---|---|
| M3.01 | PASS | Add validated batch configuration transaction for sources | configure_sources validates complete desired set before swap, preserves unchanged entries, increments revision on real changes, invalid transactions leave handles/posterior unchanged. Single-source methods delegate. [214c24d](https://github.com/ARDev1161/libodom/commit/214c24d7d483e8521a92396bdcbe5b9b5b0c37d7); [CI 46211803887](https://github.com/ARDev1161/libodom/actions/runs/46211803887) success (five jobs). |
| M3.02 | PASS | Define and implement source reset epoch and sequence restart | reset_source issues new generation, restarts sequence and clears last accepted stamp, preserves pose/time cursor; old handles rejected. Changed configuration also rotates generation; queued handoff still M3.02b. [214c24d](https://github.com/ARDev1161/libodom/commit/214c24d7d483e8521a92396bdcbe5b9b5b0c37d7); [CI 46211803887](https://github.com/ARDev1161/libodom/actions/runs/46211803887) success (five jobs). |
| M3.02a | PASS | Define IDataSource lifecycle and normalized callback contract inside SensorInstance | IDataSource start(handle,sink)/stop contract with normalized, numeric and separate preliminary evidence events, direct submit retained; producer callbacks only enqueue. [442cc26](https://github.com/ARDev1161/libodom/commit/442cc2629e505da7e0fb3dc278afda81137954d6); [CI 46212048212](https://github.com/ARDev1161/libodom/actions/runs/46212048212) success (five jobs). |
| M3.02b | PASS | Implement SensorInstance data-source ownership and bounded callback handoff | SensorInstance owns transport and optional processor; bounded event-count mailbox, thread-safe callback handoff, serialized drain, explicit queue_overflow, old callback weak/generation invalidation; lifecycle regression incl failed start and reset. Changed/disabled/removed instances stop and require explicit reattach. [442cc26](https://github.com/ARDev1161/libodom/commit/442cc2629e505da7e0fb3dc278afda81137954d6); [CI 46212048212](https://github.com/ARDev1161/libodom/actions/runs/46212048212) success (five jobs). |
| M3.02c | PASS | Define optional ISourceProcessor and stock numeric processor composition | ISourceProcessor per-instance serialized typed numeric sample contract with normalized observation/evidence output, reset and generation/time/sequence validation; functional numeric-scale fixture. Stock device algorithms and semantic evidence validation remain scheduled M6/M5. [442cc26](https://github.com/ARDev1161/libodom/commit/442cc2629e505da7e0fb3dc278afda81137954d6); [CI 46212048212](https://github.com/ARDev1161/libodom/actions/runs/46212048212) success (five jobs). |
| M3.03 | PASS | Introduce bounded reorder queue with deterministic equal-stamp ordering | Bounded TemporalCoordinator reorder buffer with inclusive watermark, deterministic stamp/source/generation/sequence order, duplicate/overflow rejection, explicit flush_ready/flush_until; pending queue blocks direct submit/advance. Per-event correction outcomes. [28421a2](https://github.com/ARDev1161/libodom/commit/28421a2f27a07832a326459291a220e8ea56fcd3); [CI 46212312930](https://github.com/ARDev1161/libodom/actions/runs/46212312930) success (all five jobs). |
| M3.04 | PASS | Add per-source freshness and timestamp/clock diagnostics | Optional caller-clock arrival stamp and per-source timeout, received/latest acquisition/arrival/accepted diagnostics, skew/regression counts, freshness and ages at requested time. No implicit clock correction. [28421a2](https://github.com/ARDev1161/libodom/commit/28421a2f27a07832a326459291a220e8ea56fcd3); [CI 46212312930](https://github.com/ARDev1161/libodom/actions/runs/46212312930) success (all five jobs). |
| M3.05 | PASS | Define backend temporal capabilities and delay policy | Explicit TemporalPolicy and backend TemporalCapabilities; default rejects late observations, reorder before commit supported, rewind/fixed-lag explicitly unsupported until implemented. [28421a2](https://github.com/ARDev1161/libodom/commit/28421a2f27a07832a326459291a220e8ea56fcd3); [CI 46212312930](https://github.com/ARDev1161/libodom/actions/runs/46212312930) success (all five jobs). |
| M3.05a | PASS | Define TemporalCoordinator and interchangeable temporal policy contract | Transport-neutral coordinator with selectable immediate/reorder paths; acquisition vs arrival explicit, closed watermark rejects late, each queued observation drained once. Attached-source drain routes through ingest; generation change discards obsolete queued samples. [28421a2](https://github.com/ARDev1161/libodom/commit/28421a2f27a07832a326459291a220e8ea56fcd3); [CI 46212312930](https://github.com/ARDev1161/libodom/actions/runs/46212312930) success (all five jobs). |
| M3.06 | PASS | Implement bounded Gaussian checkpoints for compatible recursive estimator | Opaque per-backend immutable checkpoints capture planar state, covariance, timestamp and last physical update. Owner-token validation rejects foreign checkpoints; bounded history stores checkpoints before resolved observations/advances. [77415b2](https://github.com/ARDev1161/libodom/commit/77415b2582f8e7c74a4cf6236174aac55b225252); [CI 46216652909](https://github.com/ARDev1161/libodom/actions/runs/46216652909) success (five jobs). |
| M3.07 | PASS | Implement bounded delayed replay for supported recursive backends | Opt-in rewind_and_replay with count and duration bounds, resolved TF retained, source sequence/floor validation, suffix rollback on failure, no double counting; sorted-reference tests for EKF and UKF. Config change invalidates history without resetting posterior. [77415b2](https://github.com/ARDev1161/libodom/commit/77415b2582f8e7c74a4cf6236174aac55b225252); [CI 46216652909](https://github.com/ARDev1161/libodom/actions/runs/46216652909) success (five jobs). |
| M3.07a | PASS | Expose bounded non-mutating predictAt for supported backends | Read-only predict_at for initialized planar estimators, configurable bounded horizon (default 1 s), explicit old/out-of-range status and propagated covariance/freshness. Compare with committed prediction without mutating state. [77415b2](https://github.com/ARDev1161/libodom/commit/77415b2582f8e7c74a4cf6236174aac55b225252); [CI 46216652909](https://github.com/ARDev1161/libodom/actions/runs/46216652909) success (five jobs). |
| M3.07b | PASS | Expose sampled forecast trajectory using compatible motion model | Read-only sampled trajectory with bounded horizon and 256 samples, final horizon included, sequential prediction, all-or-nothing results. No new evidence; future freshness may expire. [77415b2](https://github.com/ARDev1161/libodom/commit/77415b2582f8e7c74a4cf6236174aac55b225252); [CI 46216652909](https://github.com/ARDev1161/libodom/actions/runs/46216652909) success (five jobs). |
| M3.08 | PASS | Implement explicit reset and history invalidation contract | Explicit reset_timeline modes preserve local pose or reset origin, rotate all generations and timeline_epoch, invalidate old checkpoints, stop transports and clear pending/replay queues; backend rejection leaves state untouched. Reset velocity prior is uncertain and validity cleared; no silent clock reset. [1e4aa69](https://github.com/ARDev1161/libodom/commit/1e4aa69400d0ca378eb1d625585a9bd88d4c798f); [CI 46216834041](https://github.com/ARDev1161/libodom/actions/runs/46216834041) success (five jobs). |
| M3.09 | PASS | Validate live disable, re-add, timeout and recovery under reordered input | Both EKF/UKF replay fixtures exercise source reset/disable/remove/re-add with pending reorder data, stale-generation rejection, timeout and recovery, new clock epoch and deliberate reset; retain pose on source changes and continuity reset. [1e4aa69](https://github.com/ARDev1161/libodom/commit/1e4aa69400d0ca378eb1d625585a9bd88d4c798f); [CI 46216834041](https://github.com/ARDev1161/libodom/actions/runs/46216834041) success (five jobs). |

### M4 — Local/global estimator composition
Milestone acceptance: Independent global alignment, map correction, uncertainty and one continuous odom output.

| ID | Status | Deliverable | Acceptance / evidence |
|---|---|---|---|
| M4.01 | TODO | Define local/global roles, anchor state and common-time composition API | Explicit valid/invalid outputs; no global pose before anchor. |
| M4.02 | TODO | Add bounded local pose lookup/interpolation with uncertainty semantics | Queries outside supported history return explicit failure. |
| M4.03 | TODO | Implement absolute planar pose normalization and map-from-odom transform composition | Known synthetic anchor matches at same timestamp; local pose unchanged. |
| M4.04 | TODO | Connect an external Gaussian filter for global alignment with conservative uncertainty policy | Repeated correlated local evidence not double-counted; uncertainty limitations explicit. |
| M4.05 | TODO | Add global position-only model and partial anchor validity | Position cannot imply independently observed yaw; offset applied. |
| M4.06 | TODO | Implement explicit global relocalization/reset and correction event API | Global correction may jump; local state remains continuous. |
| M4.07 | TODO | Add local/global composition example and regression replay | EKF local + compatible global estimator; no anchor/dropout/relocalization scenarios; close M4. |

### M5 — Fault tolerance, adaptive trust and observability
Milestone acceptance: No mandatory sensor, safe partial validity, source recovery, correlation policy, measurable fault scenarios.

| ID | Status | Deliverable | Acceptance / evidence |
|---|---|---|---|
| M5.01 | PASS | Define health state machine, reason codes and per-source configurable timeout/quality policy | Explicit per-source health state/reason, configurable consecutive rejection and recovery counts, optional timeout and evidence schemas, native noise_scale separate. Health is diagnostic, not trust or independent fault attribution. [9bdab5f](https://github.com/ARDev1161/libodom/commit/9bdab5f782a3613ab475d34771d52ef54032aae2); [CI 46217081042](https://github.com/ARDev1161/libodom/actions/runs/46217081042) success (five jobs). |
| M5.01a | PASS | Define and validate bounded typed quality/context evidence envelope | Bounded versioned QualityEvidence with scalar/bool/int/enum, unit/producer/schema/range validation, provenance IDs, validity duration and optional exact sequence/stamp association, max 32 registered metrics per source. Latest per metric, missing/stale/future/mismatched diagnostics, duplicate/unknown/invalid rejected, generation reset clears data. Attached source reports evidence statuses separately; no required metrics by default. [9bdab5f](https://github.com/ARDev1161/libodom/commit/9bdab5f782a3613ab475d34771d52ef54032aae2); [CI 46217081042](https://github.com/ARDev1161/libodom/actions/runs/46217081042) success (five jobs). |
| M5.02 | PASS | Implement freshness/timeout health transitions and source diagnostics | diagnostics_at uses accepted acquisition age and explicit timeout; stale/future/required-missing reasons, recovery hysteresis on newer accepted inputs; silent source does not block other source. Tests for silence, recovery and invalid quality. [9bdab5f](https://github.com/ARDev1161/libodom/commit/9bdab5f782a3613ab475d34771d52ef54032aae2); [CI 46217081042](https://github.com/ARDev1161/libodom/actions/runs/46217081042) success (five jobs). |
| M5.03 | PASS | Expose per-observation innovation statistics from compatible backends | Optional backend innovation reports with residual, S covariance, dimension, NIS and exact source stamp/sequence. EKF linearized moments; UKF uses upstream sigma-point prediction and covariance in local chart; unsupported explicit. Nonlinear regression differentiates EKF/UKF statistics. [4dd20e4](https://github.com/ARDev1161/libodom/commit/4dd20e425981f65749b62c26b8f810d4c747ba12); [CI 46217359665](https://github.com/ARDev1161/libodom/actions/runs/46217359665) success (five jobs). |
| M5.04 | PASS | Implement robust innovation gate with configurable thresholds and reason counters | Per-source opt-in NIS threshold, no default gate. Outlier rejects before correction and preserves posterior/cursor; diagnostics count and identify rejection. Replay inserts report and rolls back on rejection, retries verified. No independent fault attribution. [4dd20e4](https://github.com/ARDev1161/libodom/commit/4dd20e425981f65749b62c26b8f810d4c747ba12); [CI 46217359665](https://github.com/ARDev1161/libodom/actions/runs/46217359665) success (five jobs). |
| M5.05 | WAIT CI | Implement bounded adaptive covariance scaling with hysteresis and recovery | Optional bounded multiplier with configurable asymmetric hysteresis, explicit validated intrinsic metric and/or baseline NIS thresholds; no metric double counting (integrator declaration), duplicate evidence cannot vote twice, new scale applies next correction; stored scale frozen in history and historic insertion does not train. Separate baseline and applied NIS; no independent trust claim. Tests EKF/UKF. [bc20b51](https://github.com/ARDev1161/libodom/commit/bc20b515206cb6638ce42920a7a9a81c59b9111d); [CI 46217605729](https://github.com/ARDev1161/libodom/actions/runs/46217605729) queued at recording. |
| M5.06 | TODO | Implement ambiguous-disagreement handling and independent evidence policy | Two disagreeing sensors cannot identify culprit without independent evidence; expose ambiguity. |
| M5.07 | TODO | Add source provenance and dependency/correlation groups | AHRS/gyro, VIO/IMU and shared hardware failure groups represented separately from topic IDs. |
| M5.08 | TODO | Reject known duplicate evidence and unsupported correlations conservatively | Tests use shared provenance; no independent fusion of known duplicated data. |
| M5.08a | TODO | Define independent-reference cross-validation contract and trust evidence provenance | Exclude tested source, its historical contributions or dependent streams; compare only common observable components at same time; no confidence update when evidence insufficient. |
| M5.08b | TODO | Implement bounded lightweight cross-source consistency check | Use independent comparable observations or verified independent reference; account for covariances and shared evidence; no default N full estimators; conflicting references expose ambiguity. |
| M5.08c | TODO | Implement configurable cross-validation trust update and recovery | Use prior trust of independent peers, intrinsic quality and evidence strength; asymmetric hysteresis, bounded scaling, minimum independent support, no self-confirmation or majority-vote guarantee; replay deterministic. |
| M5.08d | TODO | Define optional source-local belief/odometry provider contract | Sources may supply timestamped Gaussian or multimodal beliefs with frame, observed subspace, provenance and uncertainty propagation; partial sensors not forced to produce full pose. |
| M5.08e | TODO | Implement per-source diagnostic uncertainty and context hook | Expose native measurement uncertainty, effective covariance, trust/reasons and optional aligned predicted belief; test geometry/height-dependent noise using synthetic context; no fake pose or independent probability. |
| M5.08f | TODO | Implement correlation-aware Gaussian track-fusion candidate evaluation | Review Covariance Intersection or other suitable upstream implementation, applicability and common-prior handling; optional track fusion only; no naive multiplication of correlated posteriors. |
| M5.09 | TODO | Implement planar observed-subspace/axis validity and uncertainty tracking | Use recent information and motion-model assumptions; no false full validity from gyro-only or stale predictions. |
| M5.10 | TODO | Handle no-source prediction, bounded outage and recovery without deadlocking at max_time_gap | Explicit degraded/invalid status, uncertainty growth, controlled resume/reanchor contract. |
| M5.11 | TODO | Add wheel-only and complete camera-twist-only cold start and continuous replay | Use current generic metric planar twist observation for wheel/camera fixtures; no dependence on M6 image adapters. Each sufficient source works without IMU; partial flow or gyro reports only observed components. |
| M5.12 | TODO | Add systematic dropout/reconnect matrix across supported source combinations | Disable all but one then recover; shared camera+IMU outage; no unannounced reset. |
| M5.13 | TODO | Add plausible biased wheel/slip and low-texture camera-quality scenarios | Compare adaptive vs fixed-trust and wheel-only baselines; record when fault attribution is impossible. |
| M5.13a | TODO | Replay leave-one-out fault attribution, contradictory peers and recovery | Wheel slip against independent metric camera and LiDAR evidence; shared camera/IMU or duplicated streams cannot count twice; low-reference confidence freezes attribution; confidence recovers after agreement. |
| M5.14 | TODO | Add low-overhead benchmark for healthy and degraded EKF/UKF paths | Report CPU/RAM, p95/p99 latency, scenario rates and machine; do not invent target thresholds. RK3588 owner-accepted budget <=50% of one A55 average; optimize toward 10%, stretch 5%; measure complete enabled pipeline, not only filter. |
| M5.15 | TODO | Close fault-tolerance acceptance and review remaining safety limitations | Evidence links, known failure modes, independent-reference trust and diagnostic uncertainty; navigation policy belongs to application. |

### M6 — Extended sensor and motion models
Milestone acceptance: Camera/relative odometry, pose/range/bearing models and independent sensor instances.

| ID | Status | Deliverable | Acceptance / evidence |
|---|---|---|---|
| M6.01 | TODO | Define interval measurement and two-endpoint geometry/reset semantics | Relative pose references both timestamps; capabilities and covariance tangent explicit. |
| M6.02 | TODO | Add planar relative-pose measurement support to compatible temporal estimator | Use proper joint temporal uncertainty or explicitly reject; no naive independent increments. |
| M6.03 | TODO | Add normalized floor optical-flow metric twist/delta adapter contract | Scale/height/texture/rotation quality and observed axes explicit; no raw CV in core. |
| M6.04 | TODO | Add complete planar camera odometry model including yaw when observable | Downward camera supports single-source operation only with metric scale and observable rotation. |
| M6.05 | TODO | Add VIO and LiDAR odometry normalized adapters including reset/provenance semantics | Relative or absolute frames explicit; correlated upstream evidence checked. |
| M6.05a | TODO | Implement optional low-cost LiDAR scan evidence processor | Typed ranges/angles/limits, finite/valid fraction and angular coverage; no false motion estimate or static/dynamic labeling from raw scan alone. |
| M6.05b | TODO | Evaluate optional lightweight planar scan-to-scan odometry processor | RF2O first candidate; compare sparse geometric feature tracking, runtime/accuracy, license/API/footprint and covariance/degeneracy outputs. No map/loop closure, no mandatory IMU or wheel prior, track deskew/prior lineage. Keep external odometry path; split actual integration after candidate review and owner approval for substantial dependencies. GPLv3 upstream; approved separate-process integration direction, never link into core; evaluate A55 cost and uncertainty before enabling. |
| M6.06 | TODO | Add known-landmark pose/ArUco observation model | Known landmark transform and uncertainty; ambiguous detection handled explicitly. |
| M6.07 | TODO | Add UWB/range scalar nonlinear model with lever arm | Known anchor, correct Jacobian, singular range handling. |
| M6.08 | TODO | Add bearing and absolute position models with angular residuals | Degenerate geometry explicitly handled; no forced triangulation. |
| M6.08a | TODO | Implement optional GNSS fix-to-local-position processor | Configured datum and local tangent frame, correct covariance convention, standard status/metadata, unknown metadata explicit; use reusable geodesy where appropriate, no RF processing. |
| M6.09 | TODO | Add dynamic mount model requirements and one supported velocity case | Endpoint transforms and relative mount twist where needed; reject unavailable motion information. |
| M6.09a | TODO | Implement optional encoder/joint numeric processor | Typed tick/angle/rate inputs, wheel geometry, time and wrap/reset handling, covariance and plausibility; compare to known synthetic motion, no mandatory current/contact. |
| M6.09b | TODO | Implement optional IMU numeric evidence processor | Bounded rolling variance/vibration indicators, known-range saturation and timestamp checks, optional bias/context; no inference of rest from acceleration alone; spatial specific-force fusion remains M10.07. |
| M6.10 | TODO | Add additional planar motion models: omnidirectional and Ackermann, with configurable uncertainty | Model selection independent of sensor type; tests with slip and compatible state layout. |
| M6.11 | TODO | Run heterogeneous replay with multiple same-type sensors and landmark/range updates | Check geometry, epochs and supported capabilities; final M6 acceptance after M6.11a–b. |
| M6.11a | TODO | Review model-specific trust evidence after extended sensors are implemented | Document producer profiles and required/optional metric definitions for wheel slip, LiDAR static geometry, optical height/texture, IMU saturation/vibration, VIO tracking, UWB NLOS; upstream or optional built-in numeric processors calculate objective metrics; core does not perform device-specific raw processing. |
| M6.11b | TODO | Implement selected configurable quality-to-trust mappings in bounded child steps | Split by source/model before implementation; each policy consumes objective upstream or built-in processor metrics, with explicit validity, calibration assumptions, missing-context behavior and synthetic replay; no raw CV in core or unverified universal thresholds; close M6 after model-specific acceptance. |

### M7 — Optional advanced Gaussian and graph backend modules
Milestone acceptance: Independent dependencies, capability negotiation, reusable replay and measured cost/accuracy.

| ID | Status | Deliverable | Acceptance / evidence |
|---|---|---|---|
| M7.01 | TODO | Extend backend descriptors with supported model/state/temporal/output requirements | Configuration rejects incompatible combinations; no silent fallback. |
| M7.02 | TODO | Review and adapt upstream square-root EKF as separately selectable target | Pinned dependency, covariance conditioning and zero-dt/initialization checks; common replay. |
| M7.03 | TODO | Review and adapt upstream square-root UKF as separately selectable target | Sigma refresh, angle charts, numerical failures and common replay. |
| M7.04 | TODO | Audit MRPT EKF/IEKF/UKF API, license, footprint and model compatibility | Record go/no-go with source references; split integrations into separate steps if needed. |
| M7.05 | TODO | Integrate first approved MRPT Gaussian adapter, preferably IEKF | Independent CMake target and actual common replay; blocked if no suitable adapter. |
| M7.06 | TODO | Integrate additional approved MRPT EKF/UKF variants one at a time | Independent IDs and CI per variant; split into child steps before coding if more than one adapter is needed. |
| M7.07 | TODO | Evaluate external linear KF and CKF implementations separately for useful compatible models | Pin candidates only after license/API review; record applicability and go/no-go. |
| M7.08 | TODO | Integrate approved linear KF module for strictly linear model combinations | Reject nonlinear model configuration; no homegrown filter recursion. |
| M7.09 | TODO | Integrate approved CKF module | Verify nonlinear observation, angle behavior and fault replay. |
| M7.10 | TODO | Review IMM library and composition contract with multiple motion models | Verify license/API, transition probabilities and common state compatibility. |
| M7.11 | TODO | Implement approved IMM adapter and mode diagnostics | Use existing algorithm; bounded modes, shared evidence not counted twice. |
| M7.12 | TODO | Add optional GTSAM dependency with pinned version and isolated CMake target | Core-only build unaffected; graph dependency builds in CI. |
| M7.13 | TODO | Implement sensor-agnostic planar fixed-lag graph state and motion factors | No required IMU; existing GTSAM optimizer; bounded window. |
| M7.14 | TODO | Connect wheel, gyro and flow factors to GTSAM adapter | Same normalized measurements and lever arms; one-source compatible behavior. |
| M7.15 | TODO | Add relative/absolute factors and delayed graph updates | Fixed lag expiry explicit; current local pose output semantics documented. |
| M7.16 | TODO | Integrate GTSAM batch optimizer as offline reference module | Same replay input, trajectory and uncertainty limitations; no real-time claim. |
| M7.17 | TODO | Evaluate Ceres window optimizer and marginalization/covariance contract | Proceed only with suitable existing approach; no fake support. |
| M7.18 | TODO | Integrate approved Ceres window adapter if feasible | Bounded window, uncertainty and explicit failure; independent dependency. |
| M7.19 | TODO | Evaluate Holistic Fusion adapter against IMU/temporal/pose contracts | Optional IMU-centric profile only; document incompatibilities and failure behavior. |
| M7.20 | TODO | Integrate approved Holistic Fusion adapter if feasible | Pin upstream, enforce its IMU requirement at profile boundary; no requirement imposed on core. |
| M7.21 | TODO | Define compatible Gaussian posterior export/import and transactional runtime switch | Time/frame/layout checks, rollback, continuity; no lossy graph/particle conversion. |
| M7.22 | TODO | Implement runtime switching between compatible Gaussian modules | No pose reset; bad switch rolls back; test EKF/UKF. |
| M7.23 | TODO | Run common replay and performance comparison across available modules | Accuracy, consistency, CPU/RAM/latency, build independence; publish evidence and close M7. |

### M8 — Multi-hypothesis global localization
Milestone acceptance: Particle/mixture output, radio fingerprints and explicit global ambiguity.

| ID | Status | Deliverable | Acceptance / evidence |
|---|---|---|---|
| M8.01 | TODO | Define global multi-hypothesis posterior and bounded hypothesis output API | Weights, frames and validity; no forced mean/covariance flattening. |
| M8.02 | TODO | Review and pin MRPT particle filter dependency and observation interfaces | License/API/footprint and resampling policy documented. |
| M8.03 | TODO | Implement particle global estimator adapter with motion propagation | Bounded particle budget, no mandatory IMU, deterministic seeded replay. |
| M8.04 | TODO | Add landmark/range likelihood adapter for particle estimator | Ambiguous measurements retain multiple hypotheses. |
| M8.05 | TODO | Define radio fingerprint input, location hypotheses and calibrated likelihood contract | Wi-Fi/BLE observations treated as uncertain, not exact pose. |
| M8.06 | TODO | Implement fingerprint likelihood ingestion and global hypothesis update | Ambiguous rooms retained; provenance and bounded memory. |
| M8.07 | TODO | Implement confidence-gated map alignment selection and relocalization | No unjustified global jump; local odom independent. |
| M8.08 | TODO | Evaluate optional Gaussian-mixture representation and reusable library | Record go/no-go; if approved, split into concrete integration steps. |
| M8.08a | TODO | Define Gaussian mixture / particle / likelihood output and diagnostic density projection | Distinguish calibrated posterior, source likelihood and reliability-weighted support score; preserve distinct peaks, weights, frames/time and observable subspace; bounded visualization on demand. |
| M8.08b | TODO | Evaluate and integrate suitable optional Gaussian Sum Filter backend in bounded child steps | Review existing implementations, license, mixture reduction and resource bounds; use upstream numerical algorithm; preserve incompatible hypotheses without forcing mean. |
| M8.08c | TODO | Implement optional robust fault-hypothesis likelihood combination for supported multimodal backend | Calibrated good/fault mixture or justified alternative; independent likelihoods multiply with prior once, competing hypotheses sum; known correlated evidence handled conservatively. |
| M8.08d | TODO | Add diagnostic probability/support heatmap sampler | Evaluate aligned source and fused density on demand; peaks and gradients, labeled normalization and uncertainty; no required raster per tick; distinguish support-score heatmap from posterior. |
| M8.09 | TODO | Validate ambiguous/global recovery replay and resource limits | Compare particle and available Gaussian/global modes; close M8. |

### M9 — ROS 2 and deployment integration
Milestone acceptance: Separate odom_ros2 integration, TF ownership, replay and Yocto deployment preparation. Physical benchmarks and release acceptance deferred to M12; M9 automatic implementation completion does not require physical tests.

| ID | Status | Deliverable | Acceptance / evidence |
|---|---|---|---|
| M9.01 | TODO | Define ROS 2 integration package/API and parameters from stable core contracts | Document messages, lifecycle and backend selection; no ROS in core. |
| M9.02 | TODO | Prepare core CMake install/export and external consumer smoke | Install selected targets; independent core consumer compiles. |
| M9.03 | TODO | Create odom_ros2 repository/package only with owner approval or use existing authorized repo | If repo creation/permissions require user, mark BLOCKED; do not create unauthorized resources. |
| M9.04 | TODO | Implement TF2 provider and normalized timestamp handling | Correct frames and timestamps; missing TF explicit. |
| M9.05 | TODO | Implement configurable subscriptions for multiple odometry/twist/IMU sources | Dynamic instances, no fixed mandatory topic. |
| M9.05a | TODO | Map optional upstream quality/context messages into generic evidence input | Prefer existing standard message mappings; versioned custom evidence message only if needed; timestamp/epoch matching, no metadata required for legacy sensors; no raw device processing in ROS adapter; map standard numeric samples into optional built-in processors. |
| M9.05b | TODO | Add optional separately executed RF2O ROS 2 integration and CMake profile | Proposed ODOM_ROS2_WITH_RF2O default OFF; ON resolves pinned external executable and enables launch/config, never links RF2O into core; test OFF/ON, missing dependency, TF ownership, valid uncertainty and provenance; GPL compliance and target replay. Depends on M6.05b audit. |
| M9.06 | TODO | Publish odometry, covariance, validity and source diagnostics | One owner per TF edge; no duplicate map/odom broadcaster. |
| M9.07 | TODO | Connect runtime lifecycle/configuration and backend choices to ROS 2 | Atomic updates or explicit rejection, no silent switching. |
| M9.08 | TODO | Add ROS 2 bag replay fixture and launch smoke | Recorded inputs, correct time semantics; no live robot commands. |
| M9.09 | TODO | Prepare offline Yocto recipe/toolchain build on arm64 | Pinned sources, optional dependencies, reproducible build evidence. |
| M9.10 | TODO | Benchmark QCM6490/RB3 hardware using owner-provided logs or approved access | MANUAL ONLY, deferred to M12.05; no invented device results. |
| M9.11 | TODO | Prepare operator-supervised real robot validation protocol | Safety and stop criteria; no remote motion or deployment without explicit approval. |
| M9.12 | TODO | Record owner-approved hardware results and release readiness review | MANUAL ONLY, deferred to M12.06; hardware evidence required; main merge and release need explicit approval. |

### M10 — SE(3) and additional advanced motion models
Milestone acceptance: Extensible 3D state/manifold, optional ESKF, no mandatory IMU for compatible noninertial profiles.

| ID | Status | Deliverable | Acceptance / evidence |
|---|---|---|---|
| M10.01 | TODO | Define SE(3) tangent, covariance, state layouts and manifold model contract | Explicit frame convention; no Euler singularity in orientation representation. |
| M10.02 | TODO | Review reusable SE(3) geometry and external error-state filter libraries | License/API/pinning and sensor requirements; record decision. |
| M10.03 | TODO | Implement 3D noninertial constant-twist model using approved geometry library | No mandatory IMU; compatible full-twist source; gravity not fabricated. |
| M10.04 | TODO | Add 3D pose/twist and gyroscope observation models | Frame/lever-arm and covariance consistency. |
| M10.05 | TODO | Connect compatible 3D Gaussian numerical backend | Common interface, manifold update, partial observability; independent target if needed. |
| M10.06 | TODO | Integrate approved ESKF backend with optional inertial profile | Bias and gravity semantics; declare IMU requirement for inertial profile only. |
| M10.07 | TODO | Add 3D acceleration/AHRS models with bias and correlation policy | Specific force and gravity sign documented; shared IMU evidence controlled. |
| M10.08 | TODO | Add 6DoF trajectory and outage replay, 2D regression and resource comparison | No regressions to lightweight core; close M10 with evidence. |


### M11 — Interactive simulation acceptance (MANUAL ONLY)
Owner and assistant work together after automated implementation through M10. Choose Gazebo or Isaac Sim at the interactive session; no simulator or robot-model selection frozen yet. Use two available robot models (prefer different drive geometries where practical), existing assets and compatible sensor models. This is an acceptance/integration environment, not an automated task or new SLAM implementation.

| ID | Status | Deliverable | Acceptance / evidence |
|---|---|---|---|
| M11.01 | TODO | Select Gazebo or Isaac Sim and two existing robot models | Owner confirms installed environment, ROS 2 compatibility, models and available simulation resources. |
| M11.02 | TODO | Configure robot models, test world and sensor streams | LiDAR, encoders, IMU and optional optical flow/other supported sensors; TF, timestamps, rates and ground truth correct. |
| M11.03 | TODO | Integrate odom_ros2 and optional RF2O with simulation | One TF owner, separate ground truth only for evaluation, comparable single-source and fused profiles. |
| M11.04 | TODO | Run nominal and fault-injection trajectories | Straight, turns, loops, wheel slip, moving objects, sensor dropout, delayed/conflicting data and recovery; use supported simulation mechanisms. |
| M11.05 | TODO | Evaluate accuracy, uncertainty, trust and resource use | ATE/RPE, yaw and velocity errors, consistency, trust attribution and recovery; compare identical trajectories and report limitations. |
| M11.06 | TODO | Review defects, repair and repeat relevant scenarios interactively | Owner agrees simulation acceptance before supervised real-robot trials; no automatic release. |

### M12 — Interactive BeerBot acceptance (MANUAL ONLY)
Owner operates the real robot, approves each test and controls emergency stop. Assistant helps configure, interpret logs and implement fixes interactively. No scheduled automation runs this milestone or commands hardware. Simulation acceptance precedes motion tests.

| ID | Status | Deliverable | Acceptance / evidence |
|---|---|---|---|
| M12.01 | TODO | Inventory actual BeerBot sensors, compute, firmware and integration | Verify topic/frame/time contracts, mount geometry, actual hardware and safety controls; agree deployment and stop protocol. |
| M12.02 | TODO | Record stationary and operator-supervised nominal trajectories | Start stationary; then controlled low-speed motion in cleared area after owner approval. Record bags, reference/ground truth where available. |
| M12.03 | TODO | Evaluate single-source and fused profiles | Compare odometry drift, validity and trust under normal conditions; no fabricated truth when reference unavailable. |
| M12.04 | TODO | Validate controlled sensor degradation and recovery | Prefer offline bag fault injection first; any live fault scenario requires separate owner approval and safe conditions; verify stop/rollback behavior. |
| M12.05 | TODO | Measure CPU/RAM/latency with concurrent SLAM | On actual BeerBot compute; RK3588 A55 budget measured on RK3588 if available. Close deferred M9.10 only with the required target hardware evidence or an explicitly owner-approved revised hardware scope. |
| M12.06 | TODO | Review and fix issues, retest, record acceptance and release readiness | Close deferred M9.12 with owner-approved evidence; no automatic main merge or release. |


## Run log
- 2026-11-29: plan initialized; prior M1 and M2.01–04 evidence retained. First task M0.03. Project goals and backend split approved by owner; detailed implementation choices remain subject to review. No code changed by this planning commit.

- 2026-11-29: M0.03 static audit against e5be85b completed; site CI required before marking PASS. No dev changes. Next implementation substep M2.05 after audit acceptance.

- 2026-11-29: M0.03 PASS; documentation site CI 46204417442 green. M0 closed; M2.05 next.

- 2026-11-29: M2.05 WAIT CI, [e9f9c89](https://github.com/ARDev1161/libodom/commit/e9f9c89c4b057bef0bf97a3f0e0aef36f4653088), [CI 46205179835](https://github.com/ARDev1161/libodom/actions/runs/46205179835) in_progress. No new motion algorithms; existing default math unchanged, custom injection tested by shared scenario. Next check this CI.

- 2026-11-29: M2.05 PASS, CI 46205179835 success and site CI 46205223453 success. Owner approved source-owned data acquisition, source-specific uncertainty, independent peer-based adaptive trust and multimodal probability diagnostics. New bounded substeps inserted without renumbering prior IDs. No implementation change; current next M2.06.

- 2026-11-29: owner confirmed upstream sensor producers own raw processing and intrinsic quality extraction. Added sensor producer contract and two bounded integration steps M5.01a/M9.05a; clarified M6.11 policy scope. Prior design site CI 46207128271 green. No dev changes; next M2.06 unchanged.

- 2026-11-29: refined sensor acquisition/quality design after owner feedback. Optional stock numeric processors for wheel, IMU, GNSS and LiDAR evidence; objective image/track metrics upstream, final trust computed by libodom. Added M3.02c, M6.05a–b, M6.08a, M6.09a–b. Optional full LiDAR registration dependency remains a review decision. Previous site CI 46207675535 green. No dev changes; next M2.06.

- 2026-11-29: clarified optional local LiDAR odometry versus external SLAM. M6.05b evaluates RF2O/sparse feature tracking, no scan-to-map or loop closure; report uncertainty, lineage and degeneracy. No dev changes; M2.06 next.

- 2026-11-29: prior LiDAR scope site CI 46208245582 passed. RF2O GPLv3 verified; no direct linkage pending licensing decision. Record provisional A55 resource profile in validation, benchmark under external SLAM load. No implementation changes; M2.06 next.

- 2026-11-29: owner accepts <=50% of one Cortex-A55 average for lightweight enabled odometry, optimization goal <=10% and stretch <=5%. RF2O separate process selectable by CMake in future odom_ros2; M9.05b added. Apache-2.0 recommended, license decision awaits confirmation; no LICENSE or code changed. Previous site CI 46208393737 passed. M2.06 next.

- 2026-11-29: owner approved Apache-2.0. [dev license commit c2583df](https://github.com/ARDev1161/libodom/commit/c2583df894a59d1468da90fe18572c785fbf8de1) adds full LICENSE, NOTICE, pinned upstream MIT notice and third-party distribution policy. Documentation licensed under same terms for project-authored content. No algorithm changes; M2.06 remains next after checking current dev CI as usual. Main untouched; RF2O remains separate GPLv3 process planned M9.05b. Previous site CI 46208591900 passed.

- 2026-11-29: M2.06 WAIT CI. [497de7c](https://github.com/ARDev1161/libodom/commit/497de7c26560f59ed60e5be07973394809b82d88); [CI 46209091483](https://github.com/ARDev1161/libodom/actions/runs/46209091483) in_progress/pending. Registry checks declared and actual semantic layout, custom model replay on EKF/UKF; construction-time only. Unknown selection returns null; caller must check before passing to constructor (null intentionally defaults). Previous license CI 46208798296 success. No other implementation step started.

- 2026-11-29: owner requests manual M11 simulation and M12 BeerBot acceptance. Twelve manual substeps added; M9.10/M9.12 deferred to M12, existing IDs/statuses retained. Automated implementation ends after M10; pause at manual handoff. Current M2.06 WAIT CI unchanged.

- 2026-11-29: M2.06 PASS, exact dev CI 46209091483 all five jobs green; manual-acceptance plan site CI 46209229725 green. Owner explicitly removed one-substep-per-run restriction. Check/fix CI and continue compatible implementation within same run, batch several rows when feasible; target prototype through M10 by 2026-12-02 (72-hour goal, not guarantee). M11/M12 and M9.10/M9.12 remain manual. M2.07 next. No code changes in this policy update.

- 2026-11-29: manual immediate run, M2.07/08/08a implementation batch committed. [5a4a740](https://github.com/ARDev1161/libodom/commit/5a4a740486db1f1ef296312df3ad760c1ce185d3); [CI 46210100844](https://github.com/ARDev1161/libodom/actions/runs/46210100844) queued at recording. No new backend or dependency; next M2.09 once verified.

- 2026-11-29: M2.07/08/08a CI 46210100844 all five jobs green, docs CI 46210153874 green. Continued in same immediate run, M2.09/10/11 committed. [ce64e26](https://github.com/ARDev1161/libodom/commit/ce64e263e368223c2c29e42f706b4fe994162dff); [CI 46210294008](https://github.com/ARDev1161/libodom/actions/runs/46210294008) queued at recording.

- 2026-11-29: second immediate run verified prior batch M2.09/10/11 CI 46210294008 and site CI 46210338233 success. Implemented coherent M2.12/M3.01/02 batch. [214c24d](https://github.com/ARDev1161/libodom/commit/214c24d7d483e8521a92396bdcbe5b9b5b0c37d7); [CI 46211803887](https://github.com/ARDev1161/libodom/actions/runs/46211803887) in progress.

- 2026-11-29: second immediate run verified M2.12/M3.01/02 CI 46211803887 (all five) and site CI 46211853399 success. M2 PASS; M3 active. Continued same run implementing M3.02a/b/c. [442cc26](https://github.com/ARDev1161/libodom/commit/442cc2629e505da7e0fb3dc278afda81137954d6); [CI 46212048212](https://github.com/ARDev1161/libodom/actions/runs/46212048212) queued at recording. No raw driver processing; typed evidence not yet consumed for trust. Event-count bound, not byte-size bound; no automatic resource recreation.

- 2026-11-29: second immediate run M3.02a/b/c exact CI 46212048212 all five green; site CI 46212108771 green. Continued same run implementing M3.03/04/05/05a. [28421a2](https://github.com/ARDev1161/libodom/commit/28421a2f27a07832a326459291a220e8ea56fcd3); [CI 46212312930](https://github.com/ARDev1161/libodom/actions/runs/46212312930) in progress. Rewind/replay and fixed lag explicitly unsupported. Queue duplicate lookup linear in bounded queue size; resource tuning later. No clock-domain conversion; arrival stamp optional. Evidence/trust later M5.

- 2026-11-29: verified M3.03/04/05/05a exact dev CI 46212312930 all five jobs green. Second immediate run delivered ten newly verified substeps in three implementation/CI batches (M2.12; M3.01/02/02a/b/c/03/04/05/05a). Documentation site CI 46212373844 not yet confirmed green at recording; no site result invented. M3.06 next. No main change.

- 2026-11-29: manual run verified prior dev CI 46212312930 all five jobs and site CI 46212441746 success. Implemented M3.06/07/07a/07b. [77415b2](https://github.com/ARDev1161/libodom/commit/77415b2582f8e7c74a4cf6236174aac55b225252); [CI 46216652909](https://github.com/ARDev1161/libodom/actions/runs/46216652909) in progress. Replay is opt-in, deterministic model/noise callbacks required; equal timestamps preserve prior arrival order, old generation/history barrier rejects late data, replay may revise current estimate. No graph fixed lag yet. Forecast is non-mutating. M3.08/09 remain open.

- 2026-11-29: M3.06/07/07a/07b CI 46216652909 all five green; documentation site CI 46216703362 green. Continued with M3.08/09. [1e4aa69](https://github.com/ARDev1161/libodom/commit/1e4aa69400d0ca378eb1d625585a9bd88d4c798f); [CI 46216834041](https://github.com/ARDev1161/libodom/actions/runs/46216834041) in progress. Clock epoch reset is explicit, invalidates all old generations/checkpoints, no automatic live deployment; M5 health/observability and automatic outage recovery remain open.

- 2026-11-29: manual run M3.08/09 verified exact CI 46216834041 (five jobs) and docs CI 46216882482 green, M3 closed. Continued to M5.01/01a/02. [9bdab5f](https://github.com/ARDev1161/libodom/commit/9bdab5f782a3613ab475d34771d52ef54032aae2); [CI 46217081042](https://github.com/ARDev1161/libodom/actions/runs/46217081042) queued at recording. Health/evidence diagnostics are not fusion weights; no automatic trust changes or gate yet. Evidence cache latest per declared metric; history and calibrated context mapping later, unknown metrics surfaced unsupported. No mandatory quality fields.

- 2026-11-29: manual run M5.01/01a/02 exact dev CI 46217081042 and docs CI 46217143785 green. Implemented M5.03/04, corrected a missed replacement in a6a07c2 (CI 46217333346), then pushed 4dd20e4. [4dd20e4](https://github.com/ARDev1161/libodom/commit/4dd20e425981f65749b62c26b8f810d4c747ba12); [CI 46217359665](https://github.com/ARDev1161/libodom/actions/runs/46217359665) queued at recording. NIS is a fused-prior consistency statistic, not independent trust evidence. Reporting and gate opt-in; UKF diagnostic path recalculates upstream measurement moments when requested; target CPU cost unmeasured.

- 2026-11-29: manual run corrected M5.03/04 CI 46217359665 all five green, prior failed CI 46217333346 superseded; docs CI 46217408698 green. Implemented M5.05. [bc20b51](https://github.com/ARDev1161/libodom/commit/bc20b515206cb6638ce42920a7a9a81c59b9111d); [CI 46217605729](https://github.com/ARDev1161/libodom/actions/runs/46217605729) queued at recording. Adaptive policy is disabled by default; factor >=1 and capped, does not change intrinsic configured covariance. Late correction uses current scale frozen at admission and does not update policy; chronological vs arrival-order adaptation may differ. Target CPU cost unmeasured.
