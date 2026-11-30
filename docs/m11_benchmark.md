# M11 — Gazebo odometry benchmark

Owner decision 2026-11-30: four robots, each on every selected world, vary available sensors for each pair, collect statistical results, automate in GitHub-hosted headless CI where feasible. CM3588 available if necessary. No real robot operation or autonomous release. Separate benchmark repository preferred; do not add Gazebo dependency to core or production ROS wrapper. Initial isolated feasibility branch in odom_ros2 is disposable, not merged.

## Platform and model selection

Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic, ros_gz bridge. Pin packages, upstream source SHAs, world and robot assets, solver options, physics step, sensor noise seeds and producer versions. Record license attribution. Use [ROBOTIS simulations](https://github.com/ROBOTIS-GIT/turtlebot3_simulations/tree/jazzy), [Clearpath simulator](https://github.com/clearpathrobotics/clearpath_simulator/tree/jazzy), [PX4 Gazebo SITL](https://docs.px4.io/main/en/sim_gazebo_gz/). Verify actual package availability, model behavior and sensors; additions below are planned configurations, not stock promises.

| Robot | Drive | Planned source groups |
|---|---|---|
| TurtleBot3 Waffle Pi | differential | named wheel encoders, IMU gyro, 2D RF2O; RGB-derived metric visual motion optional only after actual producer verified |
| Jackal J100 | skid-steer | encoders, IMU A/B independently modeled, RF2O, GNSS; optional 3D lidar/vision producer |
| Ridgeback R100 | mecanum | wheel planar twist, IMU, RF2O A/B with distinct extrinsics, downward metric optical flow; optional independent RGB-D/VIO/ArUco/UWB |
| Holybro X500 | 6DoF quadrotor | core IMU, GNSS/reference position, metric visual twist/pose, downward flow with height scale; separate compatible C++ spatial/inertial replay harness; PX4 estimator used for control only, not odometry ground truth or independent evidence |

No fictitious measurement from camera or lidar: real algorithm or explicit separately labeled synthetic normalized fixture only. GNSS, ArUco, UWB are global/context measurements where appropriate. If VIO shares IMU, record evidence lineage and disable or group correlated sources, no independent double count. PX4 controller receives its normal inputs even when the benchmark estimator is ablated. Use actual simulated joint states (not world pose or cmd_vel) for wheel producer.

## Common worlds

Four common SDF maps; every robot tested in every map (16 cells). Adapt existing assets and create shared accessible geometry; same map for all robots, different safe routes depending on kinematics and dimensions. Do not silently exclude X500 indoor or Ridgeback outdoor; wide aisle/door and ceiling clearance, traversable hard-surface outdoor lane and optional uneven section. GNSS indoor outage is intentional. Declare additional unsuitable maneuvers as not applicable, not skipped world.

| World | Geometry | Purpose |
|---|---|---|
| calibration_arena | flat 12x12m, asymmetric obstacles, textured and blank floor, markers | repeatable motion, stationary bias, sensor extrinsics |
| warehouse | wide corridors, repetitive shelves, open aisle, crossing obstacle | RF2O degeneracy, dynamic occlusion |
| office | large rooms, wide connecting doors, furniture, changing lighting | real indoor ambiguity, camera feature scarcity |
| outdoor_course | hard-surface lane, gentle ramp, open sky, friction patches, obstacles | GNSS, skid slip, terrain/pitch/roll; ground robot routes feasible |

Candidate warehouse/office assets from Clearpath; custom arena/outdoor and shared clearance modifications to be verified. Map ground truth is for evaluator only; avoid using world geometry or truth as estimator input unless explicitly a separately named map-based experiment.

## Design of experiments

For every cell, run one nominal all-source recording per trajectory and seed; use fixed command sequence/controller isolated from tested estimate. Same time-stamped measured sensor data and ground truth reused for all compatible estimators and masks. Separate live closed-loop navigation experiment later; sensor ablation must not change the motion stimulus or controller's input. For actual physical slip/occlusion/noise geometry variants, re-simulate and save a distinct dataset. Mask at source boundary before fusion, remove all derived products of a disabled physical source if testing physical failure; differentiate disable-before-start, transport dropout, live disable/reset and re-enable. No rewriting past truth. Report intended versus actual available sources and input counts.

Per cell: all, leave-one-out for every individual source instance (incl both IMUs/lidars), each source alone, cumulative removal in forward/reverse order, none (fail-safe), and all compatible nonempty subsets for exhaustive runs. Dynamic failure order fixed or randomized with recorded seed; restore each individually and test combined outages. For n independent source groups, exhaustive 2^n masks includes empty; compatibility matrix filters unsupported backend/source combinations with explicit reason, never treats unsupported as PASS. All mask configurations are paired on identical recordings; retain invalid periods in statistics. Core inertial profile requires IMU and must reject/stop on its loss; no forced valid estimate. Partial observability is expected for some single sources. Distinguish source missing vs invalid vs low trust.

Trajectories: stationary, straight/reverse, stop-start, square, figure eight, arc, rotation (where possible), lateral/diagonal (Ridgeback/X500), height/roll/pitch (X500), ramp (ground). Use 60–120 simulated seconds initially, fixed initialization and initial reference alignment only. Fault scenarios: one-by-one source dropout and recovery, paired outage, physical wheel slip/friction, calibration/scale and bias drift, timestamp delay/reorder, duplicate and correlated evidence, reset/generation, TF unavailable, poor camera texture/occlusion, LiDAR degeneracy/dynamics, GNSS outlier/outage. Keep fault-free vs corrupted replay paired and faults timestamped.

## Reporting

Per run: robot, world, scenario, seed, mask, backend/profile, version, calibration ID, actual topic rates/time span, dataset hash, validity intervals, rejected reasons, NIS/NEES where defined with correct covariance chart/dof, ATE RMSE and RPE (translation and rotation, fixed time/distance horizons), endpoint drift, velocity RMSE, time to invalidate/recover, accepted/rejected observations, trust history, covariance coverage, wall and CPU time, peak RSS, p50/p95/p99 processing latency. SE(2) only compare planar axes, X500 use SE(3); fixed origin alignment rather than post-hoc fit hiding drift. No truth-driven covariance tuning on test seeds; train/calibrate on separate seeds then freeze. Compare absolute performance and paired difference from same all-sensors run. Report median, IQR/p95, mean/std and paired bootstrap CI with adequate repetitions; use at least 5 seeds pilot, 10–20 full run when feasible. Report false-valid, missing/invalid coverage separately; cannot improve RMSE merely by dropping hard samples. No arbitrary predeclared production accuracy threshold without pilot; hard invariants: no false full validity with unobservable axes, stale output as fresh, NaN, fabricated motion, duplicate evidence, competing TF, ground-truth leak, uncontrolled gap. Relative-only may report invalid even with usable factors, as current contract. Capture graph historical endpoint rejection rates.

## CI staging

GitHub-hosted Ubuntu 24.04 public repository standard 4 vCPU/16GB, no guaranteed GPU. See [GitHub runners](https://docs.github.com/en/actions/reference/runners/github-hosted-runners), [Gazebo headless](https://gazebosim.org/api/sim/8/headless_rendering.html), [setup-gazebo](https://github.com/gazebo-tooling/setup-gazebo), [matrix limits](https://docs.github.com/en/actions/reference/limits). Standard job max 6 h, matrix 256 jobs. Use vendor ROS packages and Mesa software rendering, gz sim -s -r --headless-rendering; fallback Xvfb+software if needed, report actual mode. First verify actual clock, lidar, camera and IMU messages, not just binary installed. Probe [run 46421766254](https://github.com/ARDev1161/odom_ros2/actions/runs/46421766254) currently pending. Then actual robot spawn/move and topic rates for all four. Measure real-time factor (sim seconds/wall seconds), memory and disk. No assumed speed.

PR smoke: 4 robots × 4 maps, 1 seed, short representative route, all/leave-one-out/none replay; initially smaller bring-up shards until all work. Full workflow_dispatch (optionally schedule only on explicit owner request): 16 robot-world shards × 5–20 seeds and trajectories, stream recordings once, offline mask/backend replays parallel in bounded shards, all applicable masks. Avoid 2^n fresh simulations and matrix overflow, use reusable workflow with manifest-generated jobs; cap max-parallel and artifact sizes, upload summaries/logs plus failed bags, retain or externally archive complete recordings as permitted. GitHub-hosted first; if render too slow try desktop GPU or CM3588 self-hosted only after checking arm packages/drivers. CM3588 target CPU benchmark runs replay only, separately from Gazebo; same data, record affinity and concurrent SLAM load per M12. Do not create scheduled automation now.

## Implementation boundaries

M11 is simulation and analysis, not live deployment. M10 spatial modules are C++ API only. X500 requires an actual 6DoF normalization/replay adapter with IMU interval semantics, no planar ROS wrapper masquerade. Missing external flow/VIO/UWB/ArUco producers are development items to verify, not measured sensors. New permanent repo owner approval pending. M11 final acceptance owner review, M12 still manual.

## Implementation staging update

Owner approved separate public odom_benchmark on 2026-11-30. Connector lacks repository creation and repo GET is 404; stage portable files under odom_ros2 experiment/m11-gazebo-headless only, never merge into production dev. Initial headless CI 46421766254 failed apt HTTP Ubuntu mirror connections before Gazebo, not rendering. HTTPS strict retry a835439 CI 46423159316: matrix tests 5/5, 80 recordings / 1200 evaluations planned. e18a28f CI 46423316893: 12/12 (matrix + fixed-frame SE2/SE3 evaluator and validity/missing accounting). c2da0432008004dfabf6326466d1648c55ff55f7 [CI 46423511792](https://github.com/ARDev1161/odom_ros2/actions/runs/46423511792): four generated SDF common worlds, structural checks green, sensor probe pending. No actual robot spawn, source availability, route, physical slip or estimator end-to-end acceptance yet.

Files: [experiment branch](https://github.com/ARDev1161/odom_ros2/tree/experiment/m11-gazebo-headless/experiments/m11). Current manifest is prospective, not detected sensor availability; separate planned producers excluded from masks. Evaluator counts missing output on truth grid, no post-hoc alignment; RPE, NIS/NEES, latency, paired statistics and real bag conversion pending. Four generated simple worlds replace asset downloads for first bring-up; final routes and map features remain subject to real Gazebo verification.

## Permanent repository and first moving recorder

Owner created public [odom_benchmark](https://github.com/ARDev1161/odom_benchmark). Staging c2da043 transferred to dev-target [PR #1](https://github.com/ARDev1161/odom_benchmark/pull/1), bootstrap 7757287, latest 020cd77c821f7440514c787c2e1482c1fa87779c adds actual pinned Waffle Pi world composition and ROS bag sensor recorder with separate evaluator-only truth, seed 0 and fixed open-loop command. [CI 46426009434](https://github.com/ARDev1161/odom_benchmark/actions/runs/46426009434) initiated; earlier new-repo matrix job 46425671375 green. Prior container retries HTTP and HTTPS failed Ubuntu mirror access before Gazebo; native runner with ros-tooling/setup-ros now under test. Official ROBOTIS simulation asset pinned 45633014a14e8f438495b532a723e4ad45cbbd31, first actual moving record on calibration_arena pending. No real recording or full model bring-up yet. Main unchanged.
