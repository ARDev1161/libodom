# MRPT particle backend review (M8.02)

Decision: GO for optional adapter; existing exact MRPT Bayes 3.6.2 dependency, pinned to [2fddfe438c0de9b83229a51d3474ca3af070041c](https://github.com/MRPT/mrpt/tree/2fddfe438c0de9b83229a51d3474ca3af070041c). BSD-3-Clause, preserve upstream and transitive notices. No additional library closure beyond the already tested Gaussian adapters. No MRPT poses, maps, observations, ROS or GUI module needed.

## Upstream implementation boundary

Inspected `modules/mrpt_bayes/include/mrpt/bayes/CParticleFilter.h`, `CParticleFilterCapable.h`, `CParticleFilterData.h`, `CProbabilityParticle.h`, and implementation in `modules/mrpt_bayes/src/CParticleFilter.cpp` and `CParticleFilterCapable.cpp`. Standard proposal `executeOn` calls the derived motion/likelihood callback, normalizes log weights, evaluates normalized ESS and resamples below BETA; systematic resampling resets weights. The adapter supplies only model-specific SE(2) composition, covariance sampling, and observation log likelihood. Fixed particle budget <=4096, no KLD/adaptive particle count. No reimplemented filter recursion. Full posterior output is bounded and never silently truncated.

`modules/mrpt_random/src/RandomGenerator.cpp` provides thread-local random state. Save and restore that state with scoped ownership; copy the estimator-specific RNG into a transactional candidate. Seeded replay is deterministic for the tested build, not promised bitwise across different toolchains. No mandatory IMU. Independent optional target OFF by default; exact installed dependency version required.

## Observation and time contract

Explicit caller-provided prior particles, exact current timestamp and epoch, relative interval motion with conditional full additive x/y/yaw covariance in start base coordinates. No deriving increment uncertainty by differencing marginal covariances. Range uses surveyed anchor and known sensor mount, including height. Landmark pose in sensor coordinates, full covariance and bounded mutually exclusive association alternatives (weighted likelihood sum, not multiple votes). Correct once per distinct evidence item; callers must establish conditional independence, including motion/observation cross-correlation. Bounded per-stream sequence ledger only detects reused or nonmonotonic identities. All candidate updates transactional, all-zero posterior rejected. No delayed replay, automatic global selection, local correction or robot motion command.

CI adds isolated particle-only profile using the existing pinned cache. Footprint and ambiguity/recovery stress comparison pending M8.09; no target hardware claim.
