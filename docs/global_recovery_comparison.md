# M8 global ambiguity and recovery comparison

Verified merged commit [f15711e](https://github.com/ARDev1161/libodom/commit/f15711e5328dc369c3527343392e9fdf4260ba0e), [CI 46311908158](https://github.com/ARDev1161/libodom/actions/runs/46311908158): 20/20 jobs. Isolated MRPT PARTICLES and MIXTURE each 15/15 tests, including common recovery and contract checks.

Common scenario: two equally plausible rooms 10 m apart, 2 s of relative translation (20 steps), ambiguous absolute observation at 0.5 s, 14 steps without global observations and discriminating observation at 2 s. Same isotropic XY/yaw observation likelihood approximation, exact timestamps and duplicate rejection. Particle profile starts with 512 samples, 16 fixed random seeds. Mixture starts with two analytic Gaussian components and uses deterministic mean observations; its 16 repetitions are not independent noisy trials.

| Metric | Particle | Gaussian mixture |
|---|---:|---:|
| Left-mode mass after ambiguous observation | 0.499516 | 0.5 |
| Left-mode mass after dropout | 0.499516 | 0.5 |
| Final correct-room mass | 1 (rounded) | 1 (rounded) |
| Mean absolute X error (m) | 0.00829361 | 8.88178e-16 |
| Worst absolute X error (m) | 0.0253124 | 8.88178e-16 |
| Mean replay wall time (ms) | 0.985593 | 0.0270097 |
| Max hypotheses | 512 | 4 |
| Process peak RSS (KiB) | 8168 | 10884 |

A single incorrectly initialized Gaussian baseline ends with mean error 7.80859 m and left mass 1.59632e-228. No claim of recovery outside represented support. The near-machine-epsilon mixture error is a symmetric, noiseless-mean fixture result, not real accuracy. Particle and mixture jobs ran on different shared x86-64 runners. Runtime depends on particle/component count, model/observation choices and dependency footprint. The Gaussian mixture has a hard component budget and no automatic pruning/merging; only direct calibrated Gaussian pose likelihoods. Particle supports range, landmark and radio likelihoods and explicit confidence-gated map alignment. Not an apples-to-apples broad capability or hardware performance ranking.

M8 acceptance covers bounded representations and tested common recovery, not general kidnapping recovery, calibrated real-sensor likelihood, arbitrary correlated evidence, complete SE(3) or production robot validation.
