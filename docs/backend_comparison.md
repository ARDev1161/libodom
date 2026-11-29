# M7.23 Common backend comparison

Evidence: [PR #3 tested head 7584488](https://github.com/ARDev1161/libodom/commit/7584488a118479238d86eacce5e00b50a75cb862), [CI 46304999046](https://github.com/ARDev1161/libodom/actions/runs/46304999046) 18/18 jobs green; GCC and Clang 83/83 tests each, MRPT EKF/IEKF 19/19 each, GTSAM 16/16, Ceres 15/15. Merged into dev as [d66c767](https://github.com/ARDev1161/libodom/commit/d66c7673231b93fd42534f353c210d3d0796c0e6). Merge-head push CI is separate.

## Method

Release build, separate executable/process per backend, x86-64 GitHub-hosted runners. Combined GCC/Clang runner reported Intel Xeon 6975P-C. Each run is 20 warmup groups and 200 measured groups at 20 Hz, constant ground-truth translation (0.4, 0.1) m/s and zero yaw, seed 1729. Independent normalized metric velocity, yaw rate, surveyed position and heading observations with known Gaussian noise. Dropout skips both velocity and gyro for 3 groups every 20 groups, while position and heading continue. The linear backend consumes reference-frame normalized measurements, while the other profiles consume body-frame velocity; physical truth coincides at zero heading, but the models are not identical. Both graph windows use 200 ms lag. IMM uses its stock illustrative motion-mode noise, not identical process noise to the other profiles. All outputs remained valid and continuous on the measured groups.

Metrics are per-process CPU milliseconds per simulated second, wall latency per group (p95/p99), peak process RSS (Linux KiB), position/velocity vector RMSE and yaw/yaw-rate RMSE, mean 3D planar pose marginal NEES. NEES is descriptive for a correlated single trajectory; no statistical consistency certification. These short runs, different runners and model choices are not an algorithm superiority or target-hardware claim.

## GCC nominal / dropout observations

Each cell is nominal / dropout, rounded from the CI logs. MRPT and graphs were separate dependency jobs, not controlled on the same host. No ranking threshold.

| Backend | Position RMSE m | Velocity RMSE m/s | Mean pose NEES | CPU ms/s | p95 group µs | p99 group µs | Peak RSS KiB |
|---|---:|---:|---:|---:|---:|---:|---:|
| mherb.ekf | .01030 / .01105 | .02694 / .02666 | 1.961 / 1.660 | .391 / .371 | 19.4 / 20.5 | 32.8 / 31.6 | 4336 / 4340 |
| mherb.ukf | .01030 / .01105 | .02694 / .02666 | 1.961 / 1.660 | .275 / .258 | 13.6 / 13.6 | 27.9 / 24.9 | 4388 / 4276 |
| mherb.sr_ekf | .01030 / .01105 | .02694 / .02666 | 1.961 / 1.660 | .252 / .236 | 12.4 / 12.4 | 26.0 / 21.0 | 4416 / 4348 |
| mherb.sr_ukf | .01030 / .01105 | .02694 / .02666 | 1.961 / 1.660 | .340 / .323 | 17.1 / 16.9 | 28.6 / 28.7 | 4396 / 4444 |
| cubature.ckf | .01030 / .01105 | .02694 / .02666 | 1.961 / 1.660 | .281 / .258 | 14.0 / 13.7 | 26.6 / 18.1 | 4352 / 4352 |
| imm.boxplus | .01015 / .01117 | .01078 / .01177 | 2.459 / 2.888 | .925 / .876 | 52.8 / 49.0 | 57.9 / 58.8 | 4348 / 4360 |
| linear.kf | .01038 / .01270 | .02854 / .03373 | 1.587 / 1.545 | .165 / .159 | 8.2 / 8.3 | 11.2 / 12.8 | 4232 / 4208 |
| mrpt.ekf | .01030 / .01105 | .02694 / .02666 | 1.961 / 1.660 | 3.907 / 3.669 | 206.5 / 205.0 | 214.6 / 208.1 | 10692 / 10800 |
| mrpt.iekf | .01030 / .01105 | .02694 / .02666 | 1.961 / 1.660 | 5.269 / 4.931 | 283.9 / 280.6 | 299.5 / 287.6 | 10680 / 10736 |
| gtsam.fixed_lag | .01030 / .01105 | .02694 / .02666 | 1.961 / 1.660 | 3.972 / 3.958 | 236.9 / 237.3 | 254.0 / 257.5 | 10500 / 10384 |
| ceres.fixed_lag | .01030 / .01105 | .02694 / .02666 | 1.961 / 1.660 | 76.803 / 72.563 | 4110 / 4136 | 4156 / 4231 | 6732 / 6780 |

Clang produced equivalent reported accuracy for seven combined modules, with nominal CPU values .425, .325, .285, .403, .326, 1.001 and .181 ms/s in the first seven rows. Raw yaw/yaw-rate RMSE and wall times remain in [CI logs](https://github.com/ARDev1161/libodom/actions/runs/46304999046).

## Interpretation and limitations

The default EKF stays lightweight, and the graph options offer native retained-key relative updates rather than merely lower error in this straight-line test. Ceres' dense transactional rebuild is much heavier here than the incremental GTSAM window; do not select it by default. IMM reduced velocity RMSE with different motion noise; this is not a controlled claim of superiority. Linear KF has a different semantic layout and does not accept arbitrary body-frame sensors. Existing fault/heterogeneous replay and independent build jobs remain required.

No RK3588/BeerBot measurement, real-time guarantee, long-duration resource trend, calibrated process noise, large-delay benchmark, or performance certification. M7.23 passes the synthetic comparison acceptance; M7.20 remains explicitly blocked on spatial/inertial compatibility and is not silently completed.
