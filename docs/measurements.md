# Measurement contract
Units SI, right-handed axes x forward y left z up, quaternion orientation (x,y,z,w), pose T_parent_child maps child coordinates into parent. Covariance tangent convention explicitly declared: translation then rotation, expressed in named reference frame. Internally normalize angles and quaternions; reject nonfinite or invalid covariance, unsupported axes and unknown units. Do not encode absent components as zero measurements.
Each observation has source ID, model ID, timestamp in a declared common clock domain, optional interval start, sensor/reference frames, sequence/reset epoch, payload, covariance, quality and provenance. Time offset per source, apply once. Transform lookup at acquisition time, not arrival. Duplicate identity (source, epoch, sequence) rejected; backward clock reset explicit. Time history bounded, delayed measurement replay or fixed-lag when supported, otherwise explicit reject.
## Models
| Model | Examples | Observation |
|---|---|---|
| body velocity / twist | wheels, flow, radar | selected linear/angular axes |
| angular rate | IMU | gyro vector |
| specific force | IMU | gravity-aware accelerometer |
| relative pose | VIO, lidar odometry | transform between two timestamps |
| absolute pose | SLAM, AMCL, mapped ArUco | pose with covariance and reference |
| position | GPS, UWB solver | position |
| range / bearing | radio/vision/acoustic | anchor ID and scalar/vector |
| pose hypotheses | Wi-Fi/BLE, relocalizer | weighted distribution, not forced into Gaussian |
For rigid mounts v_sensor = v_base + omega cross r; acceleration includes alpha cross r and omega cross (omega cross r). Rotate into sensor coordinates and propagate uncertainty with appropriate Jacobian. For moving mounts also include relative motion terms; unsupported dynamics reject. Two offset flow sensors may jointly observe yaw rate, subject to geometry/rank. Raw flow pixels need upstream scale/depth and rotation compensation or a dedicated model. Absolute sensor pose converted to base using extrinsics, relative pose via endpoint transforms. Measurement covariance represents observation noise, not estimator posterior; avoid treating upstream correlated fused poses as independent.

## Current planar wire contract (M0.03 baseline)
Current IDs are wheel_twist (sensor-frame vx, wz), wheel_planar_twist (sensor-frame vx, vy, wz), gyro_z (sensor z angular velocity), gyro_xyz (three sensor angular components), flow_xy (metric sensor x/y velocity), and ahrs_yaw (sensor heading in the aligned local reference). These describe physical quantities, not hardware restrictions. Angular values are rad or rad/s; velocity is m/s. Raw RPM, flow pixels, quaternions and interval poses are not supported by these models. Do not fill missing axes with zero. Current payload and covariance dimensions coincide (1–3 for default filters); future model descriptors separate payload dimension from residual/tangent dimension before quaternion/pose support. Current TF input is checked for finite unit quaternion, not arbitrary quaternion normalization. See [baseline audit](baseline_audit.md).

Model-specific uncertainty may depend on time, geometry, quality and context (e.g. floor-camera height). Optional source-local beliefs include timestamp, observed subspace, frame and lineage; partial observations remain partial. See [probabilistic fusion](probabilistic_fusion.md).

Optional quality evidence and auxiliary context are distinct from motion observations; see [sensor producer contract](sensor_producer_contract.md) for typed metrics, sample identity and freshness. Typed raw numeric samples may pass through optional stock processors; no raw hardware or heavy perception processing in core.
