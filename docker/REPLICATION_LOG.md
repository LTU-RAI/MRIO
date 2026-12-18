---
venue: ICRA
year: 2026
repo: LTU-RAI__MRIO
url: https://github.com/LTU-RAI/MRIO
commit: bc5614d
paper: How IMU Drift Influences Multi-Radar Inertial Odometry for Ground Robots in Subterranean Terrains
languages: Python
ros: ROS 2 Humble
upstream_docker: none
replication_files: Dockerfile, .dockerignore, docker/entrypoint.sh, docker/run_demo.sh, docker/demo.launch.py, docker/sim_radar_imu.py
base_image: ros:humble-ros-base
gpu_required: "no"
data: synthetic
demo: unmodified upstream nodes (merge, Doppler ego-velocity, EKF stage 1, EKF stage 2, mapping) + upstream Pioneer static TFs fed in real time by a synthetic 6-radar Doppler + biased-IMU stream on a 32 m loop; scored against ground truth, run with and without stage 1
run_command: docker build -t osrr/ltu-rai__mrio:demo . && docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e ROS_DOMAIN_ID=84 osrr/ltu-rai__mrio:demo
result: partial
result_detail: "full pipeline runs headless on synthetic data: 32.4 m loop, final error 0.017 m (0.05 %), ATE 0.096 m, map 67k pts; stage 1 removes the 0.06 m/s^2 accel bias (mean err -0.001); MRIO vs stage-2-only difference within run-to-run noise; no dataset released, paper results not checked"
fixes: none to upstream code; Dockerfile with ROS 2 Humble + python3-sklearn + tf-transformations + example_interfaces; nodes launched from mrio/mrio/ (needed for `from ekf import EKF`); synthetic radar/IMU simulator and evaluator written since no data is released
image_size: 1.11 GB
build_minutes: 1
work_minutes: 30
date: "2026-12-18"
---

## Summary

MRIO is a pure-Python ROS 2 radar–inertial odometry: six TI mmWave radar point clouds are merged in
`base_link`, ego velocity is estimated by least squares on the Doppler velocities, a 1-state EKF
(stage 1) fuses IMU forward acceleration with radar velocity and differentiates the fused velocity
into a bias-compensated acceleration, and a 4-state EKF (stage 2: p_x, p_y, v_x, yaw) uses that
acceleration plus gyro z, radar v_x and AHRS yaw. The repository ships no dataset or rosbag, so a
synthetic sensor stream was written. All five upstream nodes and the upstream static TF launch run
unchanged in a ROS 2 Humble container and produce odometry, TF and a map. On a 32 m synthetic
loop with a 0.08 m/s² accelerometer bias, MRIO ends 1.7 cm from the true pose (0.05 % of distance)
while IMU-only dead reckoning drifts 18.5 m; stage 1 removes the accelerometer bias as claimed.
The paper's real-world results (Pioneer runs in a mine) cannot be checked → `partial`.

## Repository

- `mrio/` ament_python package (config, launch; nodes in `mrio/mrio/*.py`, no console entry points),
  `rio_msgs/` (one message). Launcher is a tmuxinator file running `python3 <node>.py --ros-args
  --params-file ../config/default.yaml` from `mrio/mrio/`.
- Deps from README: `python3-sklearn`, `ros-<distro>-tf-transformations`; also `sensor_msgs_py`,
  `example_interfaces`, `tf2_ros`. No ROS distro stated; Humble works (`read_points_numpy` present).
- No data, no tests besides the ament lint templates.

## Steps

1. Read README and all six node files. Data source: none in repo/README (only YouTube videos).
2. Wrote `Dockerfile` (`ros:humble-ros-base`, apt deps above, `colcon build --parallel-workers 3`,
   `MAKEFLAGS=-j3`, non-root `USER mrio`). Build OK first try in ~1 min (`rio_msgs` 2.8 s, `mrio` 0.5 s).
   All containers run with `--cpus=3 -e NVIDIA_VISIBLE_DEVICES=void` (host GPU unavailable; CPU-only is all MRIO needs).
3. `docker/demo.launch.py`: includes upstream `static_tf_launch.py`, starts the five nodes exactly as
   the tmuxinator file does (cwd `mrio/mrio`, `--params-file share/mrio/config/default.yaml`), plus
   `docker/sim_radar_imu.py`, whose exit shuts the launch down.
4. `docker/sim_radar_imu.py`: reads the radar/IMU extrinsics from the upstream TFs; drives a ~57 s
   rectangular loop (0.6 m/s, four 90° turns) through 9000 random static scatterers; per radar 10 Hz
   clouds limited to ±60° az / ±45° el FOV, 60 % detection probability, ≤40 points, Doppler
   `-u·v_radar` (incl. lever arm) + 0.03 m/s noise + 2 % outliers; IMU 100 Hz in `vectornav` frame with
   accel bias 0.08 m/s² + random walk, gyro bias, AHRS yaw drift 0.5°/min. The robot starts moving
   only after pose, ego velocity and stage-1 outputs are seen. Evaluator records MRIO pose/twist,
   ego velocity, stage-1 acceleration and map, then reports ATE, final error, velocity/acc errors and an
   IMU-only dead-reckoning baseline; JSON/CSV go to `$MRIO_DEMO_OUT` or a `tempfile` dir.
5. `docker/run_demo.sh`: runs the launch with `stage1:=true` then `stage1:=false` and prints a table +
   `[demo] RESULT: PASS|FAIL` (full-MRIO run: all stages publish, map non-empty, final drift < 5 %).
6. First run passed. Added env overrides `MRIO_SIM_ACC_BIAS`, `MRIO_SIM_DOPPLER_SIGMA` and ran a
   harsher case (bias 0.3, σ 0.15) and the default case again on the final image.

Observations on upstream code (no change made):
- `default.yaml` sets `odometryFrame` and `egoVelocityWithCovTopic`, but the nodes declare
  `odomFrame` and `egoVelocityWithCovarianceTopic`; the YAML values are silently ignored (defaults match).
- `estimate_ego_velocity_from_doppler.py`: `ransacedPCLTopic = self.useRANSAC = ...` overwrites the
  bool with the topic string (still truthy, harmless).
- On Humble every node prints `RCLError: failed to shutdown: rcl_shutdown already called` at launch
  shutdown (`rclpy.shutdown()` after SIGINT already shut the context down) — cosmetic.

## Result

Final image, default parameters (`run_final.log`):

```
[demo] ==== summary (synthetic loop, accel bias 0.08 m/s^2, Doppler sigma 0.03 m/s) ====
[demo] metric                             MRIO    stage2 only
[demo] final_err_m                      0.0170         0.0409
[demo] final_drift_pct                  0.0525         0.1263
[demo] ate_rmse_m                       0.0964         0.1417
[demo] yaw_rmse_deg                     0.5235         0.5281
[demo] stage2_vx_rmse                   0.0301         0.0170
[demo] egovel_vx_rmse                   0.0169         0.0164
[demo] imu_raw_acc_x_mean_err           0.0615         0.0614
[demo] stage1_acc_x_mean_err           -0.0010              -
[demo] imu_only_final_err_m            18.4970        18.5028
[demo] map_points                        67121          66916
[demo] RESULT: PASS
```
(full run: 6267 pose msgs, 569 ego-velocity msgs, 5698 stage-1 msgs, 610 merged clouds, 21 maps, distance 32.4 m)

Other runs: first default run MRIO final 0.11 m / ATE 0.146 m vs stage-2-only 0.011 m / 0.087 m;
harsh run (bias 0.3 m/s², σ 0.15 m/s) MRIO final 0.061 m / ATE 0.150 m vs stage-2-only 0.090 m /
0.199 m, stage-1 acc mean error -0.0007 vs raw 0.287 m/s², IMU-only drift 92 m.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/LTU-RAI__MRIO.git
cd LTU-RAI__MRIO
docker build -t osrr/ltu-rai__mrio:demo .
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e ROS_DOMAIN_ID=84 osrr/ltu-rai__mrio:demo
# harsher IMU drift / noisier Doppler; keep outputs:
docker run --rm -e MRIO_SIM_ACC_BIAS=0.3 -e MRIO_SIM_DOPPLER_SIGMA=0.15 \
    -e MRIO_DEMO_OUT=/out -v "$PWD/out:/out" osrr/ltu-rai__mrio:demo
```
Takes ~2.5 min (two real-time 57 s drives). With real data, play a bag with
`/ti_mmwave_[0-5]/radar_scan_pcl` and `/vectornav/imu` and start the nodes as in `mrio/launch/mrio_launch.yml`.

## Limitations / notes

- No dataset is released, so the paper's experiments (Pioneer in subterranean tunnels, Pixhawk vs
  VectorNav IMU, smoke) and numbers were not reproduced; only the full pipeline mechanics on synthetic data.
- Stage 1 demonstrably removes the accelerometer bias (mean acc error 0.06 → 0.001 m/s²), but the
  end-to-end MRIO vs stage-2-only difference on this synthetic data is within run-to-run variation
  (the nodes run in real time, so results vary between runs); with the accurate 10 Hz radar ego-velocity
  stage 2 alone already corrects the bias. Stage-2 v_x RMSE is higher with stage 1 (lag of the
  differentiated + moving-averaged acceleration). This is a property of the stand-in data, not a test of the paper's claim.
- Planar simulation only (no slopes, so no gravity leakage into acc_x, which the paper names as a drift source).
- CPU only; the method needs no GPU.

## Reviewer note (2026-12-18)

Checked:
- The repo ships only figures and a GIF, with no dataset or bag.
- run_final.log reports final drift 0.0525 % and ATE 0.096 m with full MRIO, against 0.126 % and 0.142 m with stage 1 off. Stage 1 cuts the mean accelerometer-bias error from 0.0615 to -0.0010, and the map has 67,121 points. It ends in `[demo] RESULT: PASS`.
- `default.yaml:9/14` sets `odometryFrame` and `egoVelocityWithCovTopic`, but the nodes declare `odomFrame` (mapping.py:21) and `egoVelocityWithCovarianceTopic` (estimate_ego_velocity_from_doppler.py:22).
- `estimate_ego_velocity_from_doppler.py:42` has the `ransacedPCLTopic = self.useRANSAC = ...` chained assignment.
- Only untracked files were added to the repo.

The result stays partial: the input is synthetic (the agent's own six-radar plus IMU simulator), and the paper's tunnel results were not compared. Our runs do not show a consistent advantage of stage 1 over stage 2 alone, and the sign flips between runs.
