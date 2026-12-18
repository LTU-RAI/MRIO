#!/usr/bin/env python3
"""Synthetic 6-radar + IMU stream for MRIO and an evaluator of its output (replication helper).

A Pioneer-like ground robot drives a closed loop (~30 m, 0.6 m/s) through a cloud of static
scatterers (a stand-in for tunnel walls / floor / ceiling). The node publishes, in real time:

* ``/ti_mmwave_<i>/radar_scan_pcl`` (10 Hz each): sparse, flickering FMCW detections in each radar
  frame (frames/poses taken from the upstream static_tf_launch.py via TF), with fields x, y, z and
  ``velocity`` = radial Doppler velocity of the static point as seen by the moving radar
  (incl. lever-arm term), Gaussian noise and a few outliers.
* ``/vectornav/imu`` (100 Hz) in the ``vectornav`` frame: specific force with a constant
  forward accelerometer bias plus a random walk (the "IMU drift" the paper studies), gyro with
  bias, and an AHRS orientation whose yaw drifts slowly.

It subscribes to the MRIO outputs (ego velocity, stage-1 acceleration, stage-2 pose/twist, map)
and compares them with the ground truth. Metrics are printed, written as JSON/CSV to
$MRIO_DEMO_OUT (or a fresh temporary directory), and the process exits when the loop is done.
"""

import argparse
import csv
import json
import math
import os
import sys
import tempfile
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, TwistStamped, TwistWithCovarianceStamped
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu, PointCloud2, PointField
from std_msgs.msg import Header
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener
from tf_transformations import euler_from_quaternion, quaternion_matrix, quaternion_multiply, \
    quaternion_from_euler
from example_interfaces.msg import Float64

RADAR_FRAMES = [f"ti_mmwave_{i}" for i in range(6)]
IMU_FRAME = "vectornav"
BASE = "base_link"
G = 9.81
DT_GT = 0.001          # ground-truth integration step [s]
ACC_BIAS_X = float(os.environ.get("MRIO_SIM_ACC_BIAS", "0.08"))  # forward accel bias [m/s^2]
ACC_BIAS_RW = 0.004    # accelerometer bias random walk [m/s^2/sqrt(s)]
GYRO_BIAS_Z = 0.002    # [rad/s]
AHRS_YAW_DRIFT = math.radians(0.5) / 60.0   # AHRS yaw drift [rad/s]
DOPPLER_SIGMA = float(os.environ.get("MRIO_SIM_DOPPLER_SIGMA", "0.03"))  # [m/s]
OUTLIER_RATE = 0.02
DETECT_PROB = 0.6      # flickering detections
MAX_PTS_PER_RADAR = 40
FOV_AZ = math.radians(60)
FOV_EL = math.radians(45)


def build_trajectory():
    """Piecewise (duration, forward accel, yaw rate) commands -> ground truth at 1 kHz."""
    v_max = 0.6
    turn = (math.pi / 2) / 4.0
    segments = [(2.0, v_max / 2.0, 0.0), (12.0, 0.0, 0.0), (4.0, 0.0, turn), (6.0, 0.0, 0.0),
                (4.0, 0.0, turn), (12.0, 0.0, 0.0), (4.0, 0.0, turn), (6.0, 0.0, 0.0),
                (4.0, 0.0, turn), (2.0, -v_max / 2.0, 0.0), (1.0, 0.0, 0.0)]
    acc, omega = [], []
    for duration, a, w in segments:
        n = int(round(duration / DT_GT))
        acc += [a] * n
        omega += [w] * n
    acc, omega = np.array(acc), np.array(omega)
    n = len(acc)
    v = np.zeros(n)
    yaw = np.zeros(n)
    x = np.zeros(n)
    y = np.zeros(n)
    for k in range(1, n):
        v[k] = max(0.0, v[k - 1] + acc[k - 1] * DT_GT)
        yaw[k] = yaw[k - 1] + omega[k - 1] * DT_GT
        x[k] = x[k - 1] + v[k - 1] * math.cos(yaw[k - 1]) * DT_GT
        y[k] = y[k - 1] + v[k - 1] * math.sin(yaw[k - 1]) * DT_GT
    return {"t": np.arange(n) * DT_GT, "acc": acc, "omega": omega, "v": v, "yaw": yaw,
            "x": x, "y": y}


def make_scatterers(traj, rng, n_points=9000):
    lo = np.array([traj["x"].min() - 4.0, traj["y"].min() - 4.0, -0.3])
    hi = np.array([traj["x"].max() + 4.0, traj["y"].max() + 4.0, 3.0])
    return rng.uniform(lo, hi, size=(n_points, 3)).astype(np.float64)


def rot_z(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


class SimAndEval(Node):
    def __init__(self, stage1, out_dir):
        super().__init__("mrio_demo_sim")
        self.stage1 = stage1
        self.out_dir = out_dir
        self.rng = np.random.default_rng(42)
        self.traj = build_trajectory()
        self.duration = self.traj["t"][-1]
        self.world = make_scatterers(self.traj, self.rng)
        self.log = self.get_logger()

        # Sensor extrinsics from the upstream static TF launch file
        buf = Buffer()
        self._tfl = TransformListener(buf, self)
        self.radars = []
        for frame in RADAR_FRAMES + [IMU_FRAME]:
            fut = buf.wait_for_transform_async(BASE, frame, rclpy.time.Time())
            rclpy.spin_until_future_complete(self, fut)
            tf = buf.lookup_transform(BASE, frame, rclpy.time.Time())
            t = tf.transform.translation
            q = tf.transform.rotation
            quat = np.array([q.x, q.y, q.z, q.w])
            rot = quaternion_matrix(quat)[0:3, 0:3]
            if frame == IMU_FRAME:
                self.r_bi, self.q_bi = rot, quat
            else:
                self.radars.append((frame, rot, np.array([t.x, t.y, t.z])))
        self.log.info(f"Got TFs for {len(self.radars)} radars and the IMU")

        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, depth=10)
        self.radar_pubs = [self.create_publisher(PointCloud2, f"/{f}/radar_scan_pcl", qos)
                           for f, _, _ in self.radars]
        self.imu_pub = self.create_publisher(Imu, "/vectornav/imu", qos)
        self.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                       for i, n in enumerate(("x", "y", "z", "velocity"))]

        self.create_subscription(PoseStamped, "/rio/odometry/pose", self.on_pose, 50)
        self.create_subscription(TwistStamped, "/rio/odometry/twist", self.on_twist, 50)
        self.create_subscription(TwistWithCovarianceStamped, "/rio/ego_velocity_with_cov",
                                 self.on_egovel, 50)
        self.create_subscription(Float64, "/rio/stage1/acc_x", self.on_stage1, 50)
        self.create_subscription(PointCloud2, "/rio/mapping/map", self.on_map, 5)
        self.create_subscription(PointCloud2, "/rio/merged_pcl", self.on_merged, 10)

        self.t0 = None            # wall time at which the robot starts moving
        self.ready_since = None
        self.seen = {"pose": 0, "egovel": 0, "stage1": 0, "merged": 0, "map": 0}
        self.acc_bias = ACC_BIAS_X
        self.last_imu_wall = None
        self.dr = {"v": 0.0, "x": 0.0, "y": 0.0}   # IMU-only dead reckoning (baseline)
        self.rows = {"pose": [], "egovel": [], "stage1": [], "imu": []}
        self.map_points = 0
        self.done = False
        self.ok = None

        self.create_timer(0.01, self.publish_imu)
        for i in range(len(self.radars)):
            self.create_timer(0.1, lambda i=i: self.publish_radar(i))

    # ---------------------------------------------------------------- ground truth
    def sim_time(self):
        if self.t0 is None:
            return 0.0
        return min(time.monotonic() - self.t0, self.duration)

    def gt(self, t):
        k = min(int(t / DT_GT), len(self.traj["t"]) - 1)
        return {key: self.traj[key][k] for key in ("acc", "omega", "v", "yaw", "x", "y")}

    # ---------------------------------------------------------------- sensors
    def publish_imu(self):
        now_wall = time.monotonic()
        self.update_start_state()
        t = self.sim_time()
        s = self.gt(t)
        dt = 0.01 if self.last_imu_wall is None else now_wall - self.last_imu_wall
        self.last_imu_wall = now_wall
        self.acc_bias += ACC_BIAS_RW * math.sqrt(max(dt, 0.0)) * self.rng.standard_normal()
        f_body = np.array([s["acc"] + self.acc_bias, s["v"] * s["omega"], G])
        f_body += 0.02 * self.rng.standard_normal(3)
        w_body = np.array([0.0, 0.0, s["omega"] + GYRO_BIAS_Z]) + 0.002 * self.rng.standard_normal(3)
        f_imu = self.r_bi.T @ f_body
        w_imu = self.r_bi.T @ w_body
        ahrs_yaw = s["yaw"] + AHRS_YAW_DRIFT * t + 0.002 * self.rng.standard_normal()
        q_wi = quaternion_multiply(quaternion_from_euler(0.0, 0.0, ahrs_yaw), self.q_bi)

        msg = Imu()
        msg.header = Header(stamp=self.get_clock().now().to_msg(), frame_id=IMU_FRAME)
        msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w = \
            (float(c) for c in q_wi)
        msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z = \
            (float(c) for c in w_imu)
        msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z = \
            (float(c) for c in f_imu)
        self.imu_pub.publish(msg)

        if self.t0 is not None and t < self.duration:
            # IMU-only baseline: integrate the raw forward specific force with the true heading
            self.dr["v"] += f_body[0] * dt
            self.dr["x"] += self.dr["v"] * math.cos(s["yaw"]) * dt
            self.dr["y"] += self.dr["v"] * math.sin(s["yaw"]) * dt
            self.rows["imu"].append((t, f_body[0], s["acc"]))
        if self.t0 is not None and time.monotonic() - self.t0 > self.duration + 2.0:
            self.finish()

    def publish_radar(self, i):
        frame, r_br, t_br = self.radars[i]
        s = self.gt(self.sim_time())
        r_wb = rot_z(s["yaw"])
        p_b = (self.world - np.array([s["x"], s["y"], 0.0])) @ r_wb   # world -> base
        p_r = (p_b - t_br) @ r_br                                       # base -> radar
        rng_ = np.linalg.norm(p_r, axis=1)
        az = np.arctan2(p_r[:, 1], p_r[:, 0])
        el = np.arctan2(p_r[:, 2], np.hypot(p_r[:, 0], p_r[:, 1]))
        vis = (p_r[:, 0] > 0) & (rng_ > 0.3) & (rng_ < 7.0) & (np.abs(az) < FOV_AZ) & \
            (np.abs(el) < FOV_EL) & (self.rng.random(len(p_r)) < DETECT_PROB)
        idx = np.flatnonzero(vis)
        if len(idx) > MAX_PTS_PER_RADAR:
            idx = self.rng.choice(idx, MAX_PTS_PER_RADAR, replace=False)
        pts = p_r[idx]
        unit = pts / np.linalg.norm(pts, axis=1, keepdims=True)
        # velocity of the radar origin (base frame), incl. lever arm, expressed in radar frame
        v_radar_b = np.array([s["v"], 0.0, 0.0]) + np.cross([0.0, 0.0, s["omega"]], t_br)
        v_radar_r = r_br.T @ v_radar_b
        doppler = -(unit @ v_radar_r) + DOPPLER_SIGMA * self.rng.standard_normal(len(idx))
        outl = self.rng.random(len(idx)) < OUTLIER_RATE
        doppler[outl] = self.rng.uniform(-1.0, 1.0, outl.sum())
        pts = pts + 0.02 * self.rng.standard_normal(pts.shape)
        data = np.column_stack([pts, doppler]).astype(np.float32)
        msg = PointCloud2(header=Header(stamp=self.get_clock().now().to_msg(), frame_id=frame),
                          height=1, width=len(data), is_dense=True, is_bigendian=False,
                          fields=self.fields, point_step=16, row_step=16 * len(data),
                          data=data.tobytes())
        self.radar_pubs[i].publish(msg)

    def update_start_state(self):
        if self.t0 is not None:
            return
        ready = self.seen["pose"] > 0 and self.seen["egovel"] > 0 and \
            (self.seen["stage1"] > 0 or not self.stage1)
        if not ready:
            return
        if self.ready_since is None:
            self.ready_since = time.monotonic()
            self.log.info("All MRIO stages are producing output; starting the drive in 2 s")
        elif time.monotonic() - self.ready_since > 2.0:
            self.t0 = time.monotonic()
            self.log.info(f"Driving the {self.duration:.0f} s loop")

    # ---------------------------------------------------------------- MRIO outputs
    def on_pose(self, msg):
        self.seen["pose"] += 1
        if self.t0 is None:
            return
        t = time.monotonic() - self.t0
        if t > self.duration:
            return
        s = self.gt(t)
        q = msg.pose.orientation
        yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])[2]
        self.rows["pose"].append((t, msg.pose.position.x, msg.pose.position.y, yaw,
                                  s["x"], s["y"], s["yaw"]))

    def on_twist(self, msg):
        if self.t0 is not None and self.rows["pose"]:
            self.rows["pose"][-1] = self.rows["pose"][-1][:7] + (msg.twist.linear.x,
                                                                 self.gt(self.sim_time())["v"])

    def on_egovel(self, msg):
        self.seen["egovel"] += 1
        if self.t0 is not None and time.monotonic() - self.t0 <= self.duration:
            t = self.sim_time()
            self.rows["egovel"].append((t, msg.twist.twist.linear.x, self.gt(t)["v"]))

    def on_stage1(self, msg):
        self.seen["stage1"] += 1
        if self.t0 is not None and time.monotonic() - self.t0 <= self.duration:
            t = self.sim_time()
            self.rows["stage1"].append((t, msg.data, self.gt(t)["acc"]))

    def on_map(self, msg):
        self.seen["map"] += 1
        self.map_points = msg.width

    def on_merged(self, _msg):
        self.seen["merged"] += 1

    # ---------------------------------------------------------------- evaluation
    def finish(self):
        if self.done:
            return
        self.done = True
        tag = "mrio" if self.stage1 else "stage2_only"
        pose = np.array([r[:7] for r in self.rows["pose"]])
        res = {"run": tag, "pose_msgs": len(pose), "egovel_msgs": len(self.rows["egovel"]),
               "stage1_msgs": len(self.rows["stage1"]), "merged_pcl_msgs": self.seen["merged"],
               "map_msgs": self.seen["map"], "map_points": int(self.map_points)}
        dist = float(np.sum(self.traj["v"]) * DT_GT)
        res["distance_m"] = dist
        if len(pose):
            err = np.hypot(pose[:, 1] - pose[:, 4], pose[:, 2] - pose[:, 5])
            res["ate_rmse_m"] = float(np.sqrt(np.mean(err ** 2)))
            res["final_err_m"] = float(err[-1])
            res["final_drift_pct"] = 100.0 * float(err[-1]) / dist
            dyaw = np.angle(np.exp(1j * (pose[:, 3] - pose[:, 6])))
            res["yaw_rmse_deg"] = float(np.degrees(np.sqrt(np.mean(dyaw ** 2))))
            res["final_est_xy"] = [float(pose[-1, 1]), float(pose[-1, 2])]
            res["final_gt_xy"] = [float(pose[-1, 4]), float(pose[-1, 5])]
        vel = np.array([r[7:9] for r in self.rows["pose"] if len(r) == 9])
        if len(vel):
            res["stage2_vx_rmse"] = float(np.sqrt(np.mean((vel[:, 0] - vel[:, 1]) ** 2)))
        ev = np.array(self.rows["egovel"])
        if len(ev):
            res["egovel_vx_rmse"] = float(np.sqrt(np.mean((ev[:, 1] - ev[:, 2]) ** 2)))
        imu = np.array(self.rows["imu"])
        res["imu_raw_acc_x_mean_err"] = float(np.mean(imu[:, 1] - imu[:, 2]))
        if len(self.rows["stage1"]):
            s1 = np.array(self.rows["stage1"])
            res["stage1_acc_x_mean_err"] = float(np.mean(s1[:, 1] - s1[:, 2]))
        gt_end = self.gt(self.duration)
        res["imu_only_final_err_m"] = float(math.hypot(self.dr["x"] - gt_end["x"],
                                                       self.dr["y"] - gt_end["y"]))

        self.ok = (len(pose) > 1000 and res["egovel_msgs"] > 100 and res["map_points"] > 0
                   and (res["stage1_msgs"] > 1000 or not self.stage1)
                   and res.get("final_drift_pct", float("inf")) < 5.0)
        res["pass"] = bool(self.ok)

        with open(os.path.join(self.out_dir, f"{tag}_metrics.json"), "w") as f:
            json.dump(res, f, indent=2)
        with open(os.path.join(self.out_dir, f"{tag}_trajectory.csv"), "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t", "est_x", "est_y", "est_yaw", "gt_x", "gt_y", "gt_yaw"])
            w.writerows(r[:7] for r in self.rows["pose"])

        print(f"[demo] ---- run: {tag} (ekf_stage1 {'ON' if self.stage1 else 'OFF'}) ----")
        for k, v in res.items():
            print(f"[demo] {k}: {round(v, 4) if isinstance(v, float) else v}")
        print(f"[demo] outputs in {self.out_dir}")
        print(f"[demo] RUN {tag}: {'PASS' if self.ok else 'FAIL'}", flush=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--stage1", default="true")
    args, _ = ap.parse_known_args()
    out_dir = os.environ.get("MRIO_DEMO_OUT") or tempfile.mkdtemp(prefix="mrio_demo_")
    os.makedirs(out_dir, exist_ok=True)
    rclpy.init()
    node = SimAndEval(args.stage1.lower() == "true", out_dir)
    deadline = time.monotonic() + node.duration + 120.0
    while rclpy.ok() and not node.done and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
    if not node.done:
        print(f"[demo] timed out before the drive finished; outputs seen: {node.seen}")
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if node.ok else 1)


if __name__ == "__main__":
    main()
