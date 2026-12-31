#!/usr/bin/env python3
"""Sandbox ROS 2 node. Cruise mode stays idle until the gateway requests motion.
Localize-only has no velocity publisher. Run retains the finite waypoint trial.
"""
from __future__ import annotations

import argparse
import json
import math
import os
from pathlib import Path
import signal
import threading
import sys
import time

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import Float32
import tf2_ros
import yaml

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from route_controller import (
    AckermannPurePursuit,
    START_POSES, LOOP_IDS, ROUTE_IDS, MANUAL_TRIALS, CRUISE_TRIALS, CRUISE_DEFAULT,
    build_dense_route,
    evaluate_voltage,
    load_route_waypoints,
    load_voltage_limits,
    min_front_range,
    min_rear_range,
    network_file,
    score_scan_on_map,
    voltage_allows_motion,
    wrap_angle,
)


def _quat_to_yaw(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class SandboxTrialNode(Node):
    def __init__(self, args: argparse.Namespace) -> None:
        super().__init__("car1_sandbox_trial_node")
        self.args = args
        self.limits = load_voltage_limits(args.voltage_config, args.vehicle_id, "sandbox-trial")
        self.path = build_dense_route(args.road_network, LOOP_IDS if args.mode == "cruise" else ROUTE_IDS)
        early_turn = None
        if args.mode == "cruise" and args.vehicle_id == "wheeltec-02":
            early_turn = tuple(load_route_waypoints(args.road_network, LOOP_IDS)[123]["pose"])
        self.tf_age = 0.0
        self.tracker = AckermannPurePursuit(
            self.path,
            closed=args.mode == "cruise",
            early_turn_xy=early_turn,
            lookahead_m=args.lookahead,
            v_cruise_mps=args.speed,
            v_turn_mps=min(args.speed, 0.08),
            v_approach_mps=min(args.speed, 0.07),
            min_turning_r_m=args.min_turning_r,
            max_wz_rps=args.max_wz,
        )
        map_meta = yaml.safe_load(args.map_yaml.read_text(encoding="utf-8"))
        self.map_pgm = args.map_yaml.parent / map_meta["image"]
        self.map_origin = (float(map_meta["origin"][0]), float(map_meta["origin"][1]))
        self.map_res = float(map_meta["resolution"])

        self.voltage_v: float | None = None
        self.voltage_ts: float = 0.0
        self.voltage_min: float | None = None
        self.voltage_max: float | None = None
        self.voltage_start: float | None = None

        self.odom_ts: float = 0.0
        self.odom_vx: float = 0.0
        self.odom_wz: float = 0.0
        self.raw_ts = self.imu_ts = 0.0
        self.raw_odom = None
        self.still_since = None
        self.match_ratio = None

        self.scan_ts: float = 0.0
        self.scan_count = 0
        self.last_scan: LaserScan | None = None
        self.rear_min = self.rear_clear_since = None
        self.front_close_streak: int = 0

        self.amcl_ts: float = 0.0
        self.amcl_stamp_ns = 0
        self.amcl_pose: tuple[float, float, float] | None = None
        self.amcl_cov_xy: float | None = None

        self.tf_buffer = tf2_ros.Buffer(cache_time=Duration(seconds=10.0))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        sensor_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        amcl_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(Float32, "/PowerVoltage", self._on_voltage, 10)
        self.create_subscription(Odometry, "/odom_combined", self._on_odom, 10)
        self.create_subscription(LaserScan, "/scan", self._on_scan, sensor_qos)
        if args.mode == "cruise":
            self.create_subscription(Odometry, "/odom", self._on_raw, sensor_qos)
            self.create_subscription(Imu, "/imu/data_raw", self._on_imu, sensor_qos)
        self.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", self._on_amcl, amcl_qos)

        self.init_pub = self.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
        self.cmd_pub = None
        if args.mode != "localize-only" and not args.monitor_only:
            self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)

        self.trajectory: list[dict] = []
        self.stop_signal = False
        self.control = None

    def _on_voltage(self, msg: Float32) -> None:
        v = float(msg.data)
        if not math.isfinite(v) or v >= 20.0:
            self.voltage_v = None
            return
        v = round(v, 3)  # Compare Float32 voltage at the controller’s millivolt resolution.
        self.voltage_v = v
        self.voltage_ts = time.monotonic()
        if self.voltage_start is None:
            self.voltage_start = v
        self.voltage_min = v if self.voltage_min is None else min(self.voltage_min, v)
        self.voltage_max = v if self.voltage_max is None else max(self.voltage_max, v)
        level = evaluate_voltage(v, self.limits)
        if level in ("charge_stop", "emergency"):
            if self.control:
                with self.control.lock:
                    self.control.block = level
                    self.control.halt(level, False)
            else:
                self.send_twist(0.0, 0.0)

    def _on_odom(self, msg: Odometry) -> None:
        self.odom_ts = time.monotonic()
        self.odom_vx = float(msg.twist.twist.linear.x)
        self.odom_wz = float(msg.twist.twist.angular.z)

    def _on_scan(self, msg: LaserScan) -> None:
        now = time.monotonic()
        self.scan_count += 1
        if self.control is not None and hasattr(self.control, "observe"):
            self.control.observe(msg, self.get_clock().now().nanoseconds)
        if self.args.mode == "cruise":
            # Check each scan, including short-lived near returns between control frames.
            self.rear_min = min_rear_range(msg)
            if self.rear_min is None or self.rear_min < 0.30:
                self.rear_clear_since = None
            elif self.rear_clear_since is None or now - self.scan_ts >= 0.3:
                self.rear_clear_since = now
        self.scan_ts = now
        self.last_scan = msg

    def _on_raw(self, msg: Odometry) -> None:
        p, v = msg.pose.pose, msg.twist.twist
        values = (p.position.x, p.position.y, _quat_to_yaw(p.orientation), v.linear.x, v.angular.z)
        if all(map(math.isfinite, values)):
            now = time.monotonic()
            if now - self.raw_ts >= 0.3 or v.linear.x != 0 or abs(v.angular.z) > 0.005:
                self.still_since = None
            elif self.still_since is None:
                self.still_since = now
            self.raw_ts = now
            self.raw_odom = dict(zip(("x", "y", "yaw", "vx", "wz"), values))
        else:
            self.still_since = None
            self.raw_ts = 0.0

    def _on_imu(self, msg: Imu) -> None:
        if math.isfinite(msg.angular_velocity.z):
            self.imu_ts = time.monotonic()

    def sensors(self, now):
        return dict(scan=now - self.scan_ts < 1.0, imu=now - self.imu_ts < 1.0,
                    raw_fresh=now - self.raw_ts < 0.3,
                    stopped=(self.still_since is not None and now - self.still_since >= 0.3
                             and now - self.raw_ts < 0.3),
                    scan_count=self.scan_count, scan_age_ms=round(1000 * (now - self.scan_ts)) if self.scan_ts else None,
                    odom=self.raw_odom if now - self.raw_ts < 1.0 else None,
                    cmd_vel_publishers=self.count_publishers("/cmd_vel"),
                    ekf=now - self.odom_ts < 1.0, initial_match=self.match_ratio)

    def _on_amcl(self, msg: PoseWithCovarianceStamped) -> None:
        if msg.header.frame_id.lstrip("/") != "map":
            return
        self.amcl_ts = time.monotonic()
        self.amcl_stamp_ns = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        p = msg.pose.pose.position
        yaw = _quat_to_yaw(msg.pose.pose.orientation)
        if not all(math.isfinite(v) for v in (p.x, p.y, yaw)):
            self.amcl_pose = None
            return
        self.amcl_pose = (float(p.x), float(p.y), float(yaw))
        cov = msg.pose.covariance
        self.amcl_cov_xy = round(math.sqrt(max(0.0, cov[0] + cov[7])), 4)

    def publish_initial_pose(self, x: float, y: float, yaw: float) -> int:
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = "map"
        # Stamp 0 (latest available TF, matching RViz2 2D Pose Estimate) prevents nav2_amcl
        # from dropping /initialpose when system clock is 5-25 ms ahead of odom_combined TF.
        msg.header.stamp = rclpy.time.Time().to_msg()
        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = y
        msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(yaw / 2.0)
        cov = [0.0] * 36
        cov[0] = 0.04   # 20 cm std^2
        cov[7] = 0.04
        cov[35] = 0.06  # ~14 deg std^2
        msg.pose.covariance = cov
        self.init_pub.publish(msg)
        return self.get_clock().now().nanoseconds

    def lookup_map_pose(self) -> tuple[float, float, float] | None:
        try:
            tf = self.tf_buffer.lookup_transform("map", "base_footprint", rclpy.time.Time())
            t = tf.transform.translation
            yaw = _quat_to_yaw(tf.transform.rotation)
            stamp = tf.header.stamp
            age = (self.get_clock().now().nanoseconds - stamp.sec * 10**9 - stamp.nanosec) / 1e9
            if not -0.5 <= age <= 1.0 or not all(math.isfinite(v) for v in (t.x, t.y, yaw)):
                return None
            self.tf_age = max(0.0, age)
            return (float(t.x), float(t.y), float(yaw))
        except Exception:
            return None

    def send_twist(self, vx: float, wz: float) -> None:
        if self.cmd_pub is None:
            return
        msg = Twist()
        msg.linear.x = float(vx)
        msg.angular.z = float(wz)
        self.cmd_pub.publish(msg)

    def stop_hard(self) -> None:
        if self.cmd_pub is None:
            return
        for _ in range(12):
            self.send_twist(0.0, 0.0)
            time.sleep(0.04)

    def wait_ready_and_localize(self, target=None) -> dict:
        manual = target is not None
        target = target or (self.args.init_x, self.args.init_y, self.args.init_yaw)
        if manual:
            self.amcl_pose = self.match_ratio = None
        stamp = 0
        deadline = time.monotonic() + self.args.ready_timeout_s
        init_sent = 0
        last_init = last_report = 0.0
        while time.monotonic() < deadline and not self.stop_signal:
            rclpy.spin_once(self, timeout_sec=0.05)
            now = time.monotonic()
            if not manual and self.control and self.control.localization["phase"] == "pending":
                return {"ready": False}
            if self.control and now - last_report >= 0.05:
                last_report = now
                fault = ("scan_missing" if now - self.scan_ts >= 1 else
                         "odom_missing" if now - self.odom_ts >= 1 else "localizing")
                voltage = self.voltage_v if now - self.voltage_ts < 2.5 else None
                if self.match_ratio is not None and fault == "localizing":
                    fault = "initial_pose_mismatch"
                sensors = self.sensors(now)
                self.control.tick(None, voltage, None, fault, sensors)
                if manual and not sensors["stopped"]:
                    return {"ready": False, "reason": "请等待车辆完全静止后重试"}
            has_sensors = (
                self.voltage_v is not None
                and (now - self.voltage_ts) < 2.5
                and (now - self.odom_ts) < 1.0
                and (now - self.scan_ts) < 1.0
                and self.last_scan is not None
            )
            if not has_sensors:
                continue
            # Only publish /initialpose once bench_amcl has actually subscribed (after on_configure).
            # For manual relocalize, track arrival via monotonic amcl_ts > first_init_ts and retry every 1.5s
            # if AMCL has not yet emitted a fresh pose update.
            amcl_subs = self.init_pub.get_subscription_count()
            fresh_amcl = self.amcl_pose is not None and (not manual or (init_sent > 0 and self.amcl_ts >= last_init))
            if amcl_subs > 0 and not fresh_amcl and (now - last_init) >= 1.5:
                stamp = self.publish_initial_pose(*target)
                init_sent += 1
                last_init = now
                fresh_amcl = False
            if manual and (not fresh_amcl or self.scan_ts <= last_init or now - last_init < 0.6):
                continue
            pose = self.lookup_map_pose()
            if pose is not None and fresh_amcl and (now - last_init) >= (0.6 if manual else 1.0):
                scan_score = score_scan_on_map(
                    self.map_pgm,
                    self.map_origin,
                    self.map_res,
                    pose,
                    list(self.last_scan.ranges),
                    float(self.last_scan.angle_min),
                    float(self.last_scan.angle_increment),
                )
                d_start = math.dist(pose[:2], target[:2])
                dyaw_deg = abs(math.degrees(wrap_angle(pose[2] - target[2])))
                front_m = min_front_range(
                    list(self.last_scan.ranges),
                    float(self.last_scan.angle_min),
                    float(self.last_scan.angle_increment),
                )
                return {
                    "ready": True,
                    "voltage_v": round(self.voltage_v, 3),
                    "voltage_level": evaluate_voltage(self.voltage_v, self.limits),
                    "map_pose": [round(pose[0], 4), round(pose[1], 4), round(pose[2], 4)],
                    "amcl_cov_xy": self.amcl_cov_xy,
                    "start_node": self.args.start_node,
                    "dist_from_start_m": round(d_start, 4),
                    "yaw_diff_start_deg": round(dyaw_deg, 1),
                    "scan_map_score": scan_score,
                    "front_min_m": round(front_m, 3) if front_m is not None else None,
                }
        return {
            "ready": False,
            "reason": "timeout_waiting_sensors_or_amcl",
            "has_voltage": self.voltage_v is not None,
            "has_odom_combined": self.odom_ts > 0,
            "has_scan": self.scan_ts > 0,
            "amcl_initialpose_subs": self.init_pub.get_subscription_count(),
            "init_pose_sent": init_sent,
            "has_amcl_pose": self.amcl_pose is not None,
            "has_map_tf": self.lookup_map_pose() is not None,
        }

    def localization_matches(self, loc):
        self.match_ratio = loc["scan_map_score"]["hit_ratio"]
        return (loc["dist_from_start_m"] <= self.args.max_start_dist_m
                and loc["yaw_diff_start_deg"] <= self.args.max_start_yaw_deg
                and self.match_ratio >= self.args.min_scan_hit_ratio)

    def relocalize(self, request):
        # Run on the ROS executor, never in the HTTP handler. STOP remains live.
        loc = self.wait_ready_and_localize(request["target"])
        verified = loc["ready"] and self.localization_matches(loc)
        reason = "" if verified else "位置、朝向或雷达匹配不符，请核对实车后重试"
        if not loc["ready"]:
            reason = ("等待新 AMCL 位姿、雷达或地图变换超时" if loc["reason"] == "timeout_waiting_sensors_or_amcl"
                      else loc["reason"])
        with self.control.lock:
            self.control.stationary_target = request["target"] if verified else None
            self.control.localization = dict(request, phase="verified" if verified else "failed",
                                             reason=reason, match=self.match_ratio,
                                             distance_m=loc.get("dist_from_start_m"),
                                             angle_deg=loc.get("yaw_diff_start_deg"))
            if verified:
                self.control.mode = "idle"
                self.control.reason = "localized"
            else:
                self.control.reason = "initial_pose_mismatch"

    def serve_cruise(self):
        from cruise_control import CruiseControl, control_server
        from road_planner import RoadNetwork, RouteLibrary

        graph = RoadNetwork(self.args.road_network, self.args.map_yaml.parent)
        path = Path.home() / ".wheeltec" / "routes" / self.args.vehicle_id / (graph.id + ".json")
        if getattr(self.args, "corridor_follow", False):
            from cruise_follow import FollowingCruise
            ctrl_cls = FollowingCruise
        else:
            ctrl_cls = CruiseControl
        control = self.control = ctrl_cls(self.args, self.tracker, self.send_twist, self.limits,
                                          library=RouteLibrary(path, graph))
        with control_server(control, self.args.host, self.args.port) as server:
            worker = threading.Thread(target=server.serve_forever, args=(0.1,), daemon=True)
            worker.start()
            try:
                self.get_logger().info(f"{self.args.vehicle_id} HTTP {server.server_address}, idle")
                while not self.stop_signal:
                    loc = self.wait_ready_and_localize()
                    if control.localization["phase"] == "pending":
                        break
                    if not loc["ready"]:
                        continue
                    if self.localization_matches(loc):
                        control.stationary_target = START_POSES[self.args.start_node][1]
                        self.get_logger().info(f"Initial localization OK: {loc}")
                        break
                    # Keep the status server and E-stop alive while the operator places the car.
                    self.get_logger().warning(f"Initial pose rejected, holding still: {loc}")
                    self.amcl_pose = None
                if self.stop_signal:
                    return
                # Drain queued ROS callbacks between control frames.
                next_tick = time.monotonic()
                while not self.stop_signal and rclpy.ok():
                    if control.localization["phase"] == "pending":
                        self.relocalize(control.localization)
                        continue
                    rclpy.spin_once(self, timeout_sec=0.01)
                    now = time.monotonic()
                    if now < next_tick:
                        continue
                    next_tick = now + 0.05
                    pose = self.lookup_map_pose()
                    scan = self.last_scan
                    front = None
                    if (scan is not None and now - self.scan_ts < 1.0
                            and math.isfinite(scan.angle_min) and math.isfinite(scan.angle_increment)):
                        front = min_front_range(scan.ranges, scan.angle_min, scan.angle_increment)
                    sensors = self.sensors(now)
                    sensors["rear_min_m"] = self.rear_min if now - self.scan_ts < 0.3 else None
                    sensors["rear_clear"] = (self.rear_clear_since is not None
                                             and now - self.rear_clear_since >= 0.3
                                             and sensors["rear_min_m"] is not None)
                    fault = ""
                    if not pose or not self.amcl_pose:
                        pose = None
                        fault = "localization_lost"
                    elif now - min(self.odom_ts, self.raw_ts) >= 1.0:
                        fault = "odom_stale"
                    elif now - self.imu_ts >= 1.0:
                        fault = "imu_stale"
                    elif front is None:
                        fault = "scan_stale_or_invalid"
                    elif self.args.monitor_only:
                        fault = "monitor_only"
                    elif sensors["cmd_vel_publishers"] > 1:
                        fault = "cmd_vel_conflict"
                    elif self.cmd_pub.get_subscription_count() == 0:
                        fault = "cmd_vel_disconnected"
                    voltage = self.voltage_v if now - self.voltage_ts < 2.5 else None
                    control.tick((*pose, self.tf_age) if pose else None, voltage, front, fault, sensors)
            finally:
                with control.lock:
                    control.block = "shutdown"
                    control.halt("shutdown", True)
                server.shutdown()
                worker.join()
                if control.lights:
                    control.lights.sock.close()

    def run_trial(self) -> dict:
        loc = self.wait_ready_and_localize()
        result: dict = {
            "mode": self.args.mode,
            "route": [1, 123, 271, 250],
            "localization_check": loc,
            "limits": self.limits,
        }
        if not loc.get("ready"):
            result["outcome"] = "PRECHECK_FAILED"
            return result

        if not voltage_allows_motion(self.voltage_v, self.limits):
            result["outcome"] = f"VOLTAGE_BLOCKED_{evaluate_voltage(self.voltage_v, self.limits).upper()}"
            return result

        if self.args.mode == "localize-only":
            result["outcome"] = "LOCALIZED_OK"
            return result

        # Gate before moving: must be near Node 1 and facing generally along route
        if loc["dist_from_start_m"] > self.args.max_start_dist_m:
            result["outcome"] = "START_POSE_TOO_FAR"
            return result
        if loc["yaw_diff_start_deg"] > self.args.max_start_yaw_deg:
            result["outcome"] = "START_YAW_MISMATCH"
            return result
        if loc["scan_map_score"]["hit_ratio"] < self.args.min_scan_hit_ratio:
            result["outcome"] = "SCAN_MAP_MISMATCH"
            return result
        if loc["front_min_m"] is not None and loc["front_min_m"] < self.args.obstacle_stop_m:
            result["outcome"] = "START_FRONT_OBSTACLE"
            return result

        # Execute Pure Pursuit at 20 Hz
        started = time.monotonic()
        outcome = "TIMEOUT_STOP"
        last_log = 0.0
        try:
            while not self.stop_signal:
                rclpy.spin_once(self, timeout_sec=0.04)
                now = time.monotonic()
                elapsed = now - started
                if elapsed > self.args.max_run_s:
                    outcome = "TIMEOUT_STOP"
                    break

                # Continuous voltage freshness & threshold gate
                if self.voltage_v is None or (now - self.voltage_ts) > 2.5:
                    outcome = "VOLTAGE_STALE_STOP"
                    break
                v_lvl = evaluate_voltage(self.voltage_v, self.limits)
                if v_lvl == "emergency":
                    outcome = "EMERGENCY_VOLTAGE_STOP"
                    break
                if v_lvl in ("charge_stop", "invalid"):
                    outcome = "LOW_VOLTAGE_STOP"
                    break

                # Continuous sensor & TF freshness gate
                if (now - self.odom_ts) > 1.0 or (now - self.scan_ts) > 1.0 or self.last_scan is None:
                    outcome = "SENSOR_STALE_STOP"
                    break
                pose = self.lookup_map_pose()
                if pose is None:
                    outcome = "TF_LOST_STOP"
                    break

                # Forward LiDAR obstacle gate (2 consecutive hits)
                fmin = min_front_range(
                    list(self.last_scan.ranges),
                    float(self.last_scan.angle_min),
                    float(self.last_scan.angle_increment),
                )
                if fmin is not None and fmin < self.args.obstacle_stop_m:
                    self.front_close_streak += 1
                    if self.front_close_streak >= 2:
                        outcome = "LIDAR_OBSTACLE_STOP"
                        break
                else:
                    self.front_close_streak = 0

                cmd = self.tracker.step(pose[0], pose[1], pose[2])
                if cmd["status"] != "TRACKING":
                    outcome = cmd["status"]
                    self.send_twist(0.0, 0.0)
                    self.trajectory.append({
                        "t": round(elapsed, 3),
                        "pose": [round(pose[0], 4), round(pose[1], 4), round(pose[2], 4)],
                        "cmd": cmd,
                        "voltage_v": round(self.voltage_v, 3),
                        "front_min_m": round(fmin, 3) if fmin is not None else None,
                    })
                    break

                self.send_twist(cmd["vx"], cmd["wz"])
                if now - last_log >= 0.20:
                    last_log = now
                    self.trajectory.append({
                        "t": round(elapsed, 3),
                        "pose": [round(pose[0], 4), round(pose[1], 4), round(pose[2], 4)],
                        "odom_v": [round(self.odom_vx, 4), round(self.odom_wz, 4)],
                        "cmd": cmd,
                        "voltage_v": round(self.voltage_v, 3),
                        "front_min_m": round(fmin, 3) if fmin is not None else None,
                    })
        finally:
            self.stop_hard()

        final_pose = self.lookup_map_pose()
        gx, gy, _ = self.path[-1]
        result.update({
            "outcome": outcome,
            "elapsed_s": round(time.monotonic() - started, 2),
            "final_pose": [round(v, 4) for v in final_pose] if final_pose else None,
            "final_dist_to_250_m": round(math.hypot(gx - final_pose[0], gy - final_pose[1]), 4)
            if final_pose else None,
            "voltage_summary": {
                "start_v": round(self.voltage_start, 3) if self.voltage_start is not None else None,
                "end_v": round(self.voltage_v, 3) if self.voltage_v is not None else None,
                "min_v": round(self.voltage_min, 3) if self.voltage_min is not None else None,
                "max_v": round(self.voltage_max, 3) if self.voltage_max is not None else None,
            },
            "trajectory_samples": len(self.trajectory),
        })
        return result


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=["localize-only", "run", "cruise"], required=True)
    root = HERE.parents[1]
    parser.add_argument("--vehicle-id", choices=["wheeltec-02", "wheeltec-01"], default="wheeltec-02")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int)
    parser.add_argument("--traffic-lights", action=argparse.BooleanOptionalAction)
    parser.add_argument("--start-estopped", action="store_true")
    parser.add_argument("--monitor-only", action="store_true")
    parser.add_argument("--legacy-obstacle", action="store_true")
    parser.add_argument("--corridor-follow", action="store_true")
    parser.add_argument("--rear-verified", action="store_true")
    parser.add_argument("--bend-assist", action="store_true")
    trial = parser.add_mutually_exclusive_group()
    trial.add_argument("--regular-only", action="store_true")
    trial.add_argument("--manual-trial", type=float, choices=MANUAL_TRIALS)
    trial.add_argument("--cruise-trial", type=float, choices=CRUISE_TRIALS)
    mapping = parser.add_mutually_exclusive_group()
    mapping.add_argument("--swap-red-green", action=argparse.BooleanOptionalAction,
                         help="Invert red and green locally on both axes to match physical lamps (default)")
    mapping.add_argument("--swap-signal-axes", action="store_true", help="Exchange UDP axes without changing colors")
    parser.add_argument("--udp-port", type=int, default=8765)
    parser.add_argument("--stop-offset-m", type=float, default=0.27)
    parser.add_argument("--stop-250-m", type=float, choices=(0.05, 0.10, 0.15, 0.20, 0.27))
    parser.add_argument("--road-network", type=Path, default=network_file(root))
    parser.add_argument("--map-yaml", type=Path, default=root / "maps/sandbox_track_20261102_9610ae51/original/map.yaml")
    parser.add_argument("--voltage-config", type=Path, default=root / "config/test_voltage.json")
    parser.add_argument("--output-dir", type=Path)
    parser.add_argument("--speed", type=float, default=CRUISE_DEFAULT)
    parser.add_argument("--lookahead", type=float, default=0.24)
    parser.add_argument("--min-turning-r", type=float, default=0.30)
    parser.add_argument("--max-wz", type=float, default=0.55)
    parser.add_argument("--obstacle-stop-m", type=float, default=0.18)
    parser.add_argument("--max-run-s", type=float, default=35.0)
    parser.add_argument("--ready-timeout-s", type=float, default=20.0)
    parser.add_argument("--max-start-dist-m", type=float, default=0.28)
    parser.add_argument("--max-start-yaw-deg", type=float, default=35.0)
    parser.add_argument("--min-scan-hit-ratio", type=float, default=0.35)
    parser.add_argument("--start-node", type=int, choices=START_POSES, default=1)
    args = parser.parse_args()
    if not 0 < args.speed <= CRUISE_DEFAULT:
        parser.error("常规直道速度上限 0.10 m/s，试验档须在单车接入和网页分别选择")
    if args.mode != "cruise" and args.start_node != 1:
        parser.error("Finite trials start at node 1")
    args.start_toward, (args.init_x, args.init_y, args.init_yaw) = START_POSES[args.start_node]
    if args.monitor_only and args.mode != "cruise":
        parser.error("--monitor-only requires --mode cruise")

    if args.mode == "cruise":
        from cruise_control import CARS
        number, domain, sn, port = CARS[args.vehicle_id]
        serial = Path("/proc/device-tree/serial-number")
        if (os.environ.get("ROS_DOMAIN_ID") != str(domain) or not serial.exists()
                or serial.read_bytes().rstrip(b"\0\n").decode() != sn):
            parser.error(f"Jetson SN 或 ROS_DOMAIN_ID 与 {args.vehicle_id} 不匹配，请核对协议编号 {number} 和 Domain {domain}")
        args.port = args.port or port
        if args.traffic_lights is None:
            args.traffic_lights = number == 3
        if not (0.18 <= args.obstacle_stop_m <= 1.0
                and 0.2 <= args.stop_offset_m <= 0.6 and 0.1 <= args.lookahead <= 0.5
                and 0.25 <= args.min_turning_r <= 1 and 0 < args.max_wz <= 0.8):
            parser.error("Invalid cruise speed, clearance or steering parameters")
    else:
        if args.vehicle_id != "wheeltec-02" or not args.output_dir:
            parser.error("Finite trials require wheeltec-02 and --output-dir")
        args.output_dir.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = SandboxTrialNode(args)

    def _handle_sig(_sig, _frame):
        node.stop_signal = True

    signal.signal(signal.SIGINT, _handle_sig)
    signal.signal(signal.SIGTERM, _handle_sig)

    try:
        if args.mode == "cruise":
            node.serve_cruise()
            return 0
        result = node.run_trial()
        (args.output_dir / "trial_result.json").write_text(
            json.dumps(result, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
        )
        with (args.output_dir / "trajectory.jsonl").open("w", encoding="utf-8") as fh:
            for item in node.trajectory:
                fh.write(json.dumps(item, ensure_ascii=False) + "\n")
        print(json.dumps(result, ensure_ascii=False))
    finally:
        try:
            node.stop_hard()
        finally:
            node.destroy_node()
            rclpy.shutdown()

    return 0 if result.get("outcome") in ("LOCALIZED_OK", "GOAL_REACHED") else 1


if __name__ == "__main__":
    raise SystemExit(main())
