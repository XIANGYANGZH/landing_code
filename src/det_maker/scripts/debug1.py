#!/usr/bin/env python3

import argparse
import math
import re
import threading
import time

import rospy
from gazebo_msgs.msg import ModelStates
from std_msgs.msg import String


RAW_BODY_ERR_RE = re.compile(
    r"raw_body_err_m:\s*x=(?P<x>\S+)\s+"
    r"y=(?P<y>\S+)\s+"
    r"z=(?P<z>\S+)"
)
FILTERED_BODY_ERR_RE = re.compile(
    r"filtered_body_err_m:\s*x=(?P<x>\S+)\s+"
    r"y=(?P<y>\S+)\s+"
    r"z=(?P<z>\S+)"
)
LEGACY_BODY_ERR_RE = re.compile(
    r"body_err_m:\s*x=(?P<x>\S+)\s+"
    r"y=(?P<y>\S+)\s+"
    r"z=(?P<z>\S+)"
)
REPROJ_RE = re.compile(r"reproj_px:\s*(?P<reproj>\S+)")
FRESH_RE = re.compile(r"target_fresh:\s*(?P<fresh>[YN])\s+target_age_s:\s*(?P<age>\S+)")


def parse_float(token: str):
    token = token.strip()
    if token.lower() in {"n/a", "nan", "none"}:
        return None
    try:
        value = float(token)
    except ValueError:
        return None
    if not math.isfinite(value):
        return None
    return value


def vector_norm(vec):
    return math.sqrt(sum(v * v for v in vec))


def xy_norm(vec):
    return math.sqrt(vec[0] * vec[0] + vec[1] * vec[1])


def fmt_cm(value_m):
    if value_m is None:
        return "   n/a"
    return f"{value_m * 100.0:+7.2f}"


def fmt_cm_abs(value_m):
    if value_m is None:
        return "  n/a"
    return f"{abs(value_m) * 100.0:6.2f}"


def status_text(value, warn_threshold, fail_threshold):
    if value is None:
        return "N/A"
    abs_value = abs(value)
    if abs_value >= fail_threshold:
        return "BAD"
    if abs_value >= warn_threshold:
        return "WARN"
    return "GOOD"


def ratio_text(residual_value, truth_value):
    if residual_value is None or truth_value is None:
        return "n/a"
    denom = abs(truth_value)
    if denom < 1e-6:
        return "n/a"
    return f"{abs(residual_value) / denom * 100.0:5.1f}%"


def quaternion_to_rotation_matrix(qx, qy, qz, qw):
    xx = qx * qx
    yy = qy * qy
    zz = qz * qz
    xy = qx * qy
    xz = qx * qz
    yz = qy * qz
    wx = qw * qx
    wy = qw * qy
    wz = qw * qz

    return (
        (1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz), 2.0 * (xz + wy)),
        (2.0 * (xy + wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx)),
        (2.0 * (xz - wy), 2.0 * (yz + wx), 1.0 - 2.0 * (xx + yy)),
    )


def world_to_body(delta_world, orientation):
    rot_wb = quaternion_to_rotation_matrix(
        orientation.x,
        orientation.y,
        orientation.z,
        orientation.w,
    )
    return (
        rot_wb[0][0] * delta_world[0] + rot_wb[1][0] * delta_world[1] + rot_wb[2][0] * delta_world[2],
        rot_wb[0][1] * delta_world[0] + rot_wb[1][1] * delta_world[1] + rot_wb[2][1] * delta_world[2],
        rot_wb[0][2] * delta_world[0] + rot_wb[1][2] * delta_world[1] + rot_wb[2][2] * delta_world[2],
    )


def body_to_world(delta_body, orientation):
    rot_wb = quaternion_to_rotation_matrix(
        orientation.x,
        orientation.y,
        orientation.z,
        orientation.w,
    )
    return (
        rot_wb[0][0] * delta_body[0] + rot_wb[0][1] * delta_body[1] + rot_wb[0][2] * delta_body[2],
        rot_wb[1][0] * delta_body[0] + rot_wb[1][1] * delta_body[1] + rot_wb[1][2] * delta_body[2],
        rot_wb[2][0] * delta_body[0] + rot_wb[2][1] * delta_body[1] + rot_wb[2][2] * delta_body[2],
    )


class Debug1Node:
    def __init__(self,
                 uav_model: str,
                 board_model: str,
                 refresh_rate_hz: float,
                 axis_warn_cm: float,
                 axis_fail_cm: float,
                 xy_warn_cm: float,
                 xy_fail_cm: float,
                 norm_warn_cm: float,
                 norm_fail_cm: float) -> None:
        self._uav_model = uav_model
        self._board_model = board_model
        self._refresh_rate_hz = max(1.0, refresh_rate_hz)
        self._axis_warn_m = max(0.0, axis_warn_cm) / 100.0
        self._axis_fail_m = max(self._axis_warn_m, axis_fail_cm / 100.0)
        self._xy_warn_m = max(0.0, xy_warn_cm) / 100.0
        self._xy_fail_m = max(self._xy_warn_m, xy_fail_cm / 100.0)
        self._norm_warn_m = max(0.0, norm_warn_cm) / 100.0
        self._norm_fail_m = max(self._norm_warn_m, norm_fail_cm / 100.0)

        self._lock = threading.Lock()
        self._vision_update_wall_time = 0.0
        self._gazebo_update_wall_time = 0.0
        self._raw_pnp_body = None
        self._filtered_pnp_body = None
        self._pnp_reproj_px = None
        self._target_fresh = None
        self._target_age_s = None
        self._last_vision_text = "Waiting for /det_maker/debug/vision ..."
        self._uav_pose = None
        self._board_pose = None

        self._vision_sub = rospy.Subscriber(
            "/det_maker/debug/vision",
            String,
            self._vision_callback,
            queue_size=5,
        )
        self._gazebo_sub = rospy.Subscriber(
            "/gazebo/model_states",
            ModelStates,
            self._gazebo_callback,
            queue_size=1,
        )

    def _vision_callback(self, msg: String) -> None:
        raw_pnp_body = None
        filtered_pnp_body = None
        reproj_px = None
        target_fresh = None
        target_age_s = None

        raw_match = RAW_BODY_ERR_RE.search(msg.data)
        if raw_match:
            px = parse_float(raw_match.group("x"))
            py = parse_float(raw_match.group("y"))
            pz = parse_float(raw_match.group("z"))
            if px is not None and py is not None and pz is not None:
                raw_pnp_body = (px, py, pz)

        filtered_match = FILTERED_BODY_ERR_RE.search(msg.data)
        if filtered_match:
            px = parse_float(filtered_match.group("x"))
            py = parse_float(filtered_match.group("y"))
            pz = parse_float(filtered_match.group("z"))
            if px is not None and py is not None and pz is not None:
                filtered_pnp_body = (px, py, pz)

        legacy_match = LEGACY_BODY_ERR_RE.search(msg.data)
        if filtered_pnp_body is None and legacy_match:
            px = parse_float(legacy_match.group("x"))
            py = parse_float(legacy_match.group("y"))
            pz = parse_float(legacy_match.group("z"))
            if px is not None and py is not None and pz is not None:
                filtered_pnp_body = (px, py, pz)

        if raw_pnp_body is None:
            raw_pnp_body = filtered_pnp_body
        if filtered_pnp_body is None:
            filtered_pnp_body = raw_pnp_body

        reproj_match = REPROJ_RE.search(msg.data)
        if reproj_match:
            reproj_px = parse_float(reproj_match.group("reproj"))

        fresh_match = FRESH_RE.search(msg.data)
        if fresh_match:
            target_fresh = fresh_match.group("fresh") == "Y"
            target_age_s = parse_float(fresh_match.group("age"))

        with self._lock:
            self._vision_update_wall_time = time.time()
            self._raw_pnp_body = raw_pnp_body
            self._filtered_pnp_body = filtered_pnp_body
            self._pnp_reproj_px = reproj_px
            self._target_fresh = target_fresh
            self._target_age_s = target_age_s
            self._last_vision_text = msg.data

    def _gazebo_callback(self, msg: ModelStates) -> None:
        uav_pose = None
        board_pose = None

        try:
            uav_index = msg.name.index(self._uav_model)
            uav_pose = msg.pose[uav_index]
        except ValueError:
            pass

        try:
            board_index = msg.name.index(self._board_model)
            board_pose = msg.pose[board_index]
        except ValueError:
            pass

        with self._lock:
            self._gazebo_update_wall_time = time.time()
            self._uav_pose = uav_pose
            self._board_pose = board_pose

    def render(self) -> str:
        with self._lock:
            vision_update_wall_time = self._vision_update_wall_time
            gazebo_update_wall_time = self._gazebo_update_wall_time
            raw_pnp_body = self._raw_pnp_body
            filtered_pnp_body = self._filtered_pnp_body
            pnp_reproj_px = self._pnp_reproj_px
            target_fresh = self._target_fresh
            target_age_s = self._target_age_s
            last_vision_text = self._last_vision_text
            uav_pose = self._uav_pose
            board_pose = self._board_pose

        lines = []
        lines.append("det_maker debug1")
        lines.append("PnP vs Gazebo truth")
        lines.append("accuracy thresholds [cm]: "
                     f"axis warn/fail={self._axis_warn_m * 100.0:.1f}/{self._axis_fail_m * 100.0:.1f}  "
                     f"xy warn/fail={self._xy_warn_m * 100.0:.1f}/{self._xy_fail_m * 100.0:.1f}  "
                     f"norm warn/fail={self._norm_warn_m * 100.0:.1f}/{self._norm_fail_m * 100.0:.1f}")
        lines.append("")

        vision_status = "WAITING"
        if vision_update_wall_time > 0.0:
            vision_age = max(0.0, time.time() - vision_update_wall_time)
            vision_status = "STALE" if vision_age > 1.5 else "LIVE"
            lines.append(f"/det_maker/debug/vision: {vision_status}  last_update={vision_age:.2f}s")
        else:
            lines.append("/det_maker/debug/vision: WAITING")

        gazebo_status = "WAITING"
        if gazebo_update_wall_time > 0.0:
            gazebo_age = max(0.0, time.time() - gazebo_update_wall_time)
            gazebo_status = "STALE" if gazebo_age > 1.5 else "LIVE"
            lines.append(f"/gazebo/model_states: {gazebo_status}  last_update={gazebo_age:.2f}s")
        else:
            lines.append("/gazebo/model_states: WAITING")

        lines.append(f"uav_model={self._uav_model}  board_model={self._board_model}")
        lines.append("")

        if target_fresh is None:
            lines.append("PnP target status: unknown")
        else:
            age_text = "n/a" if target_age_s is None else f"{target_age_s:.3f}s"
            lines.append(f"PnP target status: fresh={target_fresh}  target_age={age_text}")

        truth_world = None
        truth_body = None
        raw_pnp_local = None
        filtered_pnp_local = None
        raw_local_residual = None
        filtered_local_residual = None
        if uav_pose is not None and board_pose is not None:
            truth_world = (
                board_pose.position.x - uav_pose.position.x,
                board_pose.position.y - uav_pose.position.y,
                board_pose.position.z - uav_pose.position.z,
            )
            truth_body = world_to_body(truth_world, uav_pose.orientation)
            if raw_pnp_body is not None:
                raw_pnp_local = body_to_world(raw_pnp_body, uav_pose.orientation)
                raw_local_residual = (
                    raw_pnp_local[0] - truth_world[0],
                    raw_pnp_local[1] - truth_world[1],
                    raw_pnp_local[2] - truth_world[2],
                )
            if filtered_pnp_body is not None:
                filtered_pnp_local = body_to_world(filtered_pnp_body, uav_pose.orientation)
                filtered_local_residual = (
                    filtered_pnp_local[0] - truth_world[0],
                    filtered_pnp_local[1] - truth_world[1],
                    filtered_pnp_local[2] - truth_world[2],
                )

        raw_residual = None
        if raw_pnp_body is not None and truth_body is not None:
            raw_residual = (
                raw_pnp_body[0] - truth_body[0],
                raw_pnp_body[1] - truth_body[1],
                raw_pnp_body[2] - truth_body[2],
            )

        filtered_residual = None
        if filtered_pnp_body is not None and truth_body is not None:
            filtered_residual = (
                filtered_pnp_body[0] - truth_body[0],
                filtered_pnp_body[1] - truth_body[1],
                filtered_pnp_body[2] - truth_body[2],
            )

        raw_pnp_xy = xy_norm(raw_pnp_body) if raw_pnp_body is not None else None
        filtered_pnp_xy = xy_norm(filtered_pnp_body) if filtered_pnp_body is not None else None
        truth_xy = xy_norm(truth_body) if truth_body is not None else None
        raw_residual_xy = xy_norm(raw_residual) if raw_residual is not None else None
        filtered_residual_xy = xy_norm(filtered_residual) if filtered_residual is not None else None
        raw_pnp_norm = vector_norm(raw_pnp_body) if raw_pnp_body is not None else None
        filtered_pnp_norm = vector_norm(filtered_pnp_body) if filtered_pnp_body is not None else None
        truth_norm = vector_norm(truth_body) if truth_body is not None else None
        raw_residual_norm = vector_norm(raw_residual) if raw_residual is not None else None
        filtered_residual_norm = vector_norm(filtered_residual) if filtered_residual is not None else None

        raw_pnp_local_xy = xy_norm(raw_pnp_local) if raw_pnp_local is not None else None
        filtered_pnp_local_xy = xy_norm(filtered_pnp_local) if filtered_pnp_local is not None else None
        truth_local_xy = xy_norm(truth_world) if truth_world is not None else None
        raw_local_residual_xy = xy_norm(raw_local_residual) if raw_local_residual is not None else None
        filtered_local_residual_xy = xy_norm(filtered_local_residual) if filtered_local_residual is not None else None
        raw_pnp_local_norm = vector_norm(raw_pnp_local) if raw_pnp_local is not None else None
        filtered_pnp_local_norm = vector_norm(filtered_pnp_local) if filtered_pnp_local is not None else None
        truth_local_norm = vector_norm(truth_world) if truth_world is not None else None
        raw_local_residual_norm = vector_norm(raw_local_residual) if raw_local_residual is not None else None
        filtered_local_residual_norm = vector_norm(filtered_local_residual) if filtered_local_residual is not None else None

        lines.append("Comparison in body FLU [cm]")
        lines.append("metric      raw_pnp   filtered    gazebo   raw_diff  filt_diff  raw_stat filt_stat")
        lines.append("-" * 80)

        def add_metric_row(name,
                           raw_pnp_value,
                           filtered_pnp_value,
                           truth_value,
                           raw_residual_value,
                           filtered_residual_value,
                           warn_threshold,
                           fail_threshold):
            lines.append(
                f"{name:<10}"
                f"{fmt_cm(raw_pnp_value):>10}"
                f"{fmt_cm(filtered_pnp_value):>11}"
                f"{fmt_cm(truth_value):>10}"
                f"{fmt_cm(raw_residual_value):>10}"
                f"{fmt_cm(filtered_residual_value):>11}"
                f"{status_text(raw_residual_value, warn_threshold, fail_threshold):>10}"
                f"{status_text(filtered_residual_value, warn_threshold, fail_threshold):>10}"
            )

        add_metric_row("x",
                       raw_pnp_body[0] if raw_pnp_body else None,
                       filtered_pnp_body[0] if filtered_pnp_body else None,
                       truth_body[0] if truth_body else None,
                       raw_residual[0] if raw_residual else None,
                       filtered_residual[0] if filtered_residual else None,
                       self._axis_warn_m, self._axis_fail_m)
        add_metric_row("y",
                       raw_pnp_body[1] if raw_pnp_body else None,
                       filtered_pnp_body[1] if filtered_pnp_body else None,
                       truth_body[1] if truth_body else None,
                       raw_residual[1] if raw_residual else None,
                       filtered_residual[1] if filtered_residual else None,
                       self._axis_warn_m, self._axis_fail_m)
        add_metric_row("z",
                       raw_pnp_body[2] if raw_pnp_body else None,
                       filtered_pnp_body[2] if filtered_pnp_body else None,
                       truth_body[2] if truth_body else None,
                       raw_residual[2] if raw_residual else None,
                       filtered_residual[2] if filtered_residual else None,
                       self._axis_warn_m, self._axis_fail_m)
        add_metric_row("xy_norm",
                       raw_pnp_xy,
                       filtered_pnp_xy,
                       truth_xy,
                       raw_residual_xy,
                       filtered_residual_xy,
                       self._xy_warn_m, self._xy_fail_m)
        add_metric_row("norm_3d",
                       raw_pnp_norm,
                       filtered_pnp_norm,
                       truth_norm,
                       raw_residual_norm,
                       filtered_residual_norm,
                       self._norm_warn_m, self._norm_fail_m)

        lines.append("")
        lines.append("Comparison in local ENU [cm]")
        lines.append("metric      raw_pnp   filtered    gazebo   raw_diff  filt_diff  raw_stat filt_stat")
        lines.append("-" * 80)
        add_metric_row("x",
                       raw_pnp_local[0] if raw_pnp_local else None,
                       filtered_pnp_local[0] if filtered_pnp_local else None,
                       truth_world[0] if truth_world else None,
                       raw_local_residual[0] if raw_local_residual else None,
                       filtered_local_residual[0] if filtered_local_residual else None,
                       self._axis_warn_m, self._axis_fail_m)
        add_metric_row("y",
                       raw_pnp_local[1] if raw_pnp_local else None,
                       filtered_pnp_local[1] if filtered_pnp_local else None,
                       truth_world[1] if truth_world else None,
                       raw_local_residual[1] if raw_local_residual else None,
                       filtered_local_residual[1] if filtered_local_residual else None,
                       self._axis_warn_m, self._axis_fail_m)
        add_metric_row("z",
                       raw_pnp_local[2] if raw_pnp_local else None,
                       filtered_pnp_local[2] if filtered_pnp_local else None,
                       truth_world[2] if truth_world else None,
                       raw_local_residual[2] if raw_local_residual else None,
                       filtered_local_residual[2] if filtered_local_residual else None,
                       self._axis_warn_m, self._axis_fail_m)
        add_metric_row("xy_norm",
                       raw_pnp_local_xy,
                       filtered_pnp_local_xy,
                       truth_local_xy,
                       raw_local_residual_xy,
                       filtered_local_residual_xy,
                       self._xy_warn_m, self._xy_fail_m)
        add_metric_row("norm_3d",
                       raw_pnp_local_norm,
                       filtered_pnp_local_norm,
                       truth_local_norm,
                       raw_local_residual_norm,
                       filtered_local_residual_norm,
                       self._norm_warn_m, self._norm_fail_m)

        lines.append("")
        lines.append("Relative-to-truth residual ratio")
        lines.append("metric          body_raw    body_filt   local_raw   local_filt")
        lines.append("-" * 48)
        lines.append(
            f"{'x':<10}"
            f"{ratio_text(raw_residual[0] if raw_residual else None, truth_body[0] if truth_body else None):>10}"
            f"{ratio_text(filtered_residual[0] if filtered_residual else None, truth_body[0] if truth_body else None):>12}"
            f"{ratio_text(raw_local_residual[0] if raw_local_residual else None, truth_world[0] if truth_world else None):>12}"
            f"{ratio_text(filtered_local_residual[0] if filtered_local_residual else None, truth_world[0] if truth_world else None):>12}"
        )
        lines.append(
            f"{'y':<10}"
            f"{ratio_text(raw_residual[1] if raw_residual else None, truth_body[1] if truth_body else None):>10}"
            f"{ratio_text(filtered_residual[1] if filtered_residual else None, truth_body[1] if truth_body else None):>12}"
            f"{ratio_text(raw_local_residual[1] if raw_local_residual else None, truth_world[1] if truth_world else None):>12}"
            f"{ratio_text(filtered_local_residual[1] if filtered_local_residual else None, truth_world[1] if truth_world else None):>12}"
        )
        lines.append(
            f"{'z':<10}"
            f"{ratio_text(raw_residual[2] if raw_residual else None, truth_body[2] if truth_body else None):>10}"
            f"{ratio_text(filtered_residual[2] if filtered_residual else None, truth_body[2] if truth_body else None):>12}"
            f"{ratio_text(raw_local_residual[2] if raw_local_residual else None, truth_world[2] if truth_world else None):>12}"
            f"{ratio_text(filtered_local_residual[2] if filtered_local_residual else None, truth_world[2] if truth_world else None):>12}"
        )
        lines.append(
            f"{'xy_norm':<10}"
            f"{ratio_text(raw_residual_xy, truth_xy):>10}"
            f"{ratio_text(filtered_residual_xy, truth_xy):>12}"
            f"{ratio_text(raw_local_residual_xy, truth_local_xy):>12}"
            f"{ratio_text(filtered_local_residual_xy, truth_local_xy):>12}"
        )
        lines.append(
            f"{'norm_3d':<10}"
            f"{ratio_text(raw_residual_norm, truth_norm):>10}"
            f"{ratio_text(filtered_residual_norm, truth_norm):>12}"
            f"{ratio_text(raw_local_residual_norm, truth_local_norm):>12}"
            f"{ratio_text(filtered_local_residual_norm, truth_local_norm):>12}"
        )

        lines.append("")
        if pnp_reproj_px is not None:
            lines.append(f"PnP reprojection [px]: {pnp_reproj_px:.3f}")
        else:
            lines.append("PnP reprojection [px]: n/a")

        if raw_residual_xy is not None and filtered_residual_xy is not None:
            lines.append(
                "Quick verdict: "
                f"body_raw_xy={status_text(raw_residual_xy, self._xy_warn_m, self._xy_fail_m)}  "
                f"body_filt_xy={status_text(filtered_residual_xy, self._xy_warn_m, self._xy_fail_m)}  "
                f"local_raw_xy={status_text(raw_local_residual_xy, self._xy_warn_m, self._xy_fail_m)}  "
                f"local_filt_xy={status_text(filtered_local_residual_xy, self._xy_warn_m, self._xy_fail_m)}"
            )
        else:
            lines.append("Quick verdict: N/A")

        lines.append("")

        if truth_world is not None:
            lines.append(
                "Gazebo world delta [m]: "
                f"x={truth_world[0]:+.3f}  y={truth_world[1]:+.3f}  z={truth_world[2]:+.3f}  "
                f"xy={xy_norm(truth_world):.3f}  norm={vector_norm(truth_world):.3f}"
            )
        else:
            lines.append("Gazebo world delta [m]: n/a")

        if uav_pose is not None:
            lines.append(
                "UAV world pose [m]: "
                f"x={uav_pose.position.x:+.3f}  y={uav_pose.position.y:+.3f}  z={uav_pose.position.z:+.3f}"
            )
        if board_pose is not None:
            lines.append(
                "Board world pose [m]: "
                f"x={board_pose.position.x:+.3f}  y={board_pose.position.y:+.3f}  z={board_pose.position.z:+.3f}"
            )

        lines.append("")
        lines.append("Raw vision debug text:")
        lines.append("-" * 80)
        lines.append(last_vision_text)
        lines.append("")
        lines.append("Press Ctrl+C to stop.")
        return "\n".join(lines)

    def run(self) -> None:
        rate = rospy.Rate(self._refresh_rate_hz)
        while not rospy.is_shutdown():
            print("\033[2J\033[H", end="")
            print(self.render(), flush=True)
            rate.sleep()


def main():
    parser = argparse.ArgumentParser(
        description="Show PnP-estimated marker error and Gazebo ground-truth relative error in terminal."
    )
    parser.add_argument("--uav-model", default="landing_zxy", help="Gazebo UAV model name.")
    parser.add_argument("--board-model", default="landing_board_zxy", help="Gazebo landing board model name.")
    parser.add_argument("--refresh-rate", type=float, default=5.0, help="Terminal refresh rate in Hz.")
    parser.add_argument("--axis-warn-cm", type=float, default=3.0, help="Per-axis residual warn threshold in cm.")
    parser.add_argument("--axis-fail-cm", type=float, default=8.0, help="Per-axis residual fail threshold in cm.")
    parser.add_argument("--xy-warn-cm", type=float, default=5.0, help="XY residual warn threshold in cm.")
    parser.add_argument("--xy-fail-cm", type=float, default=12.0, help="XY residual fail threshold in cm.")
    parser.add_argument("--norm-warn-cm", type=float, default=6.0, help="3D residual warn threshold in cm.")
    parser.add_argument("--norm-fail-cm", type=float, default=15.0, help="3D residual fail threshold in cm.")
    args = parser.parse_args(rospy.myargv()[1:])

    rospy.init_node("det_maker_debug1", anonymous=True)
    Debug1Node(
        uav_model=args.uav_model,
        board_model=args.board_model,
        refresh_rate_hz=args.refresh_rate,
        axis_warn_cm=args.axis_warn_cm,
        axis_fail_cm=args.axis_fail_cm,
        xy_warn_cm=args.xy_warn_cm,
        xy_fail_cm=args.xy_fail_cm,
        norm_warn_cm=args.norm_warn_cm,
        norm_fail_cm=args.norm_fail_cm,
    ).run()


if __name__ == "__main__":
    main()
