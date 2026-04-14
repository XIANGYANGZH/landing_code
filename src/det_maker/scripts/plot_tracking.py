#!/usr/bin/env python3

import argparse
import csv
import math
import os
import re
import threading
import time
from collections import deque

import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
import numpy as np
import rospy
from geometry_msgs.msg import PoseStamped, TwistStamped
from mavros_msgs.msg import AttitudeTarget, PositionTarget
from std_msgs.msg import String


FILTERED_LOCAL_ERR_RE = re.compile(
    r"filtered_local_err_m:\s*x=(?P<x>\S+)\s+"
    r"y=(?P<y>\S+)\s+"
    r"z=(?P<z>\S+)"
)

IGNORE_ATTITUDE_MASK = 1 << 7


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


def quaternion_to_rpy(x, y, z, w):
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (w * y - z * x)
    if abs(sinp) >= 1.0:
        pitch = math.copysign(math.pi / 2.0, sinp)
    else:
        pitch = math.asin(sinp)

    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return roll, pitch, yaw


def quaternion_to_rotation_matrix(x, y, z, w):
    xx = x * x
    yy = y * y
    zz = z * z
    xy = x * y
    xz = x * z
    yz = y * z
    wx = w * x
    wy = w * y
    wz = w * z

    return (
        (1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz), 2.0 * (xz + wy)),
        (2.0 * (xy + wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx)),
        (2.0 * (xz - wy), 2.0 * (yz + wx), 1.0 - 2.0 * (xx + yy)),
    )


def body_flu_to_local_enu(vector_body, orientation):
    rotation = quaternion_to_rotation_matrix(
        orientation.x,
        orientation.y,
        orientation.z,
        orientation.w,
    )
    return (
        rotation[0][0] * vector_body[0] + rotation[0][1] * vector_body[1] + rotation[0][2] * vector_body[2],
        rotation[1][0] * vector_body[0] + rotation[1][1] * vector_body[1] + rotation[1][2] * vector_body[2],
        rotation[2][0] * vector_body[0] + rotation[2][1] * vector_body[1] + rotation[2][2] * vector_body[2],
    )


class TrackingPlotter:
    def __init__(self, args):
        self._args = args
        self._lock = threading.Lock()
        self._start_wall_time = time.time()
        self._start_wall_time_str = time.strftime("%Y%m%d_%H%M%S", time.localtime(self._start_wall_time))

        self._orientation = None
        self._pose_update_wall_time = 0.0
        self._velocity_update_wall_time = 0.0
        self._vision_update_wall_time = 0.0
        self._att_ref_update_wall_time = 0.0
        self._cmd_ref_update_wall_time = 0.0
        self._target_local_update_wall_time = 0.0

        self._latest = {
            "roll_ref_deg": None,
            "pitch_ref_deg": None,
            "roll_act_deg": None,
            "pitch_act_deg": None,
            "vx_ref": None,
            "vy_ref": None,
            "vx_act": None,
            "vy_act": None,
            "ex_ref": 0.0,
            "ey_ref": 0.0,
            "ex_act": None,
            "ey_act": None,
        }
        self._latest_command_ref_xy = None
        self._latest_target_ref_xy = None

        maxlen = max(100, int(args.history_sec * args.sample_rate_hz * 1.5))
        self._history = {
            "t": deque(maxlen=maxlen),
            "roll_ref_deg": deque(maxlen=maxlen),
            "pitch_ref_deg": deque(maxlen=maxlen),
            "roll_act_deg": deque(maxlen=maxlen),
            "pitch_act_deg": deque(maxlen=maxlen),
            "vx_ref": deque(maxlen=maxlen),
            "vy_ref": deque(maxlen=maxlen),
            "vx_act": deque(maxlen=maxlen),
            "vy_act": deque(maxlen=maxlen),
            "ex_ref": deque(maxlen=maxlen),
            "ey_ref": deque(maxlen=maxlen),
            "ex_act": deque(maxlen=maxlen),
            "ey_act": deque(maxlen=maxlen),
        }

        self._figure = None
        self._axes = None
        self._status_text = None
        self._animation = None
        self._lines = {}

        self._save_csv_file = None
        self._save_csv_writer = None
        self._save_csv_path = None
        self._save_png_latest_path = None
        self._save_png_final_path = None
        self._last_image_save_wall_time = 0.0
        self._autosave_initialized = False
        self._autosave_closed = False
        if self._args.auto_save:
            self._init_auto_save()

        rospy.Subscriber(args.pose_topic, PoseStamped, self._pose_callback, queue_size=10)
        rospy.Subscriber(args.velocity_topic, TwistStamped, self._velocity_callback, queue_size=10)
        rospy.Subscriber(args.command_velocity_topic, PositionTarget, self._command_velocity_callback, queue_size=10)
        rospy.Subscriber(args.target_velocity_topic, PositionTarget, self._target_velocity_callback, queue_size=10)
        rospy.Subscriber(args.target_attitude_topic, AttitudeTarget, self._target_attitude_callback, queue_size=10)
        rospy.Subscriber(args.vision_topic, String, self._vision_callback, queue_size=10)

    def _init_auto_save(self):
        save_dir = os.path.abspath(os.path.expanduser(self._args.save_dir))
        os.makedirs(save_dir, exist_ok=True)
        save_base = f"{self._args.save_prefix}_{self._start_wall_time_str}"
        self._save_csv_path = os.path.join(save_dir, f"{save_base}.csv")
        self._save_png_latest_path = os.path.join(save_dir, f"{save_base}_latest.png")
        self._save_png_final_path = os.path.join(save_dir, f"{save_base}_final.png")
        self._save_csv_file = open(self._save_csv_path, "w", newline="")
        self._save_csv_writer = csv.writer(self._save_csv_file)
        self._save_csv_writer.writerow([
            "wall_time_s",
            "t_s",
            "roll_ref_deg",
            "pitch_ref_deg",
            "roll_act_deg",
            "pitch_act_deg",
            "vx_ref_mps",
            "vy_ref_mps",
            "vx_act_mps",
            "vy_act_mps",
            "ex_ref_m",
            "ey_ref_m",
            "ex_act_m",
            "ey_act_m",
            "pose_age_s",
            "velocity_age_s",
            "vision_age_s",
            "cmd_age_s",
            "target_local_age_s",
            "att_age_s",
        ])
        self._save_csv_file.flush()
        self._autosave_initialized = True
        rospy.loginfo("plot_tracking auto-save enabled: csv=%s latest_png=%s final_png=%s",
                      self._save_csv_path,
                      self._save_png_latest_path,
                      self._save_png_final_path)

    @staticmethod
    def _csv_value(value):
        if value is None:
            return ""
        return value

    def _pose_callback(self, msg: PoseStamped):
        roll, pitch, _ = quaternion_to_rpy(
            msg.pose.orientation.x,
            msg.pose.orientation.y,
            msg.pose.orientation.z,
            msg.pose.orientation.w,
        )
        with self._lock:
            self._orientation = msg.pose.orientation
            self._latest["roll_act_deg"] = math.degrees(roll)
            self._latest["pitch_act_deg"] = math.degrees(pitch)
            self._pose_update_wall_time = time.time()

    def _velocity_callback(self, msg: TwistStamped):
        with self._lock:
            self._latest["vx_act"] = msg.twist.linear.x
            self._latest["vy_act"] = msg.twist.linear.y
            self._velocity_update_wall_time = time.time()

    def _position_target_to_local_xy(self, msg: PositionTarget):
        velocity = msg.velocity
        frame = msg.coordinate_frame
        if frame in (PositionTarget.FRAME_LOCAL_NED, PositionTarget.FRAME_LOCAL_OFFSET_NED):
            return velocity.x, velocity.y
        if frame in (PositionTarget.FRAME_BODY_NED, PositionTarget.FRAME_BODY_OFFSET_NED):
            if self._orientation is None:
                return None
            local = body_flu_to_local_enu((velocity.x, velocity.y, velocity.z), self._orientation)
            return local[0], local[1]
        return None

    def _command_velocity_callback(self, msg: PositionTarget):
        with self._lock:
            local_xy = self._position_target_to_local_xy(msg)
            if local_xy is not None:
                self._latest_command_ref_xy = local_xy
                self._cmd_ref_update_wall_time = time.time()

    def _target_velocity_callback(self, msg: PositionTarget):
        with self._lock:
            local_xy = self._position_target_to_local_xy(msg)
            if local_xy is not None:
                self._latest_target_ref_xy = local_xy
                self._target_local_update_wall_time = time.time()

    def _target_attitude_callback(self, msg: AttitudeTarget):
        if msg.type_mask & IGNORE_ATTITUDE_MASK:
            return
        roll, pitch, _ = quaternion_to_rpy(
            msg.orientation.x,
            msg.orientation.y,
            msg.orientation.z,
            msg.orientation.w,
        )
        with self._lock:
            self._latest["roll_ref_deg"] = math.degrees(roll)
            self._latest["pitch_ref_deg"] = math.degrees(pitch)
            self._att_ref_update_wall_time = time.time()

    def _vision_callback(self, msg: String):
        match = FILTERED_LOCAL_ERR_RE.search(msg.data)
        if not match:
            return
        ex = parse_float(match.group("x"))
        ey = parse_float(match.group("y"))
        if ex is None or ey is None:
            return
        with self._lock:
            self._latest["ex_act"] = ex
            self._latest["ey_act"] = ey
            self._vision_update_wall_time = time.time()

    def _append_sample(self):
        now = time.time()
        t = now - self._start_wall_time
        with self._lock:
            target_local_fresh = self._target_local_update_wall_time > 0.0 and (
                now - self._target_local_update_wall_time <= 0.5
            )
            if target_local_fresh and self._latest_target_ref_xy is not None:
                self._latest["vx_ref"] = self._latest_target_ref_xy[0]
                self._latest["vy_ref"] = self._latest_target_ref_xy[1]
            elif self._latest_command_ref_xy is not None:
                self._latest["vx_ref"] = self._latest_command_ref_xy[0]
                self._latest["vy_ref"] = self._latest_command_ref_xy[1]
            snapshot = dict(self._latest)
            status = {
                "pose_age_s": self._age_seconds(now, self._pose_update_wall_time),
                "velocity_age_s": self._age_seconds(now, self._velocity_update_wall_time),
                "vision_age_s": self._age_seconds(now, self._vision_update_wall_time),
                "cmd_age_s": self._age_seconds(now, self._cmd_ref_update_wall_time),
                "target_local_age_s": self._age_seconds(now, self._target_local_update_wall_time),
                "att_age_s": self._age_seconds(now, self._att_ref_update_wall_time),
            }
        self._history["t"].append(t)
        for key in self._history:
            if key == "t":
                continue
            value = snapshot[key]
            self._history[key].append(np.nan if value is None else value)
        if self._args.auto_save and self._autosave_initialized:
            self._save_csv_writer.writerow([
                now,
                t,
                self._csv_value(snapshot["roll_ref_deg"]),
                self._csv_value(snapshot["pitch_ref_deg"]),
                self._csv_value(snapshot["roll_act_deg"]),
                self._csv_value(snapshot["pitch_act_deg"]),
                self._csv_value(snapshot["vx_ref"]),
                self._csv_value(snapshot["vy_ref"]),
                self._csv_value(snapshot["vx_act"]),
                self._csv_value(snapshot["vy_act"]),
                self._csv_value(snapshot["ex_ref"]),
                self._csv_value(snapshot["ey_ref"]),
                self._csv_value(snapshot["ex_act"]),
                self._csv_value(snapshot["ey_act"]),
                self._csv_value(status["pose_age_s"]),
                self._csv_value(status["velocity_age_s"]),
                self._csv_value(status["vision_age_s"]),
                self._csv_value(status["cmd_age_s"]),
                self._csv_value(status["target_local_age_s"]),
                self._csv_value(status["att_age_s"]),
            ])
            self._save_csv_file.flush()
        return status

    @staticmethod
    def _age_seconds(now_wall_time, last_update_wall_time):
        if last_update_wall_time <= 0.0:
            return None
        return max(0.0, now_wall_time - last_update_wall_time)

    @staticmethod
    def _age_text(age_seconds):
        if age_seconds is None:
            return "n/a"
        return f"{age_seconds:.2f}s"

    def _init_figure(self):
        self._figure, self._axes = plt.subplots(3, 2, figsize=(14, 10), sharex=True)
        manager = getattr(self._figure.canvas, "manager", None)
        if manager is not None and hasattr(manager, "set_window_title"):
            manager.set_window_title("det_maker tracking plot")
        self._figure.suptitle("det_maker Tracking: attitude / velocity / upper-loop error", fontsize=14)

        axis_specs = [
            ((0, 0), "roll_ref_deg", "roll_act_deg", "Roll Tracking [deg]"),
            ((0, 1), "pitch_ref_deg", "pitch_act_deg", "Pitch Tracking [deg]"),
            ((1, 0), "vx_ref", "vx_act", "Velocity X Tracking [m/s]"),
            ((1, 1), "vy_ref", "vy_act", "Velocity Y Tracking [m/s]"),
            ((2, 0), "ex_ref", "ex_act", "Upper-loop Error X [m]"),
            ((2, 1), "ey_ref", "ey_act", "Upper-loop Error Y [m]"),
        ]

        for (row, col), ref_key, act_key, title in axis_specs:
            axis = self._axes[row][col]
            axis.set_title(title)
            axis.grid(True, alpha=0.3)
            ref_line, = axis.plot([], [], label="reference", linewidth=1.8)
            act_line, = axis.plot([], [], label="actual", linewidth=1.8)
            axis.legend(loc="upper left")
            self._lines[ref_key] = ref_line
            self._lines[act_key] = act_line

        self._axes[2][0].set_xlabel("Time [s]")
        self._axes[2][1].set_xlabel("Time [s]")

        status_lines = [
            f"att_ref_topic: {self._args.target_attitude_topic}",
            f"vel_ref_topics: {self._args.target_velocity_topic} (preferred), {self._args.command_velocity_topic} (fallback)",
            f"actual_topics: pose={self._args.pose_topic}, velocity={self._args.velocity_topic}, vision={self._args.vision_topic}",
        ]
        self._status_text = self._figure.text(0.02, 0.01, "\n".join(status_lines), fontsize=9, va="bottom")
        self._figure.tight_layout(rect=(0, 0.05, 1, 0.96))
        self._figure.canvas.mpl_connect("close_event", self._on_close)

    def _update_axes(self):
        t = np.array(self._history["t"], dtype=float)
        if t.size == 0:
            return

        keys = [
            ("roll_ref_deg", "roll_act_deg"),
            ("pitch_ref_deg", "pitch_act_deg"),
            ("vx_ref", "vx_act"),
            ("vy_ref", "vy_act"),
            ("ex_ref", "ex_act"),
            ("ey_ref", "ey_act"),
        ]

        for ref_key, act_key in keys:
            self._lines[ref_key].set_data(t, np.array(self._history[ref_key], dtype=float))
            self._lines[act_key].set_data(t, np.array(self._history[act_key], dtype=float))

        t_max = t[-1]
        t_min = max(0.0, t_max - self._args.history_sec)
        for row in self._axes:
            for axis in row:
                axis.set_xlim(t_min, max(self._args.history_sec, t_max))
                axis.relim()
                axis.autoscale_view(scalex=False, scaley=True)

    def _animation_update(self, _frame):
        status = self._append_sample()
        self._update_axes()
        status_lines = [
            f"att_ref_topic: {self._args.target_attitude_topic}  age={self._age_text(status['att_age_s'])}",
            f"vel_ref_topics: preferred={self._args.target_velocity_topic} age={self._age_text(status['target_local_age_s'])}  fallback={self._args.command_velocity_topic} age={self._age_text(status['cmd_age_s'])}",
            f"actual_topics: pose age={self._age_text(status['pose_age_s'])}  velocity age={self._age_text(status['velocity_age_s'])}  vision age={self._age_text(status['vision_age_s'])}",
        ]
        if self._args.auto_save and self._autosave_initialized:
            status_lines.append(
                f"auto_save: on  csv={self._save_csv_path}  latest_png={self._save_png_latest_path}"
            )
        self._status_text.set_text("\n".join(status_lines))
        self._maybe_save_image()
        return list(self._lines.values()) + [self._status_text]

    def _maybe_save_image(self, force=False):
        if not self._args.auto_save or not self._autosave_initialized or self._figure is None:
            return
        now = time.time()
        interval_s = max(0.2, self._args.save_image_interval_sec)
        if not force and (now - self._last_image_save_wall_time) < interval_s:
            return
        self._last_image_save_wall_time = now
        self._figure.savefig(self._save_png_latest_path, dpi=self._args.save_image_dpi)

    def _save_final_image(self):
        if not self._args.auto_save or not self._autosave_initialized or self._figure is None:
            return
        self._figure.savefig(self._save_png_final_path, dpi=self._args.save_image_dpi)

    def _on_close(self, _event):
        self._close_autosave()

    def _close_autosave(self):
        if self._autosave_closed:
            return
        self._autosave_closed = True
        if self._args.auto_save and self._autosave_initialized:
            try:
                self._maybe_save_image(force=True)
                self._save_final_image()
            finally:
                if self._save_csv_file is not None:
                    self._save_csv_file.flush()
                    self._save_csv_file.close()
                    self._save_csv_file = None

    def run(self):
        self._init_figure()
        interval_ms = max(50, int(1000.0 / max(1.0, self._args.sample_rate_hz)))
        self._animation = FuncAnimation(
            self._figure,
            self._animation_update,
            interval=interval_ms,
            blit=False,
            cache_frame_data=False,
        )
        try:
            plt.show()
        finally:
            self._close_autosave()


def main():
    parser = argparse.ArgumentParser(
        description="Plot PX4 attitude tracking, velocity tracking, and det_maker upper-loop XY error in one window."
    )
    parser.add_argument("--history-sec", type=float, default=20.0, help="Visible time window in seconds.")
    parser.add_argument("--sample-rate-hz", type=float, default=10.0, help="Plot sampling rate in Hz.")
    parser.add_argument("--pose-topic", default="/mavros/local_position/pose")
    parser.add_argument("--velocity-topic", default="/mavros/local_position/velocity_local")
    parser.add_argument("--command-velocity-topic", default="/mavros/setpoint_raw/local")
    parser.add_argument("--target-velocity-topic", default="/mavros/setpoint_raw/target_local")
    parser.add_argument("--target-attitude-topic", default="/mavros/setpoint_raw/target_attitude")
    parser.add_argument("--vision-topic", default="/det_maker/debug/vision")
    parser.add_argument("--auto-save", action="store_true", help="Enable automatic CSV/image saving.")
    parser.add_argument("--save-dir", default="~/my_project/landing_code/src/det_maker/logs/plot_tracking",
                        help="Directory for auto-saved CSV/images.")
    parser.add_argument("--save-prefix", default="tracking", help="Filename prefix for auto-saved files.")
    parser.add_argument("--save-image-interval-sec", type=float, default=2.0,
                        help="Interval for updating latest PNG when --auto-save is enabled.")
    parser.add_argument("--save-image-dpi", type=int, default=140,
                        help="PNG DPI used when --auto-save is enabled.")
    args = parser.parse_args()

    rospy.init_node("det_maker_plot_tracking", anonymous=True)
    plotter = TrackingPlotter(args)
    plotter.run()


if __name__ == "__main__":
    main()
