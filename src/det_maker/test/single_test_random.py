#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
Single-UAV random sortie stability test harness.

Per sortie:
1. Start SITL/MAVROS/sim_rc/vision bridge.
2. Wait for current local pose + GPS, then generate:
   - one random mission waypoint in an annulus [8m, 18m], z=5m
   - one random dock point in a circle of radius 5m around board center (2, 0, 0.01)
3. Write a per-sortie temp config with the random dock GPS and start det_maker.
4. Upload mission: TAKEOFF(5m) -> random waypoint -> random dock waypoint -> LOITER_UNLIM.
5. Wait until the random dock waypoint is reached, then trigger one-key return ('r').
6. Wait for successful landing or recovery prompt.
7. Save summary table and CSV, including random mission/dock points.
"""

import argparse
import csv
import math
import os
import random
import re
import select
import shlex
import shutil
import signal
import subprocess
import sys
import termios
import threading
import time
import tty
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import Callable, List, Optional, Tuple

import rosgraph
import rospy
import yaml
from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import CommandCode, HomePosition, ParamValue, State, StatusText, Waypoint, WaypointList, WaypointReached
from mavros_msgs.srv import CommandBool, ParamSet, SetMode, WaypointClear, WaypointPull, WaypointPush
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import String


AUTONOMY_STATE_RE = re.compile(r"autonomy_state:\s*(\S+)")
LANDED_STATE_RE = re.compile(r"landed_state:\s*(\S+)")
DECISION_PENDING_RE = re.compile(r"decision_pending:\s*([YN])")
RECOVERY_STATUS_RE = re.compile(r"recovery_status:\s*(\S+)")
ARMED_RE = re.compile(r"armed:\s*([YN])")


@dataclass
class RandomSortiePlan:
    mission_x_m: float
    mission_y_m: float
    mission_z_m: float
    dock_x_m: float
    dock_y_m: float
    dock_z_m: float
    dock_lat: float
    dock_lon: float
    dock_alt: float


@dataclass
class SortieResult:
    sortie_index: int
    success: bool
    result: str
    reason: str
    elapsed_s: float
    dx_m: Optional[float]
    dy_m: Optional[float]
    dz_m: Optional[float]
    xy_error_m: Optional[float]
    lc_dx_m: Optional[float]
    lc_dy_m: Optional[float]
    lc_dz_m: Optional[float]
    lc_xy_error_m: Optional[float]
    yaw_error_deg: Optional[float]
    lc_yaw_error_deg: Optional[float]
    mission_x_m: Optional[float]
    mission_y_m: Optional[float]
    mission_z_m: Optional[float]
    dock_x_m: Optional[float]
    dock_y_m: Optional[float]
    dock_z_m: Optional[float]
    dock_lat: Optional[float]
    dock_lon: Optional[float]
    dock_alt: Optional[float]


class ManagedProcess:
    def __init__(self,
                 name: str,
                 cmd: List[str],
                 cwd: Path,
                 log_path: Path,
                 env: Optional[dict] = None):
        self.name = name
        self.cmd = cmd
        self.cwd = cwd
        self.log_path = log_path
        self.env = env
        self.proc: Optional[subprocess.Popen] = None
        self.log_file = None

    def start(self) -> None:
        self.log_path.parent.mkdir(parents=True, exist_ok=True)
        self.log_file = open(self.log_path, "w", encoding="utf-8")
        self.proc = subprocess.Popen(
            self.cmd,
            cwd=str(self.cwd),
            stdout=self.log_file,
            stderr=subprocess.STDOUT,
            preexec_fn=os.setsid,
            text=True,
            env=self.env,
        )

    def alive(self) -> bool:
        return self.proc is not None and self.proc.poll() is None

    def stop(self, gentle_timeout_s: float = 8.0) -> None:
        if self.proc is None:
            return
        if self.proc.poll() is not None:
            if self.log_file is not None and not self.log_file.closed:
                self.log_file.close()
            return

        pid = self.proc.pid
        try:
            os.killpg(os.getpgid(pid), signal.SIGINT)
            self.proc.wait(timeout=gentle_timeout_s)
        except Exception:
            try:
                os.killpg(os.getpgid(pid), signal.SIGTERM)
                self.proc.wait(timeout=5.0)
            except Exception:
                try:
                    os.killpg(os.getpgid(pid), signal.SIGKILL)
                except Exception:
                    pass
                try:
                    self.proc.wait(timeout=3.0)
                except Exception:
                    pass
        finally:
            if self.log_file is not None and not self.log_file.closed:
                self.log_file.close()


class TopicMonitor:
    def __init__(self, uav_model: str, board_model: str):
        self._uav_model = uav_model
        self._board_model = board_model
        self._lock = threading.Lock()
        self._sortie_start_wall = 0.0

        self._current_state: Optional[State] = None
        self._state_connected = False
        self._state_update_wall = 0.0

        self._current_pose: Optional[PoseStamped] = None
        self._pose_update_wall = 0.0

        self._current_gps: Optional[NavSatFix] = None
        self._gps_update_wall = 0.0

        self._current_home: Optional[HomePosition] = None
        self._home_update_wall = 0.0

        self._mission_total = 0
        self._mission_current_seq = 0
        self._mission_reached_seq = -1
        self._mission_update_wall = 0.0
        self._mission_reached_update_wall = 0.0

        self._autonomy_state = ""
        self._landed_state = ""
        self._armed: Optional[bool] = None
        self._flight_update_wall = 0.0

        self._decision_pending = False
        self._recovery_status = ""
        self._control_update_wall = 0.0

        self._uav_pose_xyz: Optional[Tuple[float, float, float]] = None
        self._board_pose_xyz: Optional[Tuple[float, float, float]] = None
        self._land_commit_error: Optional[Tuple[float, float, float, float]] = None
        self._land_commit_yaw_error_deg: Optional[float] = None
        self._uav_yaw_rad: Optional[float] = None
        self._board_yaw_rad: Optional[float] = None
        self._models_update_wall = 0.0
        self._last_statustext = ""
        self._status_update_wall = 0.0
        self._arm_ready_seen = False

        rospy.Subscriber("/mavros/state", State, self._state_cb, queue_size=10)
        rospy.Subscriber("/mavros/local_position/pose", PoseStamped, self._pose_cb, queue_size=10)
        rospy.Subscriber("/mavros/global_position/global", NavSatFix, self._gps_cb, queue_size=10)
        rospy.Subscriber("/mavros/home_position/home", HomePosition, self._home_cb, queue_size=10)
        rospy.Subscriber("/mavros/statustext/recv", StatusText, self._statustext_cb, queue_size=30)
        rospy.Subscriber("/mavros/mission/waypoints", WaypointList, self._wp_cb, queue_size=10)
        rospy.Subscriber("/mavros/mission/reached", WaypointReached, self._wp_reached_cb, queue_size=10)
        rospy.Subscriber("/det_maker/debug/flight", String, self._flight_cb, queue_size=10)
        rospy.Subscriber("/det_maker/debug/control", String, self._control_cb, queue_size=10)
        rospy.Subscriber("/gazebo/model_states", ModelStates, self._models_cb, queue_size=1)

    def begin_sortie(self) -> None:
        now = time.monotonic()
        with self._lock:
            self._sortie_start_wall = now
            self._mission_total = 0
            self._mission_current_seq = 0
            self._mission_reached_seq = -1
            self._autonomy_state = ""
            self._landed_state = ""
            self._decision_pending = False
            self._recovery_status = ""
            self._land_commit_error = None
            self._land_commit_yaw_error_deg = None
            self._last_statustext = ""
            self._status_update_wall = 0.0
            self._arm_ready_seen = False

    def _state_cb(self, msg: State) -> None:
        with self._lock:
            self._current_state = msg
            self._state_connected = bool(msg.connected)
            self._state_update_wall = time.monotonic()

    def _pose_cb(self, msg: PoseStamped) -> None:
        with self._lock:
            self._current_pose = msg
            self._pose_update_wall = time.monotonic()

    def _gps_cb(self, msg: NavSatFix) -> None:
        with self._lock:
            self._current_gps = msg
            self._gps_update_wall = time.monotonic()

    def _home_cb(self, msg: HomePosition) -> None:
        with self._lock:
            self._current_home = msg
            self._home_update_wall = time.monotonic()

    def _statustext_cb(self, msg: StatusText) -> None:
        text = msg.text.strip()
        if not text:
            return
        now = time.monotonic()
        with self._lock:
            self._last_statustext = text
            self._status_update_wall = now
            if "ready for takeoff" in text.lower():
                self._arm_ready_seen = True

    def _wp_cb(self, msg: WaypointList) -> None:
        with self._lock:
            self._mission_total = len(msg.waypoints)
            self._mission_current_seq = int(msg.current_seq)
            self._mission_update_wall = time.monotonic()

    def _wp_reached_cb(self, msg: WaypointReached) -> None:
        with self._lock:
            self._mission_reached_seq = int(msg.wp_seq)
            self._mission_reached_update_wall = time.monotonic()

    def _flight_cb(self, msg: String) -> None:
        autonomy_state = ""
        landed_state = ""
        armed_state = None
        m = AUTONOMY_STATE_RE.search(msg.data)
        if m:
            autonomy_state = m.group(1).strip()
        m = LANDED_STATE_RE.search(msg.data)
        if m:
            landed_state = m.group(1).strip()
        m = ARMED_RE.search(msg.data)
        if m:
            armed_state = m.group(1).strip() == "Y"
        with self._lock:
            prev_autonomy_state = self._autonomy_state
            self._autonomy_state = autonomy_state
            self._landed_state = landed_state
            self._armed = armed_state
            if (
                self._land_commit_error is None
                and autonomy_state == "LandCommit"
                and prev_autonomy_state != "LandCommit"
            ):
                self._land_commit_error = self._compute_center_error_locked()
                self._land_commit_yaw_error_deg = self._compute_yaw_error_deg_locked()
            self._flight_update_wall = time.monotonic()

    def _control_cb(self, msg: String) -> None:
        decision_pending = False
        recovery_status = ""
        m = DECISION_PENDING_RE.search(msg.data)
        if m:
            decision_pending = m.group(1).strip() == "Y"
        m = RECOVERY_STATUS_RE.search(msg.data)
        if m:
            recovery_status = m.group(1).strip()
        with self._lock:
            self._decision_pending = decision_pending
            self._recovery_status = recovery_status
            self._control_update_wall = time.monotonic()

    def _models_cb(self, msg: ModelStates) -> None:
        uav_pose_xyz = None
        board_pose_xyz = None
        uav_yaw_rad = None
        board_yaw_rad = None
        try:
            uav_index = msg.name.index(self._uav_model)
            p = msg.pose[uav_index].position
            uav_pose_xyz = (p.x, p.y, p.z)
            q = msg.pose[uav_index].orientation
            uav_yaw_rad = self._quat_to_yaw(q.x, q.y, q.z, q.w)
        except ValueError:
            pass
        try:
            board_index = msg.name.index(self._board_model)
            p = msg.pose[board_index].position
            board_pose_xyz = (p.x, p.y, p.z)
            q = msg.pose[board_index].orientation
            board_yaw_rad = self._quat_to_yaw(q.x, q.y, q.z, q.w)
        except ValueError:
            pass
        with self._lock:
            self._uav_pose_xyz = uav_pose_xyz
            self._board_pose_xyz = board_pose_xyz
            self._uav_yaw_rad = uav_yaw_rad
            self._board_yaw_rad = board_yaw_rad
            self._models_update_wall = time.monotonic()

    def nav_reference_ready(self) -> bool:
        with self._lock:
            return (
                self._state_connected and
                self._current_pose is not None and
                self._current_gps is not None and
                self._uav_pose_xyz is not None and
                self._board_pose_xyz is not None
            )

    def ready_for_sortie(self) -> bool:
        with self._lock:
            start = self._sortie_start_wall
            return (
                self._state_connected and
                self._state_update_wall > start and
                self._flight_update_wall > start and
                self._control_update_wall > start and
                self._models_update_wall > start
            )

    def arm_ready_seen(self) -> bool:
        with self._lock:
            return self._arm_ready_seen

    def last_statustext(self) -> str:
        with self._lock:
            return self._last_statustext

    def snapshot_nav(self) -> Tuple[Optional[State], Optional[PoseStamped], Optional[NavSatFix], Optional[HomePosition]]:
        with self._lock:
            return self._current_state, self._current_pose, self._current_gps, self._current_home

    def final_waypoint_reached(self) -> bool:
        with self._lock:
            start = self._sortie_start_wall
            if self._mission_total <= 0:
                return False
            # Mission layout is fixed:
            #   0: TAKEOFF
            #   1: random mission NAV_WAYPOINT
            #   2: random dock NAV_WAYPOINT
            #   3: LOITER_UNLIM at the same dock point
            # We need to trigger return only after waypoint 2 is actually reached.
            target_seq = max(0, self._mission_total - 2)
            return (
                self._mission_reached_update_wall > start and
                self._mission_reached_seq >= target_seq
            )

    def mission_progress(self) -> Tuple[int, int, int]:
        with self._lock:
            return self._mission_current_seq, self._mission_total, self._mission_reached_seq

    def autonomy_state(self) -> str:
        with self._lock:
            return self._autonomy_state

    def landing_failed_prompt(self) -> bool:
        with self._lock:
            return self._decision_pending

    def recovery_status(self) -> str:
        with self._lock:
            return self._recovery_status

    def landing_success(self) -> bool:
        with self._lock:
            autonomy = self._autonomy_state
            landed = self._landed_state
            armed = self._armed
        if autonomy == "Landed" or (autonomy == "LandCommit" and landed == "ON_GROUND"):
            return True
        if landed == "ON_GROUND" and armed is False:
            return True
        return False

    def current_center_error(self) -> Tuple[Optional[float], Optional[float], Optional[float], Optional[float]]:
        with self._lock:
            return self._compute_center_error_locked()

    def land_commit_center_error(self) -> Tuple[Optional[float], Optional[float], Optional[float], Optional[float]]:
        with self._lock:
            if self._land_commit_error is None:
                return None, None, None, None
            return self._land_commit_error

    def current_yaw_error_deg(self) -> Optional[float]:
        with self._lock:
            return self._compute_yaw_error_deg_locked()

    def land_commit_yaw_error_deg(self) -> Optional[float]:
        with self._lock:
            return self._land_commit_yaw_error_deg

    def _compute_center_error_locked(self) -> Tuple[Optional[float], Optional[float], Optional[float], Optional[float]]:
        uav_xyz = self._uav_pose_xyz
        board_xyz = self._board_pose_xyz
        if uav_xyz is None or board_xyz is None:
            return None, None, None, None
        dx = uav_xyz[0] - board_xyz[0]
        dy = uav_xyz[1] - board_xyz[1]
        dz = uav_xyz[2] - board_xyz[2]
        xy = math.hypot(dx, dy)
        return dx, dy, dz, xy

    def _compute_yaw_error_deg_locked(self) -> Optional[float]:
        if self._uav_yaw_rad is None or self._board_yaw_rad is None:
            return None
        diff = self._wrap_pi(self._uav_yaw_rad - self._board_yaw_rad)
        return abs(math.degrees(diff))

    @staticmethod
    def _quat_to_yaw(x: float, y: float, z: float, w: float) -> float:
        siny_cosp = 2.0 * (w * z + x * y)
        cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
        return math.atan2(siny_cosp, cosy_cosp)

    @staticmethod
    def _wrap_pi(angle_rad: float) -> float:
        return math.atan2(math.sin(angle_rad), math.cos(angle_rad))


class RandomMissionCommander:
    def __init__(self, mission_speed_mps: float, waypoint_hold_s: float, waypoint_accept_radius_m: float):
        self.mission_speed_mps = float(mission_speed_mps)
        self.waypoint_hold_s = float(waypoint_hold_s)
        self.waypoint_accept_radius_m = float(waypoint_accept_radius_m)
        rospy.wait_for_service("/mavros/mission/clear")
        rospy.wait_for_service("/mavros/mission/push")
        rospy.wait_for_service("/mavros/set_mode")
        rospy.wait_for_service("/mavros/cmd/arming")
        rospy.wait_for_service("/mavros/param/set")
        self.clear_client = rospy.ServiceProxy("/mavros/mission/clear", WaypointClear)
        self.push_client = rospy.ServiceProxy("/mavros/mission/push", WaypointPush)
        self.set_mode_client = rospy.ServiceProxy("/mavros/set_mode", SetMode)
        self.arming_client = rospy.ServiceProxy("/mavros/cmd/arming", CommandBool)
        self.param_set_client = rospy.ServiceProxy("/mavros/param/set", ParamSet)

    @staticmethod
    def _local_to_global(target_x_m: float,
                         target_y_m: float,
                         ref_local_x_m: float,
                         ref_local_y_m: float,
                         ref_lat_deg: float,
                         ref_lon_deg: float) -> Tuple[float, float]:
        delta_east_m = target_x_m - ref_local_x_m
        delta_north_m = target_y_m - ref_local_y_m
        earth_radius_m = 6378137.0
        lat_rad = math.radians(ref_lat_deg)
        d_lat = delta_north_m / earth_radius_m
        d_lon = delta_east_m / max(1e-6, earth_radius_m * math.cos(lat_rad))
        return ref_lat_deg + math.degrees(d_lat), ref_lon_deg + math.degrees(d_lon)

    def _set_px4_param_real(self, param_id: str, value: float) -> None:
        req = ParamValue()
        req.integer = 0
        req.real = float(value)
        resp = self.param_set_client(param_id=param_id, value=req)
        if not resp.success:
            raise rospy.ROSException(f"Failed to set PX4 param {param_id}={value}")

    def apply_mission_speed(self) -> None:
        speed = max(0.2, self.mission_speed_mps)
        params = [
            ("MPC_XY_CRUISE", speed),
            ("MPC_XY_VEL_MAX", max(speed + 0.3, 1.0)),
        ]
        for param_id, value in params:
            applied = False
            last_error = ""
            for _ in range(5):
                try:
                    self._set_px4_param_real(param_id, value)
                    applied = True
                    break
                except Exception as exc:  # pylint: disable=broad-except
                    last_error = str(exc)
                    rospy.sleep(0.5)
            if not applied:
                rospy.logwarn(
                    "Failed to set PX4 param %s=%.3f after retries, continue with existing value (%s)",
                    param_id,
                    value,
                    last_error,
                )

    def upload_and_start(self,
                         plan: RandomSortiePlan,
                         current_state: Optional[State],
                         current_pose: PoseStamped,
                         current_gps: NavSatFix,
                         takeoff_height_m: float,
                         monitor: Optional[TopicMonitor],
                         arm_timeout_s: float,
                         arm_retry_interval_s: float,
                         quit_checker: Optional[Callable[[], None]] = None) -> None:
        ref_x = current_pose.pose.position.x
        ref_y = current_pose.pose.position.y
        ref_z = current_pose.pose.position.z
        ref_lat = current_gps.latitude
        ref_lon = current_gps.longitude

        self.apply_mission_speed()

        wp_lat, wp_lon = self._local_to_global(plan.mission_x_m, plan.mission_y_m, ref_x, ref_y, ref_lat, ref_lon)
        dock_lat, dock_lon = self._local_to_global(plan.dock_x_m, plan.dock_y_m, ref_x, ref_y, ref_lat, ref_lon)

        mission: List[Waypoint] = []

        takeoff_wp = Waypoint()
        takeoff_wp.frame = Waypoint.FRAME_GLOBAL_REL_ALT
        takeoff_wp.command = CommandCode.NAV_TAKEOFF
        takeoff_wp.is_current = True
        takeoff_wp.autocontinue = True
        takeoff_wp.param4 = float("nan")
        takeoff_wp.x_lat = ref_lat
        takeoff_wp.y_long = ref_lon
        takeoff_wp.z_alt = float(takeoff_height_m)
        mission.append(takeoff_wp)

        point_wp = Waypoint()
        point_wp.frame = Waypoint.FRAME_GLOBAL_REL_ALT
        point_wp.command = CommandCode.NAV_WAYPOINT
        point_wp.is_current = False
        point_wp.autocontinue = True
        point_wp.param1 = self.waypoint_hold_s
        point_wp.param2 = self.waypoint_accept_radius_m
        point_wp.param4 = float("nan")
        point_wp.x_lat = wp_lat
        point_wp.y_long = wp_lon
        point_wp.z_alt = plan.mission_z_m
        mission.append(point_wp)

        dock_wp = Waypoint()
        dock_wp.frame = Waypoint.FRAME_GLOBAL_REL_ALT
        dock_wp.command = CommandCode.NAV_WAYPOINT
        dock_wp.is_current = False
        dock_wp.autocontinue = True
        dock_wp.param1 = 0.5
        dock_wp.param2 = max(0.6, self.waypoint_accept_radius_m)
        dock_wp.param4 = float("nan")
        dock_wp.x_lat = dock_lat
        dock_wp.y_long = dock_lon
        dock_wp.z_alt = plan.mission_z_m
        mission.append(dock_wp)

        hold_wp = Waypoint()
        hold_wp.frame = Waypoint.FRAME_GLOBAL_REL_ALT
        hold_wp.command = CommandCode.NAV_LOITER_UNLIM
        hold_wp.is_current = False
        hold_wp.autocontinue = False
        hold_wp.param4 = float("nan")
        hold_wp.x_lat = dock_lat
        hold_wp.y_long = dock_lon
        hold_wp.z_alt = plan.mission_z_m
        mission.append(hold_wp)

        clear_resp = self.clear_client()
        if not clear_resp.success:
            raise rospy.ROSException("Failed to clear previous mission.")

        push_resp = self.push_client(start_index=0, waypoints=mission)
        if not push_resp.success:
            raise rospy.ROSException(f"Mission upload failed, transferred={push_resp.wp_transfered}.")

        if current_state is None or not current_state.armed:
            retry_interval = max(0.2, float(arm_retry_interval_s))
            timeout_s = max(retry_interval, float(arm_timeout_s))
            arm_deadline = time.monotonic() + timeout_s
            observed_ready = False
            last_reason = ""

            # Prefer waiting for PX4 explicit arm-ready signal before sending arm command.
            # Fallback to arm attempts near timeout in case statustext stream is delayed.
            prewait_deadline = time.monotonic() + timeout_s * 0.6
            while monitor is not None and time.monotonic() < prewait_deadline:
                if quit_checker is not None:
                    quit_checker()
                if monitor.arm_ready_seen():
                    observed_ready = True
                    break
                time.sleep(min(0.25, retry_interval))

            while time.monotonic() < arm_deadline:
                if quit_checker is not None:
                    quit_checker()
                if monitor is not None and monitor.arm_ready_seen():
                    observed_ready = True
                try:
                    arm_resp = self.arming_client(True)
                except Exception as exc:  # pylint: disable=broad-except
                    arm_resp = None
                    last_reason = str(exc)
                if arm_resp is not None and arm_resp.success:
                    break
                if monitor is not None:
                    st = monitor.last_statustext()
                    if st:
                        last_reason = st
                if arm_resp is not None and not arm_resp.success and not last_reason:
                    last_reason = "arm service returned success=false"
                time.sleep(retry_interval)
            else:
                ready_note = "observed" if observed_ready else "not_observed"
                detail = last_reason if last_reason else "no_statustext"
                raise rospy.ROSException(
                    f"Failed to arm vehicle within {timeout_s:.1f}s (ready_for_takeoff={ready_note}, last_statustext={detail})."
                )

        rospy.sleep(0.5)
        mode_resp = self.set_mode_client(base_mode=0, custom_mode="AUTO.MISSION")
        if not mode_resp.mode_sent:
            raise rospy.ROSException("Failed to request AUTO.MISSION.")

        rospy.loginfo(
            "Random mission uploaded: takeoff=%.2fm mission_local=(%.2f, %.2f, %.2f) dock_local=(%.2f, %.2f, %.2f) ref_local=(%.2f, %.2f, %.2f)",
            takeoff_height_m,
            plan.mission_x_m,
            plan.mission_y_m,
            plan.mission_z_m,
            plan.dock_x_m,
            plan.dock_y_m,
            plan.dock_z_m,
            ref_x,
            ref_y,
            ref_z,
        )


class UserQuitRequested(Exception):
    """Raised when user requests graceful quit via keyboard hotkey."""


class SingleRandomStabilityTester:
    def __init__(self, args: argparse.Namespace):
        self.args = args
        self.project_dir = Path(__file__).resolve().parents[1]
        self.workspace_dir = self.project_dir.parents[1]
        self.base_config = Path(self.args.base_config).resolve()
        if not self.base_config.exists():
            raise RuntimeError(f"Base config not found: {self.base_config}")
        self.world_file = Path(self.args.world_file).resolve()
        if not self.world_file.exists():
            raise RuntimeError(f"World file not found: {self.world_file}")

        if self.args.output_dir:
            self.output_dir = Path(self.args.output_dir).resolve()
        else:
            stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
            self.output_dir = self.project_dir / "test" / "results" / f"single_random_{stamp}"
        self.output_dir.mkdir(parents=True, exist_ok=True)

        self._rand = random.Random()
        if self.args.seed is not None:
            self._rand.seed(int(self.args.seed))

        self.ros_master_port = int(self.args.ros_master_port)
        self.ros_master_uri = f"http://127.0.0.1:{self.ros_master_port}"
        self._child_env = os.environ.copy()
        self._child_env["ROS_MASTER_URI"] = self.ros_master_uri
        self._child_env["ROS_HOSTNAME"] = "127.0.0.1"
        self._child_env["ROS_IP"] = "127.0.0.1"
        if bool(self.args.headless):
            self._child_env["HEADLESS"] = "1"
        else:
            self._child_env.pop("HEADLESS", None)
        os.environ["ROS_MASTER_URI"] = self.ros_master_uri
        os.environ["ROS_HOSTNAME"] = "127.0.0.1"
        os.environ["ROS_IP"] = "127.0.0.1"

        self._roscore_proc: Optional[ManagedProcess] = None
        self._owns_roscore = False
        self._stack_processes: List[ManagedProcess] = []
        self._monitor: Optional[TopicMonitor] = None
        self._command_pub = None
        self._mission_pull_client = None
        self._mission_pull_thread: Optional[threading.Thread] = None
        self._mission_pull_active = False
        self._mission_commander: Optional[RandomMissionCommander] = None
        self._cleanup_done = False
        self._stdin_termios = None
        self._stdin_hotkey_enabled = False
        self._quit_requested = False
        if sys.stdin.isatty():
            try:
                self._stdin_termios = termios.tcgetattr(sys.stdin.fileno())
            except Exception:
                self._stdin_termios = None

    def log(self, msg: str) -> None:
        now = datetime.now().strftime("%H:%M:%S")
        print(f"[{now}] {msg}", flush=True)

    def _source_chain(self) -> str:
        return " && ".join([
            "source /opt/ros/noetic/setup.bash",
            f"source {shlex.quote(str(self.workspace_dir / 'devel' / 'setup.bash'))}",
            f"source {shlex.quote(str(self.project_dir / 'tools' / 'ros_local_env.sh'))}",
        ])

    def _bash_cmd(self, command: str) -> List[str]:
        return ["bash", "-lc", f"{self._source_chain()} && {command}"]

    def _wait_until(self, name: str, timeout_s: float, predicate, sleep_s: float = 0.2) -> None:
        start = time.monotonic()
        while True:
            self._poll_quit_hotkey()
            if predicate():
                return
            if rospy.is_shutdown():
                raise RuntimeError(f"ROS shutdown while waiting for {name}")
            if time.monotonic() - start > timeout_s:
                raise TimeoutError(f"Timeout waiting for {name} ({timeout_s:.1f}s)")
            time.sleep(sleep_s)

    def _sleep_with_quit_poll(self, duration_s: float, step_s: float = 0.1) -> None:
        end_t = time.monotonic() + max(0.0, duration_s)
        while time.monotonic() < end_t:
            self._poll_quit_hotkey()
            time.sleep(min(step_s, max(0.0, end_t - time.monotonic())))

    def _enable_stdin_hotkey(self) -> None:
        if self._stdin_hotkey_enabled:
            return
        if self._stdin_termios is None or not sys.stdin.isatty():
            self.log("Hotkey disabled: current session is not an interactive TTY, 'q' cannot be captured.")
            return
        try:
            tty.setcbreak(sys.stdin.fileno())
            self._stdin_hotkey_enabled = True
            self.log("Hotkey enabled: press 'q' to stop after current cleanup and print summary.")
        except Exception:
            self._stdin_hotkey_enabled = False

    def _poll_quit_hotkey(self) -> None:
        if self._quit_requested:
            raise UserQuitRequested()
        if not self._stdin_hotkey_enabled or not sys.stdin.isatty():
            return
        try:
            readable, _, _ = select.select([sys.stdin], [], [], 0.0)
        except Exception:
            return
        if not readable:
            return
        try:
            data = sys.stdin.read(1)
        except Exception:
            data = ""
        if data and data.lower() == "q":
            self._quit_requested = True
            self.log("Detected 'q' hotkey, stopping gracefully after current cleanup...")
            raise UserQuitRequested()

    def ensure_xdotool(self) -> None:
        if self.args.return_trigger == "topic":
            return
        if self.args.return_trigger == "window":
            if bool(self.args.headless):
                raise RuntimeError("return-trigger=window is incompatible with --headless.")
            if shutil.which("xdotool") is None:
                raise RuntimeError("xdotool is not installed.")
            if not os.environ.get("DISPLAY"):
                raise RuntimeError("DISPLAY is not set for GUI key injection.")

    def ensure_ros_master(self) -> None:
        if rosgraph.is_master_online():
            self.log(f"ROS master already online at {self.ros_master_uri}, reusing.")
            return
        proc = ManagedProcess(
            name="roscore",
            cmd=["roscore", "-p", str(self.ros_master_port)],
            cwd=self.project_dir,
            log_path=self.output_dir / "roscore.log",
            env=self._child_env,
        )
        self.log(f"Starting roscore at {self.ros_master_uri} ...")
        proc.start()
        self._roscore_proc = proc
        self._owns_roscore = True
        self._wait_until("roscore", 20.0, rosgraph.is_master_online)
        self.log("roscore is ready.")

    def init_ros(self) -> None:
        if not rospy.core.is_initialized():
            rospy.init_node("single_test_random", anonymous=False, disable_signals=True)
        self._monitor = TopicMonitor(self.args.uav_model, self.args.board_model)
        self._command_pub = rospy.Publisher("/det_maker/command", String, queue_size=5)
        self._ensure_mission_pull_client(timeout_s=2.0, log_if_missing=True)

    def _ensure_mission_pull_client(self, timeout_s: float, log_if_missing: bool) -> bool:
        if self._mission_pull_client is not None:
            return True
        try:
            rospy.wait_for_service("/mavros/mission/pull", timeout=timeout_s)
            self._mission_pull_client = rospy.ServiceProxy("/mavros/mission/pull", WaypointPull)
            self.log("Connected /mavros/mission/pull service.")
            return True
        except Exception as exc:  # pylint: disable=broad-except
            if log_if_missing:
                self.log(f"Warning: /mavros/mission/pull unavailable ({exc})")
            return False

    def _mission_pull_loop(self) -> None:
        while self._mission_pull_active and not rospy.is_shutdown():
            try:
                if self._mission_pull_client is not None:
                    self._mission_pull_client()
            except Exception:
                pass
            time.sleep(0.8)

    def start_mission_waypoint_refresh(self) -> None:
        if self._mission_pull_active:
            return
        if not self._ensure_mission_pull_client(timeout_s=6.0, log_if_missing=True):
            return
        self._mission_pull_active = True
        self._mission_pull_thread = threading.Thread(target=self._mission_pull_loop, daemon=True)
        self._mission_pull_thread.start()

    def stop_mission_waypoint_refresh(self) -> None:
        if not self._mission_pull_active:
            return
        self._mission_pull_active = False
        if self._mission_pull_thread is not None:
            self._mission_pull_thread.join(timeout=2.0)
        self._mission_pull_thread = None

    @staticmethod
    def _local_to_global(target_x_m: float,
                         target_y_m: float,
                         ref_local_x_m: float,
                         ref_local_y_m: float,
                         ref_lat_deg: float,
                         ref_lon_deg: float) -> Tuple[float, float]:
        delta_east_m = target_x_m - ref_local_x_m
        delta_north_m = target_y_m - ref_local_y_m
        earth_radius_m = 6378137.0
        lat_rad = math.radians(ref_lat_deg)
        d_lat = delta_north_m / earth_radius_m
        d_lon = delta_east_m / max(1e-6, earth_radius_m * math.cos(lat_rad))
        return ref_lat_deg + math.degrees(d_lat), ref_lon_deg + math.degrees(d_lon)

    def _random_point_annulus(self, r_min: float, r_max: float) -> Tuple[float, float]:
        radius = math.sqrt(self._rand.uniform(r_min * r_min, r_max * r_max))
        angle = self._rand.uniform(-math.pi, math.pi)
        return radius * math.cos(angle), radius * math.sin(angle)

    def _random_point_circle(self, center_x: float, center_y: float, radius: float) -> Tuple[float, float]:
        radial = math.sqrt(self._rand.uniform(0.0, radius * radius))
        angle = self._rand.uniform(-math.pi, math.pi)
        return center_x + radial * math.cos(angle), center_y + radial * math.sin(angle)

    def _point_in_test_area(self, x_m: float, y_m: float) -> bool:
        half = 0.5 * float(self.args.test_area_size_m)
        return (-half <= x_m <= half) and (-half <= y_m <= half)

    def build_sortie_plan(self) -> RandomSortiePlan:
        if self._monitor is None:
            raise RuntimeError("Topic monitor is not initialized.")
        current_state, current_pose, current_gps, _ = self._monitor.snapshot_nav()
        if current_state is None or current_pose is None or current_gps is None:
            raise RuntimeError("Missing pose/GPS/state for random plan generation.")

        mission_x = 0.0
        mission_y = 0.0
        for _ in range(1000):
            cand_x, cand_y = self._random_point_annulus(
                float(self.args.mission_radius_min_m),
                float(self.args.mission_radius_max_m),
            )
            if self._point_in_test_area(cand_x, cand_y):
                mission_x, mission_y = cand_x, cand_y
                break
        else:
            raise RuntimeError(
                "Failed to sample mission point inside test area. "
                "Increase --test-area-size-m or reduce mission radius range."
            )
        mission_z = float(self.args.takeoff_height_m)

        dock_x = 0.0
        dock_y = 0.0
        for _ in range(1000):
            cand_x, cand_y = self._random_point_circle(
                float(self.args.board_center_x_m),
                float(self.args.board_center_y_m),
                float(self.args.dock_radius_m),
            )
            if self._point_in_test_area(cand_x, cand_y):
                dock_x, dock_y = cand_x, cand_y
                break
        else:
            raise RuntimeError(
                "Failed to sample dock point inside test area. "
                "Increase --test-area-size-m or reduce dock radius."
            )
        dock_z = float(self.args.board_center_z_m)

        dock_lat, dock_lon = self._local_to_global(
            dock_x,
            dock_y,
            current_pose.pose.position.x,
            current_pose.pose.position.y,
            current_gps.latitude,
            current_gps.longitude,
        )
        dock_alt = current_gps.altitude + (dock_z - current_pose.pose.position.z)

        return RandomSortiePlan(
            mission_x_m=mission_x,
            mission_y_m=mission_y,
            mission_z_m=mission_z,
            dock_x_m=dock_x,
            dock_y_m=dock_y,
            dock_z_m=dock_z,
            dock_lat=dock_lat,
            dock_lon=dock_lon,
            dock_alt=dock_alt,
        )

    def write_sortie_config(self, sortie_dir: Path, plan: RandomSortiePlan) -> Path:
        with open(self.base_config, "r", encoding="utf-8") as f:
            config = yaml.safe_load(f)
        params = config.setdefault("parameters", {})
        params["show_debug_window"] = not bool(self.args.headless)
        params["return_flight_mode"] = "AUTO.MISSION"
        params["dock_lat"] = float(plan.dock_lat)
        params["dock_lon"] = float(plan.dock_lon)
        params["dock_alt"] = float(plan.dock_alt)
        params["allow_auto_capture_dock_from_gps"] = False
        params["mission_final_waypoint_max_distance_to_dock_m"] = float(
            max(
                float(params.get("mission_final_waypoint_max_distance_to_dock_m", 0.0)),
                float(self.args.mission_final_waypoint_max_distance_to_dock_m),
            )
        )
        config_path = sortie_dir / "random_config.yaml"
        with open(config_path, "w", encoding="utf-8") as f:
            yaml.safe_dump(config, f, sort_keys=False)
        return config_path

    def _start_process(self, name: str, cmd: List[str], sortie_dir: Path, env: Optional[dict] = None) -> None:
        proc = ManagedProcess(
            name=name,
            cmd=cmd,
            cwd=self.project_dir,
            log_path=sortie_dir / f"{name}.log",
            env=self._child_env if env is None else env,
        )
        self.log(f"Starting {name}...")
        proc.start()
        self._stack_processes.append(proc)

    def start_stack(self, sortie_index: int) -> Tuple[Path, RandomSortiePlan]:
        if self._monitor is None:
            raise RuntimeError("Topic monitor is not initialized.")
        sortie_dir = self.output_dir / f"sortie_{sortie_index:03d}"
        sortie_dir.mkdir(parents=True, exist_ok=True)
        self._stack_processes = []

        pre_stack = [
            ("sitl", ["bash", str(self.project_dir / "sh" / "2.sh")]),
            ("mavros", ["bash", str(self.project_dir / "sh" / "1.sh")]),
            ("sim_rc", self._bash_cmd(f"python3 {shlex.quote(str(self.project_dir / 'scripts' / 'sim_rc.py'))}")),
            ("vision_bridge", ["bash", str(self.project_dir / "sh" / "6.sh")]),
        ]
        sitl_env = dict(self._child_env)
        sitl_env["LANDING_WORLD_FILE"] = str(self.world_file)
        for name, cmd in pre_stack:
            proc_env = sitl_env if name == "sitl" else None
            self._start_process(name, cmd, sortie_dir, env=proc_env)
            time.sleep(2.0)

        self.log("Waiting for MAVROS pose/GPS/model states before planning random sortie...")
        self._wait_until("nav planning reference", self.args.startup_timeout_s, self._monitor.nav_reference_ready)

        plan = self.build_sortie_plan()
        config_path = self.write_sortie_config(sortie_dir, plan)
        self.log(
            "Random sortie generated: mission_local=(%.2f, %.2f, %.2f) dock_local=(%.2f, %.2f, %.2f)"
            % (
                plan.mission_x_m,
                plan.mission_y_m,
                plan.mission_z_m,
                plan.dock_x_m,
                plan.dock_y_m,
                plan.dock_z_m,
            )
        )

        det_cmd = self._bash_cmd(
            f"rosparam load {shlex.quote(str(config_path))} / && rosrun det_maker det_maker_node"
        )
        self._start_process("det_maker", det_cmd, sortie_dir)

        self._monitor.begin_sortie()
        self.log("Waiting det_maker debug topics and model states ready...")
        self._wait_until("stack readiness", self.args.startup_timeout_s, self._monitor.ready_for_sortie)

        mode = rospy.get_param("/parameters/return_flight_mode", "")
        if mode != "AUTO.MISSION":
            raise RuntimeError(f"/parameters/return_flight_mode is '{mode}', expected 'AUTO.MISSION'.")
        return sortie_dir, plan

    def stop_stack(self) -> None:
        for proc in reversed(self._stack_processes):
            self.log(f"Stopping {proc.name}...")
            try:
                proc.stop()
            except Exception as exc:  # pylint: disable=broad-except
                self.log(f"Warning: failed to stop {proc.name}: {exc}")
        self._stack_processes = []

    def stop_roscore_if_owned(self) -> None:
        if self._owns_roscore and self._roscore_proc is not None:
            self.log("Stopping roscore...")
            try:
                self._roscore_proc.stop()
            except Exception as exc:  # pylint: disable=broad-except
                self.log(f"Warning: failed to stop roscore cleanly: {exc}")
            self._roscore_proc = None
            self._owns_roscore = False

    def _force_kill_residual_processes(self) -> None:
        patterns = [
            r"/sh/2\.sh",
            r"/sh/1\.sh",
            r"sim_rc\.py",
            r"vision_pose_bridge\.py",
            r"offboard_keyboard\.py",
            r"det_maker_node",
            r"mavros_node",
            r"rosmaster --core",
            r"roscore",
            r"gzserver",
            r"gzclient",
            r"px4_sitl_default/bin/px4",
            r"sitl_run\.sh",
        ]
        for pattern in patterns:
            try:
                subprocess.run(["pkill", "-9", "-f", pattern], check=False)
            except Exception:
                pass

    def _restore_terminal(self) -> None:
        try:
            if self._stdin_termios is not None and sys.stdin.isatty():
                termios.tcsetattr(sys.stdin.fileno(), termios.TCSADRAIN, self._stdin_termios)
        except Exception:
            pass
        try:
            subprocess.run(["stty", "sane"], check=False)
        except Exception:
            pass

    def _cleanup_after_interrupt_or_exit(self) -> None:
        if self._cleanup_done:
            return
        self._cleanup_done = True
        try:
            self.stop_mission_waypoint_refresh()
        except Exception:
            pass
        try:
            self.stop_stack()
        except Exception:
            pass
        try:
            self.stop_roscore_if_owned()
        except Exception:
            pass
        self._force_kill_residual_processes()
        self._restore_terminal()

    def run_random_mission(self, plan: RandomSortiePlan) -> None:
        if self._monitor is None:
            raise RuntimeError("Topic monitor is not initialized.")
        current_state, current_pose, current_gps, _ = self._monitor.snapshot_nav()
        if current_pose is None or current_gps is None:
            raise RuntimeError("Pose/GPS unavailable before random mission upload.")
        if self._mission_commander is None:
            self._mission_commander = RandomMissionCommander(
                mission_speed_mps=self.args.mission_speed_mps,
                waypoint_hold_s=self.args.waypoint_hold_s,
                waypoint_accept_radius_m=self.args.waypoint_accept_radius_m,
            )
        self._mission_commander.upload_and_start(
            plan=plan,
            current_state=current_state,
            current_pose=current_pose,
            current_gps=current_gps,
            takeoff_height_m=self.args.takeoff_height_m,
            monitor=self._monitor,
            arm_timeout_s=self.args.arm_timeout_s,
            arm_retry_interval_s=self.args.arm_retry_interval_s,
            quit_checker=self._poll_quit_hotkey,
        )

    def wait_final_waypoint(self) -> None:
        if self._monitor is None:
            raise RuntimeError("Topic monitor is not initialized.")
        self.log("Waiting for random mission final waypoint...")
        start = time.monotonic()
        last_log = 0.0
        while True:
            self._poll_quit_hotkey()
            if rospy.is_shutdown():
                raise RuntimeError("ROS shutdown while waiting final waypoint.")
            if self._monitor.final_waypoint_reached():
                seq, total, reached = self._monitor.mission_progress()
                self.log(f"Target waypoint reached (current_seq={seq}, total={total}, reached_seq={reached}).")
                return
            elapsed = time.monotonic() - start
            if elapsed > self.args.to_final_timeout_s:
                seq, total, reached = self._monitor.mission_progress()
                raise TimeoutError(
                    f"Timeout waiting final waypoint ({self.args.to_final_timeout_s:.1f}s), "
                    f"current_seq={seq}, total={total}, reached_seq={reached}."
                )
            if elapsed - last_log >= 5.0:
                seq, total, reached = self._monitor.mission_progress()
                self.log(f"Mission progress: current_seq={seq}, total={total}, reached_seq={reached}")
                last_log = elapsed
            time.sleep(0.2)

    def send_return_key_r(self) -> None:
        self._poll_quit_hotkey()
        if self.args.return_trigger in ("auto", "topic"):
            if self._command_pub is None:
                raise RuntimeError("Command publisher is not initialized.")
            self.log("Publishing /det_maker/command=return_home ...")
            msg = String(data="return_home")
            for _ in range(8):
                self._poll_quit_hotkey()
                self._command_pub.publish(msg)
                time.sleep(0.12)
            if self.args.return_trigger == "topic":
                return
            if self._monitor is not None:
                start = time.monotonic()
                while time.monotonic() - start < 8.0:
                    self._poll_quit_hotkey()
                    state = self._monitor.autonomy_state()
                    if state and state != "Idle":
                        self.log(f"Return command accepted via topic, autonomy_state={state}.")
                        return
                    time.sleep(0.2)
            if bool(self.args.headless):
                self.log("Headless mode: keep waiting for return result after topic trigger.")
                return
            self.log("Topic trigger not observed quickly, fallback to window key injection.")

        if shutil.which("xdotool") is None:
            raise RuntimeError("xdotool is not installed for GUI key injection.")
        if not os.environ.get("DISPLAY"):
            raise RuntimeError("DISPLAY is not set for GUI key injection.")

        deadline = time.monotonic() + self.args.key_send_timeout_s
        window_id = ""

        def pick_window_id(search_args: List[str]) -> str:
            probe = subprocess.run(search_args, capture_output=True, text=True, check=False)
            if probe.returncode != 0 or not probe.stdout.strip():
                return ""
            return probe.stdout.strip().splitlines()[0].strip()

        while time.monotonic() < deadline:
            self._poll_quit_hotkey()
            window_id = pick_window_id(["xdotool", "search", "--name", self.args.window_name])
            if window_id:
                break
            window_id = pick_window_id(["xdotool", "search", "--name", "ArUco|aruco|OpenCV|Track"])
            if window_id:
                break
            pid_probe = subprocess.run(["pgrep", "-f", "det_maker_node"], capture_output=True, text=True, check=False)
            if pid_probe.returncode == 0 and pid_probe.stdout.strip():
                for pid in pid_probe.stdout.strip().splitlines():
                    pid = pid.strip()
                    if not pid:
                        continue
                    window_id = pick_window_id(["xdotool", "search", "--pid", pid])
                    if window_id:
                        break
                if window_id:
                    break
            time.sleep(0.2)

        if not window_id:
            raise RuntimeError(
                f"Could not find det_maker window ('{self.args.window_name}') within {self.args.key_send_timeout_s:.1f}s."
            )

        subprocess.run(["xdotool", "windowactivate", "--sync", window_id], check=False)
        send = subprocess.run(["xdotool", "key", "--window", window_id, "--clearmodifiers", "r"], check=False)
        if send.returncode != 0:
            raise RuntimeError("Failed to inject key 'r' using xdotool.")

    def wait_sortie_result(self, sortie_index: int, plan: RandomSortiePlan) -> SortieResult:
        if self._monitor is None:
            raise RuntimeError("Topic monitor is not initialized.")
        self.start_mission_waypoint_refresh()
        start = time.monotonic()
        last_log = 0.0
        try:
            while True:
                self._poll_quit_hotkey()
                if rospy.is_shutdown():
                    raise RuntimeError("ROS shutdown while waiting landing result.")
                if self._monitor.landing_failed_prompt():
                    elapsed = time.monotonic() - start
                    reason = self._monitor.recovery_status() or "decision_pending"
                    dx, dy, dz, xy = self._monitor.current_center_error()
                    lc_dx, lc_dy, lc_dz, lc_xy = self._monitor.land_commit_center_error()
                    yaw_err = self._monitor.current_yaw_error_deg()
                    lc_yaw_err = self._monitor.land_commit_yaw_error_deg()
                    return SortieResult(
                        sortie_index=sortie_index,
                        success=False,
                        result="FAILED",
                        reason=reason,
                        elapsed_s=elapsed,
                        dx_m=dx,
                        dy_m=dy,
                        dz_m=dz,
                        xy_error_m=xy,
                        lc_dx_m=lc_dx,
                        lc_dy_m=lc_dy,
                        lc_dz_m=lc_dz,
                        lc_xy_error_m=lc_xy,
                        yaw_error_deg=yaw_err,
                        lc_yaw_error_deg=lc_yaw_err,
                        mission_x_m=plan.mission_x_m,
                        mission_y_m=plan.mission_y_m,
                        mission_z_m=plan.mission_z_m,
                        dock_x_m=plan.dock_x_m,
                        dock_y_m=plan.dock_y_m,
                        dock_z_m=plan.dock_z_m,
                        dock_lat=plan.dock_lat,
                        dock_lon=plan.dock_lon,
                        dock_alt=plan.dock_alt,
                    )
                if self._monitor.landing_success():
                    elapsed = time.monotonic() - start
                    dx, dy, dz, xy = self._monitor.current_center_error()
                    lc_dx, lc_dy, lc_dz, lc_xy = self._monitor.land_commit_center_error()
                    yaw_err = self._monitor.current_yaw_error_deg()
                    lc_yaw_err = self._monitor.land_commit_yaw_error_deg()
                    return SortieResult(
                        sortie_index=sortie_index,
                        success=True,
                        result="SUCCESS",
                        reason="landed",
                        elapsed_s=elapsed,
                        dx_m=dx,
                        dy_m=dy,
                        dz_m=dz,
                        xy_error_m=xy,
                        lc_dx_m=lc_dx,
                        lc_dy_m=lc_dy,
                        lc_dz_m=lc_dz,
                        lc_xy_error_m=lc_xy,
                        yaw_error_deg=yaw_err,
                        lc_yaw_error_deg=lc_yaw_err,
                        mission_x_m=plan.mission_x_m,
                        mission_y_m=plan.mission_y_m,
                        mission_z_m=plan.mission_z_m,
                        dock_x_m=plan.dock_x_m,
                        dock_y_m=plan.dock_y_m,
                        dock_z_m=plan.dock_z_m,
                        dock_lat=plan.dock_lat,
                        dock_lon=plan.dock_lon,
                        dock_alt=plan.dock_alt,
                    )
                elapsed = time.monotonic() - start
                if elapsed > self.args.landing_timeout_s:
                    dx, dy, dz, xy = self._monitor.current_center_error()
                    lc_dx, lc_dy, lc_dz, lc_xy = self._monitor.land_commit_center_error()
                    yaw_err = self._monitor.current_yaw_error_deg()
                    lc_yaw_err = self._monitor.land_commit_yaw_error_deg()
                    return SortieResult(
                        sortie_index=sortie_index,
                        success=False,
                        result="TIMEOUT",
                        reason="landing_timeout",
                        elapsed_s=elapsed,
                        dx_m=dx,
                        dy_m=dy,
                        dz_m=dz,
                        xy_error_m=xy,
                        lc_dx_m=lc_dx,
                        lc_dy_m=lc_dy,
                        lc_dz_m=lc_dz,
                        lc_xy_error_m=lc_xy,
                        yaw_error_deg=yaw_err,
                        lc_yaw_error_deg=lc_yaw_err,
                        mission_x_m=plan.mission_x_m,
                        mission_y_m=plan.mission_y_m,
                        mission_z_m=plan.mission_z_m,
                        dock_x_m=plan.dock_x_m,
                        dock_y_m=plan.dock_y_m,
                        dock_z_m=plan.dock_z_m,
                        dock_lat=plan.dock_lat,
                        dock_lon=plan.dock_lon,
                        dock_alt=plan.dock_alt,
                    )
                if elapsed - last_log >= 5.0:
                    seq, total, reached = self._monitor.mission_progress()
                    self.log(
                        f"Waiting landing result... mission_seq={seq}/{max(0, total - 1)} "
                        f"(reached_seq={reached})"
                    )
                    last_log = elapsed
                time.sleep(0.2)
        finally:
            self.stop_mission_waypoint_refresh()

    def run_one_sortie(self, sortie_index: int) -> SortieResult:
        _, plan = self.start_stack(sortie_index)
        self.run_random_mission(plan)
        self.wait_final_waypoint()
        self.send_return_key_r()
        return self.wait_sortie_result(sortie_index, plan)

    @staticmethod
    def _fmt_float(value: Optional[float], ndigits: int = 3) -> str:
        if value is None:
            return "n/a"
        return f"{value:.{ndigits}f}"

    def print_summary_table(self, results: List[SortieResult]) -> None:
        print("")
        print("Single Random Sortie Summary")
        print("| Sortie | Result | Reason | Mission XYZ(m) | Dock XYZ(m) | Elapsed(s) | err1_xy(m) | err2_xy_landcommit(m) | err1_yaw(deg) | err2_yaw_landcommit(deg) |")
        print("| --- | --- | --- | --- | --- | ---: | ---: | ---: | ---: | ---: |")
        for r in results:
            mission_text = (
                f"({self._fmt_float(r.mission_x_m, 2)}, {self._fmt_float(r.mission_y_m, 2)}, {self._fmt_float(r.mission_z_m, 2)})"
            )
            dock_text = (
                f"({self._fmt_float(r.dock_x_m, 2)}, {self._fmt_float(r.dock_y_m, 2)}, {self._fmt_float(r.dock_z_m, 2)})"
            )
            print(
                f"| {r.sortie_index} | {r.result} | {r.reason} | {mission_text} | {dock_text} | {r.elapsed_s:.1f} | "
                f"{self._fmt_float(r.xy_error_m)} | {self._fmt_float(r.lc_xy_error_m)} | "
                f"{self._fmt_float(r.yaw_error_deg)} | {self._fmt_float(r.lc_yaw_error_deg)} |"
            )
        success_count = sum(1 for r in results if r.success)
        print("")
        print(f"Total sorties: {len(results)}")
        print(f"Successful landings: {success_count}")

    def save_csv(self, results: List[SortieResult]) -> Path:
        csv_path = self.output_dir / "summary.csv"
        with open(csv_path, "w", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            writer.writerow([
                "sortie",
                "result",
                "success",
                "reason",
                "elapsed_s",
                "dx_m",
                "dy_m",
                "dz_m",
                "xy_error_m",
                "landcommit_dx_m",
                "landcommit_dy_m",
                "landcommit_dz_m",
                "landcommit_xy_error_m",
                "yaw_error_deg",
                "landcommit_yaw_error_deg",
                "mission_x_m",
                "mission_y_m",
                "mission_z_m",
                "dock_x_m",
                "dock_y_m",
                "dock_z_m",
                "dock_lat",
                "dock_lon",
                "dock_alt",
            ])
            for r in results:
                writer.writerow([
                    r.sortie_index,
                    r.result,
                    int(r.success),
                    r.reason,
                    f"{r.elapsed_s:.3f}",
                    "" if r.dx_m is None else f"{r.dx_m:.6f}",
                    "" if r.dy_m is None else f"{r.dy_m:.6f}",
                    "" if r.dz_m is None else f"{r.dz_m:.6f}",
                    "" if r.xy_error_m is None else f"{r.xy_error_m:.6f}",
                    "" if r.lc_dx_m is None else f"{r.lc_dx_m:.6f}",
                    "" if r.lc_dy_m is None else f"{r.lc_dy_m:.6f}",
                    "" if r.lc_dz_m is None else f"{r.lc_dz_m:.6f}",
                    "" if r.lc_xy_error_m is None else f"{r.lc_xy_error_m:.6f}",
                    "" if r.yaw_error_deg is None else f"{r.yaw_error_deg:.6f}",
                    "" if r.lc_yaw_error_deg is None else f"{r.lc_yaw_error_deg:.6f}",
                    "" if r.mission_x_m is None else f"{r.mission_x_m:.6f}",
                    "" if r.mission_y_m is None else f"{r.mission_y_m:.6f}",
                    "" if r.mission_z_m is None else f"{r.mission_z_m:.6f}",
                    "" if r.dock_x_m is None else f"{r.dock_x_m:.6f}",
                    "" if r.dock_y_m is None else f"{r.dock_y_m:.6f}",
                    "" if r.dock_z_m is None else f"{r.dock_z_m:.6f}",
                    "" if r.dock_lat is None else f"{r.dock_lat:.10f}",
                    "" if r.dock_lon is None else f"{r.dock_lon:.10f}",
                    "" if r.dock_alt is None else f"{r.dock_alt:.6f}",
                ])
        return csv_path

    def run(self) -> int:
        self.ensure_xdotool()
        self.ensure_ros_master()
        self.init_ros()
        self._enable_stdin_hotkey()
        results: List[SortieResult] = []
        interrupted = False
        user_quit = False
        try:
            for i in range(1, self.args.sorties + 1):
                self._poll_quit_hotkey()
                self.log(f"========== Sortie {i}/{self.args.sorties} ==========")
                result: Optional[SortieResult] = None
                try:
                    result = self.run_one_sortie(i)
                except UserQuitRequested:
                    user_quit = True
                    self.log("Graceful quit requested by user (q).")
                except Exception as exc:  # pylint: disable=broad-except
                    self.log(f"Sortie {i}: exception: {exc}")
                    result = SortieResult(
                        sortie_index=i,
                        success=False,
                        result="ERROR",
                        reason=str(exc),
                        elapsed_s=0.0,
                        dx_m=None,
                        dy_m=None,
                        dz_m=None,
                        xy_error_m=None,
                        lc_dx_m=None,
                        lc_dy_m=None,
                        lc_dz_m=None,
                        lc_xy_error_m=None,
                        yaw_error_deg=None,
                        lc_yaw_error_deg=None,
                        mission_x_m=None,
                        mission_y_m=None,
                        mission_z_m=None,
                        dock_x_m=None,
                        dock_y_m=None,
                        dock_z_m=None,
                        dock_lat=None,
                        dock_lon=None,
                        dock_alt=None,
                    )
                finally:
                    self.stop_stack()
                    self._sleep_with_quit_poll(max(0.0, self.args.inter_sortie_wait_s))
                if result is not None:
                    results.append(result)
                if user_quit:
                    break
        except UserQuitRequested:
            user_quit = True
            self.log("Graceful quit requested by user (q).")
        except KeyboardInterrupt:
            interrupted = True
            self.log("KeyboardInterrupt received, stopping and cleaning up all background processes...")
        finally:
            self._cleanup_after_interrupt_or_exit()

        if results:
            self.print_summary_table(results)
            csv_path = self.save_csv(results)
            self.log(f"CSV saved: {csv_path}")
        else:
            self.log("No completed sortie results to summarize.")
        return 130 if interrupted else 0


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Single-UAV random multi-sortie stability test.")
    parser.add_argument("--output-dir", default="", help="Optional output directory.")
    parser.add_argument("--sorties", type=int, default=1, help="Number of sorties to run.")
    parser.add_argument("--seed", type=int, default=None, help="Optional random seed for reproducible sorties.")
    parser.add_argument("--base-config", default=str(Path(__file__).resolve().parents[1] / "config" / "config.yaml"),
                        help="Base det_maker config.")
    parser.add_argument("--world-file",
                        default=str(Path(__file__).resolve().parents[1] / "gazebo" / "worlds" / "landing_zxy_board_40m.world"),
                        help="Gazebo world file used by SITL.")
    parser.add_argument("--ros-master-port", type=int, default=11315, help="Dedicated ROS master port.")
    parser.add_argument("--startup-timeout-s", type=float, default=120.0, help="Per-sortie stack startup timeout.")
    parser.add_argument("--to-final-timeout-s", type=float, default=240.0, help="Timeout waiting final mission waypoint.")
    parser.add_argument("--landing-timeout-s", type=float, default=240.0, help="Timeout waiting landing/failure result.")
    parser.add_argument("--key-send-timeout-s", type=float, default=30.0, help="Timeout to find OpenCV window before sending key.")
    parser.add_argument("--inter-sortie-wait-s", type=float, default=5.0, help="Wait time between sorties.")
    parser.add_argument("--return-trigger", choices=["auto", "topic", "window"], default="auto",
                        help="How to trigger return after final waypoint.")
    parser.add_argument("--headless", action="store_true", help="Run SITL/Gazebo without GUI client.")
    parser.add_argument("--window-name", default="ArUco Track", help="det_maker OpenCV window title.")
    parser.add_argument("--uav-model", default="landing_zxy", help="Gazebo UAV model name.")
    parser.add_argument("--board-model", default="landing_board_zxy", help="Gazebo board model name.")
    parser.add_argument("--takeoff-height-m", type=float, default=5.0, help="Mission takeoff height.")
    parser.add_argument("--test-area-size-m", type=float, default=40.0,
                        help="Logical square test area size centered at takeoff point, used to constrain random points.")
    parser.add_argument("--mission-radius-min-m", type=float, default=8.0, help="Random mission point annulus inner radius.")
    parser.add_argument("--mission-radius-max-m", type=float, default=18.0, help="Random mission point annulus outer radius.")
    parser.add_argument("--board-center-x-m", type=float, default=2.0, help="Board center X used for random dock generation.")
    parser.add_argument("--board-center-y-m", type=float, default=0.0, help="Board center Y used for random dock generation.")
    parser.add_argument("--board-center-z-m", type=float, default=0.01, help="Board center Z used for random dock generation.")
    parser.add_argument("--dock-radius-m", type=float, default=5.0, help="Radius around board center for random dock generation.")
    parser.add_argument("--mission-speed-mps", type=float, default=3.0, help="Mission speed applied through PX4 params.")
    parser.add_argument("--arm-timeout-s", type=float, default=35.0,
                        help="Timeout window for arm retries.")
    parser.add_argument("--arm-retry-interval-s", type=float, default=1.0,
                        help="Retry interval for arm command.")
    parser.add_argument("--waypoint-hold-s", type=float, default=1.2, help="Hold time at random mission waypoint.")
    parser.add_argument("--waypoint-accept-radius-m", type=float, default=0.8, help="Acceptance radius for random mission waypoint.")
    parser.add_argument("--mission-final-waypoint-max-distance-to-dock-m", type=float, default=100.0,
                        help="Override lower config limit to avoid mission->RTL fallback for far random waypoints.")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    if args.sorties <= 0:
        print("--sorties must be > 0", file=sys.stderr)
        return 2
    if args.test_area_size_m <= 0.0:
        print("--test-area-size-m must be > 0", file=sys.stderr)
        return 2
    if args.mission_radius_min_m < 0.0 or args.mission_radius_max_m <= args.mission_radius_min_m:
        print("mission annulus radii are invalid", file=sys.stderr)
        return 2
    tester = SingleRandomStabilityTester(args)

    old_int = signal.getsignal(signal.SIGINT)
    old_term = signal.getsignal(signal.SIGTERM)

    def _signal_handler(signum, _frame):
        tester.log(f"Signal {signum} received, forcing cleanup...")
        tester._cleanup_after_interrupt_or_exit()
        raise KeyboardInterrupt

    signal.signal(signal.SIGINT, _signal_handler)
    signal.signal(signal.SIGTERM, _signal_handler)
    try:
        return tester.run()
    finally:
        signal.signal(signal.SIGINT, old_int)
        signal.signal(signal.SIGTERM, old_term)


if __name__ == "__main__":
    sys.exit(main())
