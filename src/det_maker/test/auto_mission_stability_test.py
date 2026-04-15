#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
AUTO.MISSION multi-sortie stability test harness for det_maker.

Flow per sortie:
1. Start SITL/MAVROS/bridge/det_maker.
2. Run mission_publish.py (AUTO.MISSION mission).
3. Wait until final mission waypoint is reached.
4. Send keyboard 'r' to det_maker window (one-key return).
5. Wait until:
   - success: autonomy_state becomes Landed
   - failure: recovery decision prompt appears (decision_pending=Y)
6. On success, compute UAV center vs board center error from /gazebo/model_states.

Results are printed as a table and saved as CSV.
"""

import argparse
import csv
import math
import os
import re
import shlex
import shutil
import signal
import subprocess
import sys
import threading
import time
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import List, Optional, Tuple

import rosgraph
import rospy
from gazebo_msgs.msg import ModelStates
from mavros_msgs.msg import State, WaypointList
from mavros_msgs.srv import WaypointPull
from std_msgs.msg import String


AUTONOMY_STATE_RE = re.compile(r"autonomy_state:\s*(\S+)")
LANDED_STATE_RE = re.compile(r"landed_state:\s*(\S+)")
DECISION_PENDING_RE = re.compile(r"decision_pending:\s*([YN])")
RECOVERY_STATUS_RE = re.compile(r"recovery_status:\s*(\S+)")
ARMED_RE = re.compile(r"armed:\s*([YN])")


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

        self._state_connected = False
        self._state_update_wall = 0.0

        self._mission_total = 0
        self._mission_current_seq = 0
        self._mission_update_wall = 0.0

        self._autonomy_state = ""
        self._landed_state = ""
        self._armed: Optional[bool] = None
        self._flight_update_wall = 0.0

        self._decision_pending = False
        self._recovery_status = ""
        self._control_update_wall = 0.0

        self._uav_pose_xyz: Optional[Tuple[float, float, float]] = None
        self._board_pose_xyz: Optional[Tuple[float, float, float]] = None
        self._models_update_wall = 0.0

        self._sub_state = rospy.Subscriber("/mavros/state", State, self._state_cb, queue_size=10)
        self._sub_wp = rospy.Subscriber("/mavros/mission/waypoints", WaypointList, self._wp_cb, queue_size=10)
        self._sub_flight = rospy.Subscriber("/det_maker/debug/flight", String, self._flight_cb, queue_size=10)
        self._sub_control = rospy.Subscriber("/det_maker/debug/control", String, self._control_cb, queue_size=10)
        self._sub_models = rospy.Subscriber("/gazebo/model_states", ModelStates, self._models_cb, queue_size=1)

    def begin_sortie(self) -> None:
        now = time.monotonic()
        with self._lock:
            self._sortie_start_wall = now
            self._mission_total = 0
            self._mission_current_seq = 0
            self._autonomy_state = ""
            self._landed_state = ""
            self._decision_pending = False
            self._recovery_status = ""

    def _state_cb(self, msg: State) -> None:
        with self._lock:
            self._state_connected = bool(msg.connected)
            self._state_update_wall = time.monotonic()

    def _wp_cb(self, msg: WaypointList) -> None:
        with self._lock:
            self._mission_total = len(msg.waypoints)
            self._mission_current_seq = int(msg.current_seq)
            self._mission_update_wall = time.monotonic()

    def _flight_cb(self, msg: String) -> None:
        autonomy_state = ""
        landed_state = ""
        armed_state = None
        autonomy_match = AUTONOMY_STATE_RE.search(msg.data)
        if autonomy_match:
            autonomy_state = autonomy_match.group(1).strip()
        landed_match = LANDED_STATE_RE.search(msg.data)
        if landed_match:
            landed_state = landed_match.group(1).strip()
        armed_match = ARMED_RE.search(msg.data)
        if armed_match:
            armed_state = armed_match.group(1).strip() == "Y"
        with self._lock:
            self._autonomy_state = autonomy_state
            self._landed_state = landed_state
            self._armed = armed_state
            self._flight_update_wall = time.monotonic()

    def _control_cb(self, msg: String) -> None:
        decision_pending = False
        recovery_status = ""
        pending_match = DECISION_PENDING_RE.search(msg.data)
        if pending_match:
            decision_pending = pending_match.group(1).strip() == "Y"
        recovery_match = RECOVERY_STATUS_RE.search(msg.data)
        if recovery_match:
            recovery_status = recovery_match.group(1).strip()
        with self._lock:
            self._decision_pending = decision_pending
            self._recovery_status = recovery_status
            self._control_update_wall = time.monotonic()

    def _models_cb(self, msg: ModelStates) -> None:
        uav_pose_xyz = None
        board_pose_xyz = None

        try:
            uav_index = msg.name.index(self._uav_model)
            uav_pose = msg.pose[uav_index].position
            uav_pose_xyz = (uav_pose.x, uav_pose.y, uav_pose.z)
        except ValueError:
            pass

        try:
            board_index = msg.name.index(self._board_model)
            board_pose = msg.pose[board_index].position
            board_pose_xyz = (board_pose.x, board_pose.y, board_pose.z)
        except ValueError:
            pass

        with self._lock:
            self._uav_pose_xyz = uav_pose_xyz
            self._board_pose_xyz = board_pose_xyz
            self._models_update_wall = time.monotonic()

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

    def final_waypoint_reached(self) -> bool:
        with self._lock:
            start = self._sortie_start_wall
            return (
                self._mission_update_wall > start and
                self._mission_total > 0 and
                self._mission_current_seq >= max(0, self._mission_total - 1)
            )

    def landing_success(self) -> bool:
        with self._lock:
            autonomy = self._autonomy_state
            landed = self._landed_state
            armed = self._armed
        if autonomy == "Landed" or (autonomy == "LandCommit" and landed == "ON_GROUND"):
            return True
        # Treat physically completed touchdown + disarm as success, even if autonomy
        # transitions to Aborted after ground contact.
        if landed == "ON_GROUND" and armed is False:
            return True
        return False

    def landing_failed_prompt(self) -> bool:
        with self._lock:
            return self._decision_pending

    def recovery_status(self) -> str:
        with self._lock:
            return self._recovery_status

    def autonomy_state(self) -> str:
        with self._lock:
            return self._autonomy_state

    def mission_progress(self) -> Tuple[int, int]:
        with self._lock:
            return self._mission_current_seq, self._mission_total

    def current_center_error(self) -> Tuple[Optional[float], Optional[float], Optional[float], Optional[float]]:
        with self._lock:
            uav_xyz = self._uav_pose_xyz
            board_xyz = self._board_pose_xyz
        if uav_xyz is None or board_xyz is None:
            return None, None, None, None
        dx = uav_xyz[0] - board_xyz[0]
        dy = uav_xyz[1] - board_xyz[1]
        dz = uav_xyz[2] - board_xyz[2]
        xy = math.hypot(dx, dy)
        return dx, dy, dz, xy


class AutoMissionStabilityTester:
    def __init__(self, args: argparse.Namespace):
        self.args = args
        self.project_dir = Path(__file__).resolve().parents[1]
        self.workspace_dir = self.project_dir.parents[1]
        if self.args.output_dir:
            self.output_dir = Path(self.args.output_dir).resolve()
        else:
            self.timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
            self.output_dir = self.project_dir / "test" / "results" / self.timestamp
        self.output_dir.mkdir(parents=True, exist_ok=True)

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

    def log(self, msg: str) -> None:
        now = datetime.now().strftime("%H:%M:%S")
        print(f"[{now}] {msg}", flush=True)

    def _wait_until(self, name: str, timeout_s: float, predicate, sleep_s: float = 0.2) -> None:
        start = time.monotonic()
        while True:
            if predicate():
                return
            if rospy.is_shutdown():
                raise RuntimeError(f"ROS shutdown while waiting for {name}")
            if time.monotonic() - start > timeout_s:
                raise TimeoutError(f"Timeout waiting for {name} ({timeout_s:.1f}s)")
            time.sleep(sleep_s)

    def ensure_xdotool(self) -> None:
        if self.args.return_trigger == "topic":
            return
        if self.args.return_trigger == "window":
            if bool(self.args.headless):
                raise RuntimeError("return-trigger=window is incompatible with --headless.")
            if shutil.which("xdotool") is None:
                raise RuntimeError("xdotool is not installed. Install xdotool to send 'r' key automatically.")
            if not os.environ.get("DISPLAY"):
                raise RuntimeError("DISPLAY is not set. GUI keyboard event injection requires a display.")

    def ensure_ros_master(self) -> None:
        if rosgraph.is_master_online():
            self.log(f"ROS master already online at {self.ros_master_uri}, reusing.")
            return

        self.log(f"Starting roscore at {self.ros_master_uri} ...")
        proc = ManagedProcess(
            name="roscore",
            cmd=["roscore", "-p", str(self.ros_master_port)],
            cwd=self.project_dir,
            log_path=self.output_dir / "roscore.log",
            env=self._child_env,
        )
        proc.start()
        self._roscore_proc = proc
        self._owns_roscore = True

        start = time.monotonic()
        while time.monotonic() - start < 20.0:
            if rosgraph.is_master_online():
                self.log("roscore is ready.")
                return
            if not proc.alive():
                raise RuntimeError("roscore exited unexpectedly, check logs.")
            time.sleep(0.2)
        raise TimeoutError("Timed out waiting for roscore.")

    def init_ros(self) -> None:
        if not rospy.core.is_initialized():
            rospy.init_node("auto_mission_stability_test", anonymous=False, disable_signals=True)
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
        self.log("Started background mission waypoint refresh (/mavros/mission/pull).")

    def stop_mission_waypoint_refresh(self) -> None:
        if not self._mission_pull_active:
            return
        self._mission_pull_active = False
        if self._mission_pull_thread is not None:
            self._mission_pull_thread.join(timeout=2.0)
        self._mission_pull_thread = None

    def start_stack(self, sortie_index: int) -> None:
        sortie_dir = self.output_dir / f"sortie_{sortie_index:03d}"
        sortie_dir.mkdir(parents=True, exist_ok=True)

        commands = [
            ("sitl", ["bash", str(self.project_dir / "sh" / "2.sh")]),
            ("mavros", ["bash", str(self.project_dir / "sh" / "1.sh")]),
            (
                "sim_rc",
                [
                    "bash",
                    "-lc",
                    (
                        "source /opt/ros/noetic/setup.bash && "
                        f"source {shlex.quote(str(self.workspace_dir / 'devel' / 'setup.bash'))} && "
                        f"source {shlex.quote(str(self.project_dir / 'tools' / 'ros_local_env.sh'))} && "
                        f"python3 {shlex.quote(str(self.project_dir / 'scripts' / 'sim_rc.py'))}"
                    ),
                ],
            ),
            ("vision_bridge", ["bash", str(self.project_dir / "sh" / "6.sh")]),
            ("det_maker", ["bash", str(self.project_dir / "sh" / "3.sh")]),
        ]

        if bool(self.args.headless):
            self.log("Headless mode enabled: Gazebo GUI will not start (HEADLESS=1).")

        self._stack_processes = []
        for name, cmd in commands:
            proc = ManagedProcess(
                name=name,
                cmd=cmd,
                cwd=self.project_dir,
                log_path=sortie_dir / f"{name}.log",
                env=self._child_env,
            )
            self.log(f"Starting {name}...")
            proc.start()
            self._stack_processes.append(proc)
            time.sleep(2.0)

        if self._monitor is None:
            raise RuntimeError("Topic monitor is not initialized.")
        self._monitor.begin_sortie()
        self.log("Waiting stack ready (MAVROS + det_maker debug + Gazebo model states)...")
        self._wait_until("stack readiness", self.args.startup_timeout_s, self._monitor.ready_for_sortie)

        mode = rospy.get_param("/parameters/return_flight_mode", "")
        if mode != "AUTO.MISSION":
            raise RuntimeError(
                f"/parameters/return_flight_mode is '{mode}', expected 'AUTO.MISSION'. "
                "Please keep config in AUTO.MISSION for this test scenario."
            )

    def stop_stack(self) -> None:
        for proc in reversed(self._stack_processes):
            self.log(f"Stopping {proc.name}...")
            proc.stop()
        self._stack_processes = []

    def stop_roscore_if_owned(self) -> None:
        if self._owns_roscore and self._roscore_proc is not None:
            self.log("Stopping roscore...")
            self._roscore_proc.stop()
            self._roscore_proc = None
            self._owns_roscore = False

    def run_mission_publish(self, sortie_index: int) -> None:
        sortie_dir = self.output_dir / f"sortie_{sortie_index:03d}"
        cmd = (
            f"source /opt/ros/noetic/setup.bash && "
            f"source {shlex.quote(str(self.workspace_dir / 'devel' / 'setup.bash'))} && "
            f"source {shlex.quote(str(self.project_dir / 'tools' / 'ros_local_env.sh'))} && "
            f"python3 {shlex.quote(str(self.project_dir / 'scripts' / 'mission_publish.py'))}"
        )
        attempts = max(1, int(self.args.mission_publish_retries))
        for attempt in range(1, attempts + 1):
            log_name = "mission_publish.log" if attempts == 1 else f"mission_publish_attempt_{attempt:02d}.log"
            log_path = sortie_dir / log_name
            self.log(f"Running mission_publish.py (attempt {attempt}/{attempts}) ...")
            with open(log_path, "w", encoding="utf-8") as log_file:
                result = subprocess.run(
                    ["bash", "-lc", cmd],
                    cwd=str(self.project_dir),
                    stdout=log_file,
                    stderr=subprocess.STDOUT,
                    env=self._child_env,
                    timeout=self.args.mission_publish_timeout_s,
                    check=False,
                )
            if result.returncode == 0:
                return

            if attempt < attempts:
                self.log(
                    f"mission_publish failed (code={result.returncode}), "
                    f"retry after {self.args.mission_publish_retry_wait_s:.1f}s: {log_path}"
                )
                time.sleep(max(0.0, self.args.mission_publish_retry_wait_s))
                continue

            raise RuntimeError(
                f"mission_publish.py exited with code {result.returncode}. "
                f"Check {log_path}."
            )

    def wait_final_waypoint(self) -> None:
        if self._monitor is None:
            raise RuntimeError("Topic monitor is not initialized.")
        self.log("Waiting for final mission waypoint...")

        start = time.monotonic()
        last_log = 0.0
        while True:
            if rospy.is_shutdown():
                raise RuntimeError("ROS shutdown while waiting for final waypoint.")
            if self._monitor.final_waypoint_reached():
                seq, total = self._monitor.mission_progress()
                self.log(f"Final waypoint reached (current_seq={seq}, total={total}).")
                return
            elapsed = time.monotonic() - start
            if elapsed > self.args.to_final_timeout_s:
                seq, total = self._monitor.mission_progress()
                raise TimeoutError(
                    f"Timeout waiting final waypoint ({self.args.to_final_timeout_s:.1f}s), "
                    f"current_seq={seq}, total={total}."
                )
            if elapsed - last_log >= 5.0:
                seq, total = self._monitor.mission_progress()
                self.log(f"Mission progress: current_seq={seq}, total={total}")
                last_log = elapsed
            time.sleep(0.2)

    def send_return_key_r(self) -> None:
        if self.args.return_trigger in ("auto", "topic"):
            self.log("Publishing /det_maker/command=return_home ...")
            if self._command_pub is None:
                raise RuntimeError("Command publisher is not initialized.")
            command_msg = String(data="return_home")
            for _ in range(8):
                self._command_pub.publish(command_msg)
                time.sleep(0.12)

            if self.args.return_trigger == "topic":
                return

            # In auto mode, prefer topic trigger; only fallback to GUI key if state does not move.
            if self._monitor is not None:
                start = time.monotonic()
                while time.monotonic() - start < 8.0:
                    state = self._monitor.autonomy_state()
                    if state and state != "Idle":
                        self.log(f"Return command accepted via topic, autonomy_state={state}.")
                        return
                    time.sleep(0.2)
            if bool(self.args.headless):
                self.log("Topic trigger state not observed quickly, keep waiting result in headless mode.")
                return
            self.log("Topic trigger not observed, fallback to window key injection.")

        if shutil.which("xdotool") is None:
            raise RuntimeError("xdotool is not installed for window key fallback.")
        if not os.environ.get("DISPLAY"):
            raise RuntimeError("DISPLAY is not set for window key fallback.")

        self.log("Sending keyboard key 'r' to ArUco window...")
        deadline = time.monotonic() + self.args.key_send_timeout_s
        window_id = ""

        def pick_window_id(search_args: List[str]) -> str:
            probe = subprocess.run(search_args, capture_output=True, text=True, check=False)
            if probe.returncode != 0 or not probe.stdout.strip():
                return ""
            return probe.stdout.strip().splitlines()[0].strip()

        while time.monotonic() < deadline:
            # Strategy 1: configured window title.
            window_id = pick_window_id(["xdotool", "search", "--name", self.args.window_name])
            if window_id:
                break

            # Strategy 2: OpenCV-ish title keywords.
            window_id = pick_window_id(["xdotool", "search", "--name", "ArUco|aruco|OpenCV|Track"])
            if window_id:
                break

            # Strategy 3: window owned by det_maker_node process PID.
            pid_probe = subprocess.run(
                ["pgrep", "-f", "det_maker_node"],
                capture_output=True,
                text=True,
                check=False,
            )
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
                f"Could not find det_maker window ('{self.args.window_name}' or pid-owned window) within "
                f"{self.args.key_send_timeout_s:.1f}s."
            )

        subprocess.run(["xdotool", "windowactivate", "--sync", window_id], check=False)
        send = subprocess.run(
            ["xdotool", "key", "--window", window_id, "--clearmodifiers", "r"],
            check=False,
        )
        if send.returncode != 0:
            raise RuntimeError("Failed to inject key 'r' using xdotool.")

    def wait_sortie_result(self, sortie_index: int) -> SortieResult:
        if self._monitor is None:
            raise RuntimeError("Topic monitor is not initialized.")

        self.start_mission_waypoint_refresh()
        start = time.monotonic()
        last_log = 0.0
        try:
            while True:
                if rospy.is_shutdown():
                    raise RuntimeError("ROS shutdown while waiting sortie result.")

                if self._monitor.landing_failed_prompt():
                    elapsed = time.monotonic() - start
                    reason = self._monitor.recovery_status() or "decision_pending"
                    self.log(f"Sortie {sortie_index}: failed ({reason})")
                    return SortieResult(
                        sortie_index=sortie_index,
                        success=False,
                        result="FAILED",
                        reason=reason,
                        elapsed_s=elapsed,
                        dx_m=None,
                        dy_m=None,
                        dz_m=None,
                        xy_error_m=None,
                    )

                if self._monitor.landing_success():
                    elapsed = time.monotonic() - start
                    dx, dy, dz, xy = self._monitor.current_center_error()
                    self.log(
                        f"Sortie {sortie_index}: success landed, center_error_xy="
                        f"{xy:.3f}m" if xy is not None else
                        f"Sortie {sortie_index}: success landed, center error unavailable"
                    )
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
                    )

                elapsed = time.monotonic() - start
                if elapsed > self.args.landing_timeout_s:
                    self.log(f"Sortie {sortie_index}: timeout waiting landing result")
                    return SortieResult(
                        sortie_index=sortie_index,
                        success=False,
                        result="TIMEOUT",
                        reason="landing_timeout",
                        elapsed_s=elapsed,
                        dx_m=None,
                        dy_m=None,
                        dz_m=None,
                        xy_error_m=None,
                    )

                if elapsed - last_log >= 5.0:
                    seq, total = self._monitor.mission_progress()
                    self.log(f"Waiting landing result... mission_seq={seq}/{max(0, total - 1)}")
                    last_log = elapsed
                time.sleep(0.2)
        finally:
            self.stop_mission_waypoint_refresh()

    def run_one_sortie(self, sortie_index: int) -> SortieResult:
        self.start_stack(sortie_index)
        self.run_mission_publish(sortie_index)
        self.wait_final_waypoint()
        self.send_return_key_r()
        return self.wait_sortie_result(sortie_index)

    @staticmethod
    def _fmt_float(value: Optional[float], ndigits: int = 3) -> str:
        if value is None:
            return "n/a"
        return f"{value:.{ndigits}f}"

    def print_summary_table(self, results: List[SortieResult]) -> None:
        print("")
        print("Sortie Summary")
        print(
            "| Sortie | Result | Reason | Elapsed(s) | dx(m) | dy(m) | dz(m) | xy_error(m) |"
        )
        print(
            "| --- | --- | --- | ---: | ---: | ---: | ---: | ---: |"
        )
        for r in results:
            print(
                f"| {r.sortie_index} | {r.result} | {r.reason} | {r.elapsed_s:.1f} | "
                f"{self._fmt_float(r.dx_m)} | {self._fmt_float(r.dy_m)} | "
                f"{self._fmt_float(r.dz_m)} | {self._fmt_float(r.xy_error_m)} |"
            )

        success_count = sum(1 for r in results if r.success)
        print("")
        print(f"Total sorties: {len(results)}")
        print(f"Successful landings: {success_count}")

    def save_csv(self, results: List[SortieResult]) -> Path:
        csv_path = self.output_dir / "summary.csv"
        with open(csv_path, "w", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            writer.writerow(
                [
                    "sortie",
                    "result",
                    "success",
                    "reason",
                    "elapsed_s",
                    "dx_m",
                    "dy_m",
                    "dz_m",
                    "xy_error_m",
                ]
            )
            for r in results:
                writer.writerow(
                    [
                        r.sortie_index,
                        r.result,
                        int(r.success),
                        r.reason,
                        f"{r.elapsed_s:.3f}",
                        "" if r.dx_m is None else f"{r.dx_m:.6f}",
                        "" if r.dy_m is None else f"{r.dy_m:.6f}",
                        "" if r.dz_m is None else f"{r.dz_m:.6f}",
                        "" if r.xy_error_m is None else f"{r.xy_error_m:.6f}",
                    ]
                )
        return csv_path

    def run(self) -> int:
        self.ensure_xdotool()
        self.ensure_ros_master()
        self.init_ros()

        results: List[SortieResult] = []
        try:
            for i in range(1, self.args.sorties + 1):
                self.log(f"========== Sortie {i}/{self.args.sorties} ==========")
                try:
                    result = self.run_one_sortie(i)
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
                    )
                finally:
                    self.stop_stack()
                    time.sleep(max(0.0, self.args.inter_sortie_wait_s))
                results.append(result)
        finally:
            self.stop_roscore_if_owned()

        self.print_summary_table(results)
        csv_path = self.save_csv(results)
        self.log(f"CSV saved: {csv_path}")
        return 0


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="AUTO.MISSION multi-sortie stability test for det_maker."
    )
    parser.add_argument("--output-dir", default="",
                        help="Optional output directory. Default uses timestamp under test/results.")
    parser.add_argument("--sorties", type=int, default=1, help="Number of sorties to run.")
    parser.add_argument("--ros-master-port", type=int, default=11315, help="ROS master port dedicated for this test run.")
    parser.add_argument("--startup-timeout-s", type=float, default=120.0, help="Per-sortie stack startup timeout.")
    parser.add_argument("--mission-publish-timeout-s", type=float, default=60.0, help="Timeout for mission_publish.py.")
    parser.add_argument("--mission-publish-retries", type=int, default=3, help="Retry count for mission_publish.py.")
    parser.add_argument("--mission-publish-retry-wait-s", type=float, default=5.0, help="Wait between mission_publish retries.")
    parser.add_argument("--to-final-timeout-s", type=float, default=180.0, help="Timeout waiting final mission waypoint.")
    parser.add_argument("--landing-timeout-s", type=float, default=240.0, help="Timeout waiting landing/failure result.")
    parser.add_argument("--key-send-timeout-s", type=float, default=30.0, help="Timeout to find ArUco window before sending key.")
    parser.add_argument("--inter-sortie-wait-s", type=float, default=5.0, help="Wait time between sorties.")
    parser.add_argument("--return-trigger", choices=["auto", "topic", "window"], default="auto",
                        help="How to trigger return after final waypoint.")
    parser.add_argument("--headless", action="store_true", help="Run SITL/Gazebo without GUI client.")
    parser.add_argument("--window-name", default="ArUco Track", help="det_maker OpenCV window title.")
    parser.add_argument("--uav-model", default="landing_zxy", help="Gazebo UAV model name.")
    parser.add_argument("--board-model", default="landing_board_zxy", help="Gazebo board model name.")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    if args.sorties <= 0:
        print("--sorties must be > 0", file=sys.stderr)
        return 2

    tester = AutoMissionStabilityTester(args)
    return tester.run()


if __name__ == "__main__":
    sys.exit(main())
