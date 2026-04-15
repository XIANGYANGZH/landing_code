#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
Single-Gazebo multi-UAV AUTO.MISSION stability test.

Per sortie:
1. Start one Gazebo server.
2. Start N PX4 instances and spawn N UAV models + N landing-board models.
3. Start N MAVROS + sim_rc + vision bridge + det_maker nodes (namespace-isolated).
4. Run mission_publish.py for each UAV.
5. Wait each UAV reaches final waypoint.
6. Publish return_home command for each UAV.
7. Wait each UAV either:
   - succeeds (Landed / ON_GROUND + disarmed)
   - fails (recovery decision prompt appears)
8. Save per-UAV result table and CSV.
"""

import argparse
import concurrent.futures
import csv
import math
import os
import re
import shlex
import signal
import subprocess
import sys
import threading
import time
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import rosgraph
import rospy
import yaml
from gazebo_msgs.msg import ModelStates
from gazebo_msgs.srv import SpawnModel
from geometry_msgs.msg import Pose
from mavros_msgs.msg import State, WaypointList
from mavros_msgs.srv import WaypointPull
from std_msgs.msg import String


AUTONOMY_STATE_RE = re.compile(r"autonomy_state:\s*(\S+)")
LANDED_STATE_RE = re.compile(r"landed_state:\s*(\S+)")
DECISION_PENDING_RE = re.compile(r"decision_pending:\s*([YN])")
RECOVERY_STATUS_RE = re.compile(r"recovery_status:\s*(\S+)")
ARMED_RE = re.compile(r"armed:\s*([YN])")


@dataclass
class UavSpec:
    index: int
    ns: str
    model_name: str
    board_model: str
    marker_id: int
    sys_id: int
    spawn_x: float
    spawn_y: float
    board_x: float
    board_y: float
    sdk_udp_port: int
    px4_offboard_local_port: int
    mavros_gcs_bind_port: int


@dataclass
class UavRuntimeState:
    state_connected: bool = False
    state_update_wall: float = 0.0

    mission_total: int = 0
    mission_current_seq: int = 0
    mission_update_wall: float = 0.0

    autonomy_state: str = ""
    landed_state: str = ""
    armed: Optional[bool] = None
    flight_update_wall: float = 0.0

    decision_pending: bool = False
    recovery_status: str = ""
    control_update_wall: float = 0.0

    uav_pose_xyz: Optional[Tuple[float, float, float]] = None
    board_pose_xyz: Optional[Tuple[float, float, float]] = None
    models_update_wall: float = 0.0


@dataclass
class UavResult:
    sortie_index: int
    uav_index: int
    namespace: str
    marker_id: int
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


class MultiUavMonitor:
    def __init__(self, specs: List[UavSpec]):
        self._specs = specs
        self._state: Dict[str, UavRuntimeState] = {s.ns: UavRuntimeState() for s in specs}
        self._lock = threading.Lock()
        self._sortie_start_wall = 0.0

        self._subs = []
        for spec in specs:
            ns = spec.ns
            self._subs.append(rospy.Subscriber(f"/{ns}/mavros/state", State,
                                               lambda msg, k=ns: self._state_cb(k, msg), queue_size=10))
            self._subs.append(rospy.Subscriber(f"/{ns}/mavros/mission/waypoints", WaypointList,
                                               lambda msg, k=ns: self._wp_cb(k, msg), queue_size=10))
            self._subs.append(rospy.Subscriber(f"/{ns}/det_maker/debug/flight", String,
                                               lambda msg, k=ns: self._flight_cb(k, msg), queue_size=10))
            self._subs.append(rospy.Subscriber(f"/{ns}/det_maker/debug/control", String,
                                               lambda msg, k=ns: self._control_cb(k, msg), queue_size=10))
        self._subs.append(rospy.Subscriber("/gazebo/model_states", ModelStates, self._model_states_cb, queue_size=1))

    def begin_sortie(self) -> None:
        now = time.monotonic()
        with self._lock:
            self._sortie_start_wall = now
            for ns in self._state:
                self._state[ns] = UavRuntimeState()

    def _state_cb(self, ns: str, msg: State) -> None:
        with self._lock:
            s = self._state[ns]
            s.state_connected = bool(msg.connected)
            s.state_update_wall = time.monotonic()

    def _wp_cb(self, ns: str, msg: WaypointList) -> None:
        with self._lock:
            s = self._state[ns]
            s.mission_total = len(msg.waypoints)
            s.mission_current_seq = int(msg.current_seq)
            s.mission_update_wall = time.monotonic()

    def _flight_cb(self, ns: str, msg: String) -> None:
        autonomy = ""
        landed = ""
        armed = None

        m = AUTONOMY_STATE_RE.search(msg.data)
        if m:
            autonomy = m.group(1).strip()
        m = LANDED_STATE_RE.search(msg.data)
        if m:
            landed = m.group(1).strip()
        m = ARMED_RE.search(msg.data)
        if m:
            armed = m.group(1).strip() == "Y"

        with self._lock:
            s = self._state[ns]
            s.autonomy_state = autonomy
            s.landed_state = landed
            s.armed = armed
            s.flight_update_wall = time.monotonic()

    def _control_cb(self, ns: str, msg: String) -> None:
        pending = False
        recovery = ""

        m = DECISION_PENDING_RE.search(msg.data)
        if m:
            pending = m.group(1).strip() == "Y"
        m = RECOVERY_STATUS_RE.search(msg.data)
        if m:
            recovery = m.group(1).strip()

        with self._lock:
            s = self._state[ns]
            s.decision_pending = pending
            s.recovery_status = recovery
            s.control_update_wall = time.monotonic()

    def _model_states_cb(self, msg: ModelStates) -> None:
        name_to_index = {name: i for i, name in enumerate(msg.name)}
        now = time.monotonic()

        with self._lock:
            for spec in self._specs:
                s = self._state[spec.ns]

                uav_idx = name_to_index.get(spec.model_name)
                board_idx = name_to_index.get(spec.board_model)
                if uav_idx is None or board_idx is None:
                    continue

                uav_pos = msg.pose[uav_idx].position
                board_pos = msg.pose[board_idx].position

                s.uav_pose_xyz = (uav_pos.x, uav_pos.y, uav_pos.z)
                s.board_pose_xyz = (board_pos.x, board_pos.y, board_pos.z)
                s.models_update_wall = now

    def ready(self, spec: UavSpec) -> bool:
        with self._lock:
            s = self._state[spec.ns]
            start = self._sortie_start_wall
            return (
                s.state_connected and
                s.state_update_wall > start and
                s.flight_update_wall > start and
                s.control_update_wall > start and
                s.models_update_wall > start
            )

    def final_waypoint_reached(self, spec: UavSpec) -> bool:
        with self._lock:
            s = self._state[spec.ns]
            start = self._sortie_start_wall
            return (
                s.mission_update_wall > start and
                s.mission_total > 0 and
                s.mission_current_seq >= max(0, s.mission_total - 1)
            )

    def mission_progress(self, spec: UavSpec) -> Tuple[int, int]:
        with self._lock:
            s = self._state[spec.ns]
            return s.mission_current_seq, s.mission_total

    def landing_success(self, spec: UavSpec) -> bool:
        with self._lock:
            s = self._state[spec.ns]
            autonomy = s.autonomy_state
            landed = s.landed_state
            armed = s.armed

        if autonomy == "Landed" or (autonomy == "LandCommit" and landed == "ON_GROUND"):
            return True
        if landed == "ON_GROUND" and armed is False:
            return True
        return False

    def landing_failed_prompt(self, spec: UavSpec) -> bool:
        with self._lock:
            return self._state[spec.ns].decision_pending

    def recovery_status(self, spec: UavSpec) -> str:
        with self._lock:
            return self._state[spec.ns].recovery_status

    def autonomy_state(self, spec: UavSpec) -> str:
        with self._lock:
            return self._state[spec.ns].autonomy_state

    def current_center_error(self, spec: UavSpec) -> Tuple[Optional[float], Optional[float], Optional[float], Optional[float]]:
        with self._lock:
            s = self._state[spec.ns]
            uav_xyz = s.uav_pose_xyz
            board_xyz = s.board_pose_xyz

        if uav_xyz is None or board_xyz is None:
            return None, None, None, None

        dx = uav_xyz[0] - board_xyz[0]
        dy = uav_xyz[1] - board_xyz[1]
        dz = uav_xyz[2] - board_xyz[2]
        xy = math.hypot(dx, dy)
        return dx, dy, dz, xy


class MultiUavStabilityTester:
    def __init__(self, args: argparse.Namespace):
        self.args = args
        self.project_dir = Path(__file__).resolve().parents[2]
        self.workspace_dir = self.project_dir.parents[1]
        self.px4_dir = Path(self.args.px4_dir).resolve()
        self.px4_build_dir = Path(self.args.px4_build_dir).resolve()
        self.px4_model_root = self.px4_dir / "Tools" / "simulation" / "gazebo-classic" / "sitl_gazebo-classic"
        default_world = Path(__file__).resolve().parent / "worlds" / "single_flight_base.world"
        world_arg = str(getattr(self.args, "world_file", "")).strip()
        self.world_file = Path(world_arg).resolve() if world_arg else default_world.resolve()
        if not self.world_file.exists():
            raise RuntimeError(f"Gazebo world file not found: {self.world_file}")
        self.iris_template = self.px4_model_root / "models" / "iris" / "iris.sdf.jinja"
        self.jinja_gen = self.px4_model_root / "scripts" / "jinja_gen.py"

        if self.args.output_dir:
            self.output_dir = Path(self.args.output_dir).resolve()
        else:
            stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
            self.output_dir = self.project_dir / "test" / "results" / f"muti_thread_{stamp}"
        self.output_dir.mkdir(parents=True, exist_ok=True)

        self.ros_master_port = int(self.args.ros_master_port)
        self.ros_master_uri = f"http://127.0.0.1:{self.ros_master_port}"
        self.ros_home = self.output_dir / ".ros_home"
        self.ros_log_dir = self.output_dir / "ros_logs"
        self.ros_home.mkdir(parents=True, exist_ok=True)
        self.ros_log_dir.mkdir(parents=True, exist_ok=True)

        self._child_env = os.environ.copy()
        self._child_env["ROS_MASTER_URI"] = self.ros_master_uri
        self._child_env["ROS_HOSTNAME"] = "127.0.0.1"
        self._child_env["ROS_IP"] = "127.0.0.1"
        self._child_env["ROS_HOME"] = str(self.ros_home)
        self._child_env["ROS_LOG_DIR"] = str(self.ros_log_dir)
        if bool(self.args.headless):
            self._child_env["HEADLESS"] = "1"
        else:
            self._child_env.pop("HEADLESS", None)

        os.environ["ROS_MASTER_URI"] = self.ros_master_uri
        os.environ["ROS_HOSTNAME"] = "127.0.0.1"
        os.environ["ROS_IP"] = "127.0.0.1"
        os.environ["ROS_HOME"] = str(self.ros_home)
        os.environ["ROS_LOG_DIR"] = str(self.ros_log_dir)

        self.specs = self._build_specs()

        self._roscore_proc: Optional[ManagedProcess] = None
        self._owns_roscore = False
        self._stack_processes: List[ManagedProcess] = []
        self._monitor: Optional[MultiUavMonitor] = None
        self._command_pubs: Dict[str, rospy.Publisher] = {}
        self._spawn_model_client: Optional[rospy.ServiceProxy] = None

        self._mission_pull_clients: Dict[str, rospy.ServiceProxy] = {}
        self._mission_pull_active = False
        self._mission_pull_thread: Optional[threading.Thread] = None

    def log(self, msg: str) -> None:
        now = datetime.now().strftime("%H:%M:%S")
        print(f"[{now}] {msg}", flush=True)

    @staticmethod
    def _layout_positions(count: int, spacing_m: float) -> List[Tuple[float, float]]:
        if count <= 0:
            return []
        spacing = float(spacing_m)
        positions: List[Tuple[float, float]] = [(0.0, 0.0)]
        if count == 1:
            return positions

        ring = 1
        while len(positions) < count:
            ring_cells: List[Tuple[int, int]] = []
            for gx in range(-ring, ring + 1):
                for gy in range(-ring, ring + 1):
                    if max(abs(gx), abs(gy)) == ring:
                        ring_cells.append((gx, gy))

            def sort_key(cell: Tuple[int, int]) -> Tuple[int, int, int, int]:
                gx, gy = cell
                manhattan = abs(gx) + abs(gy)
                if gy == 0 and gx > 0:
                    orient = 0
                elif gy == 0 and gx < 0:
                    orient = 1
                elif gx == 0 and gy > 0:
                    orient = 2
                elif gx == 0 and gy < 0:
                    orient = 3
                elif gx > 0 and gy > 0:
                    orient = 4
                elif gx < 0 and gy > 0:
                    orient = 5
                elif gx < 0 and gy < 0:
                    orient = 6
                else:
                    orient = 7
                return manhattan, orient, abs(gy), abs(gx)

            ring_cells.sort(key=sort_key)
            for gx, gy in ring_cells:
                positions.append((gx * spacing, gy * spacing))
                if len(positions) >= count:
                    break
            ring += 1

        return positions

    def _build_specs(self) -> List[UavSpec]:
        layout = self._layout_positions(int(self.args.uavs), float(self.args.uav_spacing_m))
        specs: List[UavSpec] = []
        for i in range(1, int(self.args.uavs) + 1):
            base_x, base_y = layout[i - 1]
            spec = UavSpec(
                index=i,
                ns=f"uav{i}",
                model_name=f"landing_zxy_{i}",
                board_model=f"landing_board_{i}",
                marker_id=int(self.args.base_marker_id) + (i - 1) * int(self.args.marker_id_step),
                sys_id=i + 1,
                spawn_x=base_x + float(self.args.spawn_x_offset),
                spawn_y=base_y + float(self.args.spawn_y_offset),
                board_x=base_x + float(self.args.board_x_offset),
                board_y=base_y + float(self.args.board_y_offset),
                sdk_udp_port=14540 + i,
                px4_offboard_local_port=14580 + i,
                mavros_gcs_bind_port=15550 + i,
            )
            specs.append(spec)
        return specs

    def _source_chain(self, with_gazebo: bool) -> str:
        parts = [
            "source /opt/ros/noetic/setup.bash",
            f"source {shlex.quote(str(self.workspace_dir / 'devel' / 'setup.bash'))}",
            f"source {shlex.quote(str(self.project_dir / 'tools' / 'ros_local_env.sh'))}",
        ]
        if with_gazebo:
            parts.append(
                f"source {shlex.quote(str(self.px4_dir / 'Tools' / 'simulation' / 'gazebo-classic' / 'setup_gazebo.bash'))} "
                f"{shlex.quote(str(self.px4_dir))} {shlex.quote(str(self.px4_build_dir))}"
            )
        return " && ".join(parts)

    def _bash_cmd(self, command: str, with_gazebo: bool = False, ros_namespace: str = "") -> List[str]:
        chain = [self._source_chain(with_gazebo)]
        if ros_namespace:
            chain.append(f"export ROS_NAMESPACE=/{ros_namespace}")
        chain.append(command)
        return ["bash", "-lc", " && ".join(chain)]

    def _wait_until(self, name: str, timeout_s: float, predicate, sleep_s: float = 0.2) -> None:
        start = time.monotonic()
        while True:
            if predicate():
                return
            if rospy.core.is_initialized() and rospy.is_shutdown():
                raise RuntimeError(f"ROS shutdown while waiting for {name}")
            if time.monotonic() - start > timeout_s:
                raise TimeoutError(f"Timeout waiting for {name} ({timeout_s:.1f}s)")
            time.sleep(sleep_s)

    def ensure_ros_master(self) -> None:
        if rosgraph.is_master_online():
            self.log(f"ROS master already online at {self.ros_master_uri}, reusing.")
            return

        self.log(f"Starting roscore at {self.ros_master_uri} ...")
        proc = ManagedProcess(
            name="roscore",
            cmd=self._bash_cmd(f"roscore -p {self.ros_master_port}", with_gazebo=False),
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
            rospy.init_node("multi_uav_stability_test", anonymous=False, disable_signals=True)

        self._monitor = MultiUavMonitor(self.specs)
        self._command_pubs = {
            spec.ns: rospy.Publisher(f"/{spec.ns}/det_maker/command", String, queue_size=5)
            for spec in self.specs
        }

    def _ensure_mission_pull_clients(self, timeout_s: float = 2.0, log_if_missing: bool = True) -> bool:
        ok = True
        for spec in self.specs:
            if spec.ns in self._mission_pull_clients:
                continue
            service = f"/{spec.ns}/mavros/mission/pull"
            try:
                rospy.wait_for_service(service, timeout=timeout_s)
                self._mission_pull_clients[spec.ns] = rospy.ServiceProxy(service, WaypointPull)
                self.log(f"Connected {service} service.")
            except Exception as exc:  # pylint: disable=broad-except
                ok = False
                if log_if_missing:
                    self.log(f"Warning: {service} unavailable ({exc})")
        return ok

    def _mission_pull_loop(self) -> None:
        while self._mission_pull_active and not rospy.is_shutdown():
            for client in list(self._mission_pull_clients.values()):
                try:
                    client()
                except Exception:
                    pass
            time.sleep(0.8)

    def start_mission_waypoint_refresh(self) -> None:
        if self._mission_pull_active:
            return
        self._ensure_mission_pull_clients(timeout_s=6.0, log_if_missing=True)
        if not self._mission_pull_clients:
            return
        self._mission_pull_active = True
        self._mission_pull_thread = threading.Thread(target=self._mission_pull_loop, daemon=True)
        self._mission_pull_thread.start()
        self.log("Started background mission waypoint refresh for all UAVs.")

    def stop_mission_waypoint_refresh(self) -> None:
        if not self._mission_pull_active:
            return
        self._mission_pull_active = False
        if self._mission_pull_thread is not None:
            self._mission_pull_thread.join(timeout=2.0)
        self._mission_pull_thread = None

    def _write_board_model(self, spec: UavSpec, models_root: Path) -> Path:
        template_dir = self.project_dir / "gazebo" / "landing_board_zxy"
        if not template_dir.exists():
            raise RuntimeError(f"Missing board template model: {template_dir}")

        material_name = f"LandingBoardZxy/{spec.board_model}_marker"
        board_dir = models_root / spec.board_model
        scripts_dir = board_dir / "materials" / "scripts"
        textures_dir = board_dir / "materials" / "textures"
        scripts_dir.mkdir(parents=True, exist_ok=True)
        textures_dir.mkdir(parents=True, exist_ok=True)

        model_config = (template_dir / "model.config").read_text(encoding="utf-8")
        model_config = model_config.replace("landing_board_zxy", spec.board_model)
        (board_dir / "model.config").write_text(model_config, encoding="utf-8")

        model_sdf = (template_dir / "model.sdf").read_text(encoding="utf-8")
        model_sdf = model_sdf.replace('name="landing_board_zxy"', f'name="{spec.board_model}"')
        model_sdf = model_sdf.replace("<name>landing_board_zxy</name>", f"<name>{spec.board_model}</name>")
        model_sdf = model_sdf.replace("model://landing_board_zxy/", f"model://{spec.board_model}/")
        model_sdf = model_sdf.replace("<name>LandingBoardZxy/Marker</name>", f"<name>{material_name}</name>")
        (board_dir / "model.sdf").write_text(model_sdf, encoding="utf-8")

        texture_name = f"multiscale_aruco_board_marker_{spec.marker_id}.png"
        material_script = (template_dir / "materials" / "scripts" / "landing_board_zxy.material").read_text(
            encoding="utf-8"
        )
        material_script = material_script.replace("material LandingBoardZxy/Marker", f"material {material_name}")
        material_script = material_script.replace("texture multiscale_aruco_board.png", f"texture {texture_name}")
        (scripts_dir / "landing_board_zxy.material").write_text(material_script, encoding="utf-8")

        board_gen = self.project_dir / "tools" / "generate_multiscale_aruco_board.py"
        if not board_gen.exists():
            raise RuntimeError(f"Missing board generator script: {board_gen}")

        cmd = [
            "python3",
            str(board_gen),
            "--output-dir", str(textures_dir),
            "--dictionary-id", str(int(self.args.dictionary_id)),
            "--layout", "landing_zxy",
            "--board-width-mm", "100.0",
            "--board-height-mm", "100.0",
            "--dpi", str(float(self.args.board_dpi)),
            "--marker-id", str(int(spec.marker_id)),
            "--marker-size-mm", "90.0",
        ]
        subprocess.run(cmd, check=True)

        default_texture = textures_dir / "multiscale_aruco_board.png"
        target_texture = textures_dir / texture_name
        if default_texture.exists():
            default_texture.rename(target_texture)
        elif not target_texture.exists():
            raise RuntimeError(f"Generated board texture missing: {default_texture}")

        cfg_path = textures_dir / "multiscale_aruco_board_config.yaml"
        if not cfg_path.exists():
            raise RuntimeError(f"Generated board config missing: {cfg_path}")
        return cfg_path

    def _inject_camera_and_ports(self, spec: UavSpec, sdf_path: Path) -> None:
        content = sdf_path.read_text(encoding="utf-8")
        camera_fps = max(1.0, float(self.args.camera_fps))

        content = content.replace(
            "<sdk_udp_port>14540</sdk_udp_port>",
            f"<sdk_udp_port>{spec.sdk_udp_port}</sdk_udp_port>",
            1,
        )
        content = content.replace(
            "<qgc_udp_port>14550</qgc_udp_port>",
            f"<qgc_udp_port>{14550 + spec.index}</qgc_udp_port>",
            1,
        )

        camera_block = f"""
    <link name='fpv_cam_link'>
      <pose>0.0 0.0 -0.09 0 1.57079632679 0</pose>
      <inertial>
        <mass>0.001</mass>
        <inertia>
          <ixx>1e-6</ixx>
          <iyy>1e-6</iyy>
          <izz>1e-6</izz>
        </inertia>
      </inertial>
      <sensor name='camera' type='camera'>
        <always_on>1</always_on>
        <update_rate>{camera_fps:.1f}</update_rate>
        <visualize>0</visualize>
        <camera name='usb_cam_sensor'>
          <horizontal_fov>2.09439510239</horizontal_fov>
          <image>
            <width>1920</width>
            <height>1080</height>
            <format>R8G8B8</format>
          </image>
          <clip>
            <near>0.03</near>
            <far>200</far>
          </clip>
          <distortion>
            <k1>0.0</k1>
            <k2>0.0</k2>
            <k3>0.0</k3>
            <p1>0.0</p1>
            <p2>0.0</p2>
            <center>0.5 0.5</center>
          </distortion>
        </camera>
        <plugin name='camera_plugin' filename='libgazebo_ros_camera.so'>
          <alwaysOn>true</alwaysOn>
          <updateRate>{camera_fps:.1f}</updateRate>
          <robotNamespace>/{spec.ns}/{spec.model_name}</robotNamespace>
          <imageTopicName>image_raw</imageTopicName>
          <cameraInfoTopicName>camera_info</cameraInfoTopicName>
          <frameName>/robot_camera_link</frameName>
          <cameraName>usb_cam</cameraName>
          <hackBaseline>0.0</hackBaseline>
          <CxPrime>0.0</CxPrime>
          <Cx>0.0</Cx>
          <Cy>0.0</Cy>
          <focalLength>0.0</focalLength>
          <distortionK1>0.0</distortionK1>
          <distortionK2>0.0</distortionK2>
          <distortionK3>0.0</distortionK3>
          <distortionT1>0.0</distortionT1>
          <distortionT2>0.0</distortionT2>
        </plugin>
      </sensor>
    </link>
    <joint name='downward_camera_joint' type='fixed'>
      <parent>base_link</parent>
      <child>fpv_cam_link</child>
    </joint>
"""

        marker = "</model>"
        pos = content.rfind(marker)
        if pos < 0:
            raise RuntimeError(f"Failed to inject camera: cannot find </model> in {sdf_path}")

        content = content[:pos] + camera_block + "\n" + content[pos:]
        sdf_path.write_text(content, encoding="utf-8")

    def _render_uav_sdf(self, spec: UavSpec, sdf_dir: Path) -> Path:
        sdf_path = sdf_dir / f"{spec.model_name}.sdf"
        cmd = [
            "python3",
            str(self.jinja_gen),
            str(self.iris_template),
            str(self.px4_model_root),
            "--mavlink_tcp_port", str(4560 + spec.index),
            "--mavlink_udp_port", str(14560 + spec.index),
            "--mavlink_id", str(spec.sys_id),
            "--output-file", str(sdf_path),
        ]
        subprocess.run(cmd, check=True)
        self._inject_camera_and_ports(spec, sdf_path)
        return sdf_path

    def _write_uav_config(self, spec: UavSpec, cfg_dir: Path, board_cfg_path: Path) -> Path:
        base_config = Path(self.args.base_config).resolve()
        with open(base_config, "r", encoding="utf-8") as f:
            cfg = yaml.safe_load(f)
        if not isinstance(cfg, dict):
            raise RuntimeError(f"Invalid base config: {base_config}")

        params = cfg.get("parameters", {})
        if not isinstance(params, dict):
            params = {}
            cfg["parameters"] = params

        params["return_flight_mode"] = "AUTO.MISSION"
        params["camera_source"] = "ros"
        params["camera_topic"] = f"/{spec.ns}/{spec.model_name}/usb_cam/image_raw"
        params["mission_profile"] = "takeoff_only"
        params["mission_takeoff_height_m"] = float(self.args.takeoff_height_m)
        params["mission_ready_timeout_s"] = float(self.args.mission_ready_timeout_s)
        params["mission_allow_local_frame_fallback"] = False
        params["dictionary_id"] = int(self.args.dictionary_id)
        params["show_tracking_window"] = not bool(self.args.headless)

        params["gps_topic"] = f"/{spec.ns}/mavros/global_position/global"
        params["home_position_topic"] = f"/{spec.ns}/mavros/home_position/home"
        params["mission_waypoints_topic"] = f"/{spec.ns}/mavros/mission/waypoints"
        params["lidar_topic"] = f"/{spec.ns}/mavros/px4flow/ground_distance"
        params["rc_topic"] = f"/{spec.ns}/mavros/rc/in"
        params["velocity_topic"] = f"/{spec.ns}/mavros/local_position/velocity_local"

        with open(board_cfg_path, "r", encoding="utf-8") as f:
            board_cfg = yaml.safe_load(f)
        generated_layout = board_cfg.get("parameters", {}).get("marker_layout", []) if isinstance(board_cfg, dict) else []
        if not isinstance(generated_layout, list) or not generated_layout:
            raise RuntimeError(f"Invalid generated board config marker_layout: {board_cfg_path}")
        params["marker_layout"] = generated_layout
        first = generated_layout[0]
        if isinstance(first, dict) and "size_m" in first:
            params["marker_size_m"] = float(first["size_m"])

        out_path = cfg_dir / f"config_{spec.ns}.yaml"
        with open(out_path, "w", encoding="utf-8") as f:
            yaml.safe_dump(cfg, f, allow_unicode=False, sort_keys=False)
        return out_path

    def _wait_gazebo_ready(self, timeout_s: float = 30.0) -> None:
        start = time.monotonic()
        while time.monotonic() - start < timeout_s:
            probe = subprocess.run(
                self._bash_cmd("timeout 2s gz topic -e /gazebo/default/world_stats >/dev/null", with_gazebo=True),
                cwd=str(self.project_dir),
                env=self._child_env,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                check=False,
            )
            if probe.returncode == 0:
                return
            time.sleep(0.5)
        raise TimeoutError("Timed out waiting Gazebo world_stats")

    def _spawn_one_model(self, spawn_file: Path, model_name: str, x: float, y: float, z: float) -> None:
        if self._spawn_model_client is None:
            rospy.wait_for_service("/gazebo/spawn_sdf_model", timeout=10.0)
            self._spawn_model_client = rospy.ServiceProxy("/gazebo/spawn_sdf_model", SpawnModel)

        with open(spawn_file, "r", encoding="utf-8") as f:
            model_xml = f.read()

        initial_pose = Pose()
        initial_pose.position.x = float(x)
        initial_pose.position.y = float(y)
        initial_pose.position.z = float(z)
        initial_pose.orientation.w = 1.0

        try:
            resp = self._spawn_model_client(
                model_name=model_name,
                model_xml=model_xml,
                robot_namespace=f"/{model_name}",
                initial_pose=initial_pose,
                reference_frame="world",
            )
        except Exception as exc:  # pylint: disable=broad-except
            raise RuntimeError(f"Failed spawning model {model_name}: service call error: {exc}") from exc

        if not bool(resp.success):
            raise RuntimeError(f"Failed spawning model {model_name}: {resp.status_message}")

    def _prepare_sortie_assets(self, sortie_dir: Path) -> Tuple[Path, Dict[str, Path], Dict[str, Path]]:
        runtime_models_root = sortie_dir / "runtime_models"
        runtime_models_root.mkdir(parents=True, exist_ok=True)

        cfg_dir = sortie_dir / "runtime_configs"
        cfg_dir.mkdir(parents=True, exist_ok=True)

        sdf_dir = sortie_dir / "runtime_uav_sdf"
        sdf_dir.mkdir(parents=True, exist_ok=True)

        config_paths: Dict[str, Path] = {}
        sdf_paths: Dict[str, Path] = {}

        for spec in self.specs:
            board_cfg_path = self._write_board_model(spec, runtime_models_root)
            config_paths[spec.ns] = self._write_uav_config(spec, cfg_dir, board_cfg_path)
            sdf_paths[spec.ns] = self._render_uav_sdf(spec, sdf_dir)

        return runtime_models_root, config_paths, sdf_paths

    def _start_process(self, name: str, cmd: List[str], log_path: Path, cwd: Optional[Path] = None) -> ManagedProcess:
        proc = ManagedProcess(
            name=name,
            cmd=cmd,
            cwd=cwd or self.project_dir,
            log_path=log_path,
            env=self._child_env,
        )
        proc.start()
        self._stack_processes.append(proc)
        return proc

    def start_stack(self, sortie_index: int, sortie_dir: Path) -> None:
        runtime_models_root, config_paths, sdf_paths = self._prepare_sortie_assets(sortie_dir)

        gazebo_model_path = f"{runtime_models_root}:{self.project_dir / 'gazebo'}"
        child_env = dict(self._child_env)
        child_env["GAZEBO_MODEL_PATH"] = gazebo_model_path + (":" + child_env["GAZEBO_MODEL_PATH"] if child_env.get("GAZEBO_MODEL_PATH") else "")
        self._child_env = child_env

        self.log("Starting Gazebo server...")
        gz_cmd = self._bash_cmd(
            f"gzserver {shlex.quote(str(self.world_file))} --verbose -s libgazebo_ros_api_plugin.so",
            with_gazebo=True,
        )
        self._start_process("gzserver", gz_cmd, sortie_dir / "gzserver.log")
        self._wait_gazebo_ready(timeout_s=35.0)

        if not bool(self.args.headless):
            self.log("Starting Gazebo client...")
            gzclient_cmd = self._bash_cmd("gzclient --verbose", with_gazebo=True)
            self._start_process("gzclient", gzclient_cmd, sortie_dir / "gzclient.log")

        self.log("Starting PX4 instances...")
        for spec in self.specs:
            rootfs = self.px4_build_dir / "rootfs_multi" / f"sortie_{sortie_index:03d}" / spec.ns
            rootfs.mkdir(parents=True, exist_ok=True)
            px4_cmd = self._bash_cmd(
                f"export PX4_SIM_MODEL=gazebo-classic_iris && {shlex.quote(str(self.px4_build_dir / 'bin' / 'px4'))} -i {spec.index} -d {shlex.quote(str(self.px4_build_dir / 'etc'))}",
                with_gazebo=True,
            )
            self._start_process(f"px4_{spec.ns}", px4_cmd, sortie_dir / f"px4_{spec.ns}.log", cwd=rootfs)
            time.sleep(0.4)

        self.log("Spawning UAV and board models in Gazebo...")
        for spec in self.specs:
            self._spawn_one_model(sdf_paths[spec.ns], spec.model_name, spec.spawn_x, spec.spawn_y, 0.83)
            board_sdf = runtime_models_root / spec.board_model / "model.sdf"
            self._spawn_one_model(
                board_sdf,
                spec.board_model,
                spec.board_x,
                spec.board_y,
                float(self.args.board_z),
            )
            self.log(
                f"Spawned {spec.board_model} (marker_id={spec.marker_id}) at "
                f"x={spec.board_x:.2f}, y={spec.board_y:.2f}, z={float(self.args.board_z):.3f}"
            )

        self.log("Starting MAVROS + sim_rc + vision bridge + det_maker for each UAV...")
        for spec in self.specs:
            mavros_cmd = self._bash_cmd(
                (
                    f"roslaunch det_maker px4.launch "
                    f"fcu_url:=udp://:{spec.sdk_udp_port}@127.0.0.1:{spec.px4_offboard_local_port} "
                    f"gcs_url:=udp://0.0.0.0:{spec.mavros_gcs_bind_port}@127.0.0.1:6666 "
                    f"tgt_system:={spec.sys_id}"
                ),
                with_gazebo=True,
                ros_namespace=spec.ns,
            )
            self._start_process(f"mavros_{spec.ns}", mavros_cmd, sortie_dir / f"mavros_{spec.ns}.log")

            sim_rc_cmd = self._bash_cmd(
                f"python3 {shlex.quote(str(self.project_dir / 'scripts' / 'sim_rc.py'))} _mavros_ns:=mavros",
                with_gazebo=False,
                ros_namespace=spec.ns,
            )
            self._start_process(f"sim_rc_{spec.ns}", sim_rc_cmd, sortie_dir / f"sim_rc_{spec.ns}.log")

            vision_cmd = self._bash_cmd(
                (
                    f"python3 {shlex.quote(str(self.project_dir / 'scripts' / 'publish_gazebo_vision_pose.py'))} "
                    f"_model_name:={spec.model_name} _mavros_ns:=mavros _max_rate_hz:=60.0"
                ),
                with_gazebo=False,
                ros_namespace=spec.ns,
            )
            self._start_process(f"vision_{spec.ns}", vision_cmd, sortie_dir / f"vision_bridge_{spec.ns}.log")

            det_maker_cmd = self._bash_cmd(
                (
                    f"roslaunch det_maker det_maker.launch auto_debug_terminals:=false "
                    f"config_file:={shlex.quote(str(config_paths[spec.ns]))}"
                ),
                with_gazebo=False,
                ros_namespace=spec.ns,
            )
            self._start_process(f"det_maker_{spec.ns}", det_maker_cmd, sortie_dir / f"det_maker_{spec.ns}.log")

            time.sleep(0.5)

        if self._monitor is None:
            raise RuntimeError("Monitor is not initialized")
        self._monitor.begin_sortie()

        self.log("Waiting all UAV stacks ready...")
        self._wait_until(
            "all UAV stack readiness",
            self.args.startup_timeout_s,
            lambda: all(self._monitor.ready(spec) for spec in self.specs),
        )

    def stop_stack(self) -> None:
        self.stop_mission_waypoint_refresh()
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

    def run_mission_publish_for_all(self, sortie_dir: Path) -> None:
        def _run_one(spec: UavSpec) -> Tuple[str, int, Path, str]:
            cmd = self._bash_cmd(
                f"python3 {shlex.quote(str(self.project_dir / 'scripts' / 'mission_publish.py'))} _mavros_ns:=mavros",
                with_gazebo=False,
                ros_namespace=spec.ns,
            )
            log_path = sortie_dir / f"mission_publish_{spec.ns}.log"
            self.log(f"Starting mission_publish for {spec.ns} (parallel) ...")
            try:
                with open(log_path, "w", encoding="utf-8") as log_file:
                    result = subprocess.run(
                        cmd,
                        cwd=str(self.project_dir),
                        stdout=log_file,
                        stderr=subprocess.STDOUT,
                        env=self._child_env,
                        timeout=self.args.mission_publish_timeout_s,
                        check=False,
                    )
                return spec.ns, int(result.returncode), log_path, ""
            except subprocess.TimeoutExpired:
                return spec.ns, 124, log_path, "timeout"
            except Exception as exc:  # pylint: disable=broad-except
                return spec.ns, 125, log_path, str(exc)

        failures: List[str] = []
        max_workers = max(1, len(self.specs))
        with concurrent.futures.ThreadPoolExecutor(max_workers=max_workers) as executor:
            futures = [executor.submit(_run_one, spec) for spec in self.specs]
            for fut in concurrent.futures.as_completed(futures):
                ns, code, log_path, err = fut.result()
                if code == 0:
                    self.log(f"mission_publish done for {ns}.")
                else:
                    reason = f"rc={code}"
                    if err:
                        reason += f" ({err})"
                    failures.append(f"{ns}: {reason}, log={log_path}")

        if failures:
            raise RuntimeError("mission_publish failed: " + "; ".join(failures))

    def wait_all_final_waypoints(self) -> None:
        if self._monitor is None:
            raise RuntimeError("Monitor is not initialized")

        self.log("Waiting all UAVs reach final waypoint...")
        start = time.monotonic()
        last_log = 0.0
        while True:
            reached = [self._monitor.final_waypoint_reached(spec) for spec in self.specs]
            if all(reached):
                self.log("All UAVs reached final waypoint.")
                return
            elapsed = time.monotonic() - start
            if elapsed > self.args.to_final_timeout_s:
                details = []
                for spec in self.specs:
                    seq, total = self._monitor.mission_progress(spec)
                    details.append(f"{spec.ns}: {seq}/{total}")
                raise TimeoutError(
                    f"Timeout waiting final waypoints ({self.args.to_final_timeout_s:.1f}s): " + ", ".join(details)
                )
            if elapsed - last_log >= 5.0:
                details = []
                for spec in self.specs:
                    seq, total = self._monitor.mission_progress(spec)
                    details.append(f"{spec.ns}: {seq}/{total}")
                self.log("Mission progress: " + ", ".join(details))
                last_log = elapsed
            time.sleep(0.2)

    def send_return_command_all(self) -> None:
        self.log("Publishing return_home command for all UAVs...")
        for _ in range(8):
            for spec in self.specs:
                pub = self._command_pubs.get(spec.ns)
                if pub is not None:
                    pub.publish(String(data="return_home"))
            time.sleep(0.12)

    def wait_all_landing_results(self, sortie_index: int, t0: float) -> List[UavResult]:
        if self._monitor is None:
            raise RuntimeError("Monitor is not initialized")

        pending = {spec.ns: spec for spec in self.specs}
        resolved: Dict[str, UavResult] = {}

        start = time.monotonic()
        last_log = 0.0

        while pending:
            now = time.monotonic()
            if now - start > self.args.landing_timeout_s:
                for ns, spec in list(pending.items()):
                    dx, dy, dz, xy = self._monitor.current_center_error(spec)
                    resolved[ns] = UavResult(
                        sortie_index=sortie_index,
                        uav_index=spec.index,
                        namespace=spec.ns,
                        marker_id=spec.marker_id,
                        success=False,
                        result="FAIL",
                        reason="landing_timeout",
                        elapsed_s=now - t0,
                        dx_m=dx,
                        dy_m=dy,
                        dz_m=dz,
                        xy_error_m=xy,
                    )
                    pending.pop(ns, None)
                break

            finished = []
            for ns, spec in pending.items():
                if self._monitor.landing_success(spec):
                    dx, dy, dz, xy = self._monitor.current_center_error(spec)
                    resolved[ns] = UavResult(
                        sortie_index=sortie_index,
                        uav_index=spec.index,
                        namespace=spec.ns,
                        marker_id=spec.marker_id,
                        success=True,
                        result="SUCCESS",
                        reason="landed",
                        elapsed_s=now - t0,
                        dx_m=dx,
                        dy_m=dy,
                        dz_m=dz,
                        xy_error_m=xy,
                    )
                    finished.append(ns)
                elif self._monitor.landing_failed_prompt(spec):
                    resolved[ns] = UavResult(
                        sortie_index=sortie_index,
                        uav_index=spec.index,
                        namespace=spec.ns,
                        marker_id=spec.marker_id,
                        success=False,
                        result="FAIL",
                        reason=self._monitor.recovery_status(spec) or "recovery_prompt",
                        elapsed_s=now - t0,
                        dx_m=None,
                        dy_m=None,
                        dz_m=None,
                        xy_error_m=None,
                    )
                    finished.append(ns)

            for ns in finished:
                pending.pop(ns, None)

            if now - last_log >= 5.0:
                states = []
                for spec in self.specs:
                    if spec.ns in pending:
                        states.append(f"{spec.ns}:{self._monitor.autonomy_state(spec) or 'n/a'}")
                    else:
                        states.append(f"{spec.ns}:done")
                self.log("Landing states: " + ", ".join(states))
                last_log = now

            time.sleep(0.2)

        return [resolved[spec.ns] for spec in sorted(self.specs, key=lambda s: s.index)]

    def _fmt_float(self, value: Optional[float], ndigits: int = 3) -> str:
        if value is None:
            return "n/a"
        return f"{value:.{ndigits}f}"

    @staticmethod
    def _normalize_reason(reason: str, limit: int = 120) -> str:
        text = str(reason).strip().replace("\n", " ").replace("\r", " ")
        text = re.sub(r"\s+", " ", text)
        if not text:
            return "sortie_error"
        if len(text) > limit:
            return text[: limit - 3] + "..."
        return text

    def _build_sortie_failure_results(self, sortie_index: int, t0: float, reason: str) -> List[UavResult]:
        normalized = self._normalize_reason(reason)
        now = time.monotonic()
        rows: List[UavResult] = []
        for spec in sorted(self.specs, key=lambda s: s.index):
            dx, dy, dz, xy = (None, None, None, None)
            if self._monitor is not None:
                try:
                    dx, dy, dz, xy = self._monitor.current_center_error(spec)
                except Exception:  # pylint: disable=broad-except
                    pass
            rows.append(
                UavResult(
                    sortie_index=sortie_index,
                    uav_index=spec.index,
                    namespace=spec.ns,
                    marker_id=spec.marker_id,
                    success=False,
                    result="FAIL",
                    reason=normalized,
                    elapsed_s=max(0.0, now - t0),
                    dx_m=dx,
                    dy_m=dy,
                    dz_m=dz,
                    xy_error_m=xy,
                )
            )
        return rows

    def print_summary_table(self, results: List[UavResult]) -> None:
        print("")
        print("Multi-UAV Sortie Summary")
        print("| Sortie | UAV | Namespace | MarkerID | Result | Reason | Elapsed(s) | dx(m) | dy(m) | dz(m) | xy_error(m) |")
        print("| --- | --- | --- | --- | --- | --- | ---: | ---: | ---: | ---: | ---: |")
        for r in results:
            print(
                f"| {r.sortie_index} | {r.uav_index} | {r.namespace} | {r.marker_id} | {r.result} | {r.reason} | "
                f"{r.elapsed_s:.1f} | {self._fmt_float(r.dx_m)} | {self._fmt_float(r.dy_m)} | "
                f"{self._fmt_float(r.dz_m)} | {self._fmt_float(r.xy_error_m)} |"
            )

        success_count = sum(1 for r in results if r.success)
        print("")
        print(f"Total records: {len(results)}")
        print(f"Successful landings: {success_count}")

    def save_csv(self, results: List[UavResult]) -> Path:
        csv_path = self.output_dir / "summary.csv"
        with open(csv_path, "w", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            writer.writerow([
                "sortie",
                "uav",
                "namespace",
                "marker_id",
                "result",
                "success",
                "reason",
                "elapsed_s",
                "dx_m",
                "dy_m",
                "dz_m",
                "xy_error_m",
            ])
            for r in results:
                writer.writerow([
                    r.sortie_index,
                    r.uav_index,
                    r.namespace,
                    r.marker_id,
                    r.result,
                    int(r.success),
                    r.reason,
                    f"{r.elapsed_s:.3f}",
                    "" if r.dx_m is None else f"{r.dx_m:.6f}",
                    "" if r.dy_m is None else f"{r.dy_m:.6f}",
                    "" if r.dz_m is None else f"{r.dz_m:.6f}",
                    "" if r.xy_error_m is None else f"{r.xy_error_m:.6f}",
                ])
        return csv_path

    def run(self) -> int:
        all_results: List[UavResult] = []
        interrupted = False

        self.ensure_ros_master()
        self.init_ros()

        try:
            for sortie_idx in range(1, int(self.args.sorties) + 1):
                if interrupted:
                    break
                self.log(f"=== Sortie {sortie_idx}/{self.args.sorties} ===")
                sortie_dir = self.output_dir / f"sortie_{sortie_idx:03d}"
                sortie_dir.mkdir(parents=True, exist_ok=True)
                t0 = time.monotonic()
                sortie_results: List[UavResult] = []

                try:
                    self.start_stack(sortie_idx, sortie_dir)
                    self._ensure_mission_pull_clients(timeout_s=6.0, log_if_missing=True)
                    self.start_mission_waypoint_refresh()

                    self.run_mission_publish_for_all(sortie_dir)
                    self.wait_all_final_waypoints()
                    self.send_return_command_all()
                    sortie_results = self.wait_all_landing_results(sortie_idx, t0)
                except KeyboardInterrupt:
                    interrupted = True
                    self.log("KeyboardInterrupt received, stopping after cleanup and saving partial summary.")
                    sortie_results = self._build_sortie_failure_results(sortie_idx, t0, "keyboard_interrupt")
                except Exception as exc:  # pylint: disable=broad-except
                    self.log(f"Sortie {sortie_idx} failed: {exc}")
                    sortie_results = self._build_sortie_failure_results(sortie_idx, t0, str(exc))
                finally:
                    self.stop_stack()

                all_results.extend(sortie_results)
                if sortie_idx < int(self.args.sorties):
                    self.log(f"Inter-sortie wait: {self.args.inter_sortie_wait_s:.1f}s")
                    time.sleep(max(0.0, self.args.inter_sortie_wait_s))
        finally:
            self.stop_roscore_if_owned()

        self.print_summary_table(all_results)
        csv_path = self.save_csv(all_results)
        self.log(f"CSV saved: {csv_path}")
        return 0


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Single-Gazebo multi-UAV AUTO.MISSION stability test."
    )
    parser.add_argument("--sorties", type=int, default=1, help="Number of sorties.")
    parser.add_argument("--uavs", type=int, default=3, help="Number of UAVs in one Gazebo.")
    parser.add_argument("--output-dir", default="", help="Optional output directory.")

    parser.add_argument("--ros-master-port", type=int, default=11315, help="ROS master port.")
    parser.add_argument("--startup-timeout-s", type=float, default=180.0, help="Stack startup timeout.")
    parser.add_argument("--mission-publish-timeout-s", type=float, default=180.0, help="mission_publish timeout.")
    parser.add_argument("--to-final-timeout-s", type=float, default=240.0, help="Final waypoint timeout.")
    parser.add_argument("--landing-timeout-s", type=float, default=300.0, help="Landing result timeout.")
    parser.add_argument("--inter-sortie-wait-s", type=float, default=5.0, help="Wait time between sorties.")

    parser.add_argument(
        "--uav-spacing-m",
        type=float,
        default=2.0,
        help="UAV layout spacing in meters. Default 2m.",
    )
    parser.add_argument(
        "--spawn-x-offset",
        "--spawn-x",
        dest="spawn_x_offset",
        type=float,
        default=0.0,
        help="Global x offset applied to all UAV spawn positions.",
    )
    parser.add_argument(
        "--spawn-y-offset",
        dest="spawn_y_offset",
        type=float,
        default=0.0,
        help="Global y offset applied to all UAV spawn positions.",
    )
    parser.add_argument(
        "--board-x-offset",
        "--board-x",
        dest="board_x_offset",
        type=float,
        default=0.0,
        help="Global x offset applied to all board positions.",
    )
    parser.add_argument(
        "--board-y-offset",
        dest="board_y_offset",
        type=float,
        default=0.0,
        help="Global y offset applied to all board positions.",
    )
    parser.add_argument(
        "--board-z",
        type=float,
        default=0.03,
        help="Board spawn z. Use >0 to avoid embedding into asphalt_plane.",
    )
    parser.add_argument("--takeoff-height-m", type=float, default=5.0, help="Takeoff height for takeoff-only mission.")
    parser.add_argument(
        "--mission-ready-timeout-s",
        type=float,
        default=120.0,
        help="mission_publish ready-wait timeout before failing.",
    )

    parser.add_argument("--base-marker-id", type=int, default=10, help="Marker id for uav1.")
    parser.add_argument("--marker-id-step", type=int, default=1, help="Marker id increment per UAV.")
    parser.add_argument("--dictionary-id", type=int, default=20, help="OpenCV dictionary id.")
    parser.add_argument("--board-dpi", type=float, default=600.0, help="Generated board texture DPI.")
    parser.add_argument(
        "--camera-fps",
        type=float,
        default=20.0,
        help="Gazebo camera update rate (FPS) for each UAV. Lower is lighter.",
    )

    parser.add_argument("--headless", action="store_true", help="Run without gzclient GUI.")
    parser.add_argument(
        "--world-file",
        default=str(Path(__file__).resolve().parent / "worlds" / "single_flight_base.world"),
        help="Gazebo world file. Default is flat base world (sun + ground_plane).",
    )

    parser.add_argument(
        "--base-config",
        default=str(Path(__file__).resolve().parents[2] / "config" / "config.yaml"),
        help="Base det_maker config yaml.",
    )
    parser.add_argument(
        "--px4-dir",
        default=os.environ.get("PX4_DIR", "/home/zxy/my_project/PX4-Autopilot"),
        help="PX4 source directory.",
    )
    parser.add_argument(
        "--px4-build-dir",
        default=os.environ.get("PX4_BUILD_DIR", "/home/zxy/my_project/PX4-Autopilot/build/px4_sitl_default"),
        help="PX4 build directory.",
    )
    return parser.parse_args()


def main() -> int:
    args = parse_args()

    if args.sorties <= 0:
        print("--sorties must be > 0", file=sys.stderr)
        return 2
    if args.uavs <= 0:
        print("--uavs must be > 0", file=sys.stderr)
        return 2

    tester = MultiUavStabilityTester(args)
    return tester.run()


if __name__ == "__main__":
    sys.exit(main())
