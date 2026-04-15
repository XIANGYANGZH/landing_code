#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import math
import sys
import time
from typing import List, Optional, Tuple

import rospy
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import CommandCode, HomePosition, ParamValue, State, Waypoint
from mavros_msgs.srv import CommandBool, ParamSet, SetMode, WaypointClear, WaypointPush
from sensor_msgs.msg import NavSatFix


class MissionPublisher:
    def __init__(self) -> None:
        self.current_state: Optional[State] = None
        self.current_pose: Optional[PoseStamped] = None
        self.current_gps: Optional[NavSatFix] = None
        self.current_home: Optional[HomePosition] = None

        self.return_flight_mode = self._get_param("return_flight_mode", "AUTO.RTL")
        self.allow_home_position_as_dock = self._get_param("allow_home_position_as_dock", False)
        self.dock_lat = self._get_param("dock_lat", float("nan"))
        self.dock_lon = self._get_param("dock_lon", float("nan"))
        self.dock_alt = self._get_param("dock_alt", float("nan"))
        self.gps_topic = self._get_param("gps_topic", "/mavros/global_position/global")
        self.home_position_topic = self._get_param("home_position_topic", "/mavros/home_position/home")

        self.takeoff_height_m = 3.0
        self.waypoints_local_enu: List[Tuple[float, float, float]] = [
            (1.0, 0.0, 3.0),
            (8.0, 0.0, 3.0),
            (8.0, 8.0, 3.0),
            (-8.0, 8.0, 3.0),
            (-8.0, -8.0, 3.0),
        ]
        # Mission tuning knobs (edit these directly when needed).
        self.mission_speed_mps = 1.0
        self.waypoint_hold_s = 1.2
        self.waypoint_accept_radius_m = 0.8

        rospy.Subscriber("/mavros/state", State, self._state_cb, queue_size=10)
        rospy.Subscriber("/mavros/local_position/pose", PoseStamped, self._pose_cb, queue_size=10)
        rospy.Subscriber(self.gps_topic, NavSatFix, self._gps_cb, queue_size=10)
        rospy.Subscriber(self.home_position_topic, HomePosition, self._home_cb, queue_size=10)

        rospy.loginfo("Waiting for MAVROS services...")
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
    def _get_param(name: str, default):
        # det_maker.launch loads config under /parameters/*
        if rospy.has_param(f"/parameters/{name}"):
            return rospy.get_param(f"/parameters/{name}")
        if rospy.has_param(f"~{name}"):
            return rospy.get_param(f"~{name}")
        return default

    def _state_cb(self, msg: State) -> None:
        self.current_state = msg

    def _pose_cb(self, msg: PoseStamped) -> None:
        self.current_pose = msg

    def _gps_cb(self, msg: NavSatFix) -> None:
        self.current_gps = msg

    def _home_cb(self, msg: HomePosition) -> None:
        self.current_home = msg

    @staticmethod
    def _gps_usable(gps: Optional[NavSatFix]) -> bool:
        if gps is None:
            return False
        if not math.isfinite(gps.latitude) or not math.isfinite(gps.longitude):
            return False
        if abs(gps.latitude) > 90.0 or abs(gps.longitude) > 180.0:
            return False
        return True

    @staticmethod
    def _dock_configured(dock_lat: float, dock_lon: float, dock_alt: float) -> bool:
        return (
            math.isfinite(dock_lat) and
            math.isfinite(dock_lon) and
            math.isfinite(dock_alt) and
            abs(dock_lat) <= 90.0 and
            abs(dock_lon) <= 180.0
        )

    @staticmethod
    def _home_usable(home: Optional[HomePosition]) -> bool:
        if home is None:
            return False
        geo = home.geo
        return (
            math.isfinite(geo.latitude) and
            math.isfinite(geo.longitude) and
            math.isfinite(geo.altitude) and
            abs(geo.latitude) <= 90.0 and
            abs(geo.longitude) <= 180.0
        )

    def wait_ready(self, timeout_s: float = 20.0) -> None:
        deadline = time.monotonic() + timeout_s
        need_home_for_rtl = (
            self.return_flight_mode == "AUTO.RTL" and
            not self._dock_configured(self.dock_lat, self.dock_lon, self.dock_alt)
        )
        rate = rospy.Rate(20)
        while not rospy.is_shutdown():
            connected = self.current_state is not None and self.current_state.connected
            pose_ok = self.current_pose is not None
            gps_ok = self._gps_usable(self.current_gps)
            home_ok = self._home_usable(self.current_home)
            if connected and pose_ok and gps_ok and (home_ok or not need_home_for_rtl):
                return
            if time.monotonic() > deadline:
                extra = " + home_position" if need_home_for_rtl else ""
                raise rospy.ROSException(
                    f"Timeout waiting for FCU connection/local pose/global GPS{extra}."
                )
            rate.sleep()

    def _local_to_global(self,
                         target_x_m: float,
                         target_y_m: float,
                         ref_local_x_m: float,
                         ref_local_y_m: float,
                         ref_lat_deg: float,
                         ref_lon_deg: float) -> Tuple[float, float]:
        # ROS local frame is ENU: x=east, y=north, z=up.
        delta_east_m = target_x_m - ref_local_x_m
        delta_north_m = target_y_m - ref_local_y_m

        earth_radius_m = 6378137.0
        lat_rad = math.radians(ref_lat_deg)

        d_lat = delta_north_m / earth_radius_m
        d_lon = delta_east_m / max(1e-6, earth_radius_m * math.cos(lat_rad))

        target_lat_deg = ref_lat_deg + math.degrees(d_lat)
        target_lon_deg = ref_lon_deg + math.degrees(d_lon)
        return target_lat_deg, target_lon_deg

    @staticmethod
    def _yaw_deg_from_local_points(p_from: Tuple[float, float, float],
                                   p_to: Tuple[float, float, float]) -> float:
        # local ENU: x=east, y=north
        delta_east = p_to[0] - p_from[0]
        delta_north = p_to[1] - p_from[1]
        yaw_deg = math.degrees(math.atan2(delta_east, delta_north))
        if yaw_deg < 0.0:
            yaw_deg += 360.0
        return yaw_deg

    def _set_px4_param_real(self, param_id: str, value: float) -> None:
        req = ParamValue()
        req.integer = 0
        req.real = float(value)
        resp = self.param_set_client(param_id=param_id, value=req)
        if not resp.success:
            raise rospy.ROSException(f"Failed to set PX4 param {param_id}={value}")

    def apply_mission_speed(self) -> None:
        speed = max(0.2, float(self.mission_speed_mps))
        self._set_px4_param_real("MPC_XY_CRUISE", speed)
        # Keep max speed above cruise so cruise setting can take effect.
        self._set_px4_param_real("MPC_XY_VEL_MAX", max(speed + 0.3, 1.0))
        rospy.loginfo("Applied mission speed via PX4 params: MPC_XY_CRUISE=%.2f", speed)

    def build_waypoints(self) -> List[Waypoint]:
        assert self.current_pose is not None
        assert self.current_gps is not None

        ref_local_x = self.current_pose.pose.position.x
        ref_local_y = self.current_pose.pose.position.y
        ref_local_z = self.current_pose.pose.position.z
        ref_lat = self.current_gps.latitude
        ref_lon = self.current_gps.longitude

        rospy.loginfo(
            "Mission reference local ENU: x=%.3f y=%.3f z=%.3f",
            ref_local_x,
            ref_local_y,
            ref_local_z,
        )
        rospy.loginfo(
            "Mission reference global: lat=%.8f lon=%.8f",
            ref_lat,
            ref_lon,
        )

        mission: List[Waypoint] = []

        takeoff_wp = Waypoint()
        takeoff_wp.frame = Waypoint.FRAME_GLOBAL_REL_ALT
        takeoff_wp.command = CommandCode.NAV_TAKEOFF
        takeoff_wp.is_current = True
        takeoff_wp.autocontinue = True
        takeoff_wp.param1 = 0.0
        takeoff_wp.param2 = 0.0
        takeoff_wp.param3 = 0.0
        takeoff_wp.param4 = float("nan")
        takeoff_wp.x_lat = ref_lat
        takeoff_wp.y_long = ref_lon
        takeoff_wp.z_alt = self.takeoff_height_m
        mission.append(takeoff_wp)

        for index, (x, y, z) in enumerate(self.waypoints_local_enu):
            wp_lat, wp_lon = self._local_to_global(x, y, ref_local_x, ref_local_y, ref_lat, ref_lon)
            wp = Waypoint()
            wp.frame = Waypoint.FRAME_GLOBAL_REL_ALT
            wp.command = CommandCode.NAV_WAYPOINT
            wp.is_current = False
            wp.autocontinue = True
            wp.param1 = self.waypoint_hold_s
            wp.param2 = self.waypoint_accept_radius_m
            wp.param3 = 0.0
            if index < len(self.waypoints_local_enu) - 1:
                wp.param4 = self._yaw_deg_from_local_points(
                    self.waypoints_local_enu[index],
                    self.waypoints_local_enu[index + 1],
                )
            else:
                wp.param4 = float("nan")
            wp.x_lat = wp_lat
            wp.y_long = wp_lon
            wp.z_alt = z
            mission.append(wp)

        last_x, last_y, last_z = self.waypoints_local_enu[-1]
        hold_lat, hold_lon = self._local_to_global(last_x, last_y, ref_local_x, ref_local_y, ref_lat, ref_lon)
        hold_wp = Waypoint()
        hold_wp.frame = Waypoint.FRAME_GLOBAL_REL_ALT
        hold_wp.command = CommandCode.NAV_LOITER_UNLIM
        hold_wp.is_current = False
        hold_wp.autocontinue = False
        hold_wp.param1 = 0.0
        hold_wp.param2 = 0.0
        hold_wp.param3 = 0.0
        hold_wp.param4 = float("nan")
        hold_wp.x_lat = hold_lat
        hold_wp.y_long = hold_lon
        hold_wp.z_alt = last_z
        mission.append(hold_wp)

        return mission

    def upload_and_start(self) -> None:
        self.wait_ready()
        self.apply_mission_speed()
        mission = self.build_waypoints()

        rospy.loginfo(
            "State-machine alignment: return_flight_mode=%s gps_topic=%s home_topic=%s dock_configured=%s",
            self.return_flight_mode,
            self.gps_topic,
            self.home_position_topic,
            "true" if self._dock_configured(self.dock_lat, self.dock_lon, self.dock_alt) else "false",
        )

        rospy.loginfo("Clearing previous mission...")
        clear_resp = self.clear_client()
        if not clear_resp.success:
            raise rospy.ROSException("Failed to clear old mission.")

        rospy.loginfo("Uploading %d mission items...", len(mission))
        push_resp = self.push_client(start_index=0, waypoints=mission)
        if not push_resp.success:
            raise rospy.ROSException(
                f"Mission upload failed, transferred={push_resp.wp_transfered}."
            )

        rospy.loginfo("Mission uploaded, transferred=%d", push_resp.wp_transfered)

        if self.current_state is not None and not self.current_state.armed:
            rospy.loginfo("Arming vehicle...")
            arm_resp = self.arming_client(True)
            if not arm_resp.success:
                raise rospy.ROSException("Failed to arm vehicle.")
        else:
            rospy.loginfo("Vehicle already armed, skipping arm request.")

        rospy.sleep(0.5)

        rospy.loginfo("Requesting AUTO.MISSION mode...")
        mode_resp = self.set_mode_client(base_mode=0, custom_mode="AUTO.MISSION")
        if not mode_resp.mode_sent:
            raise rospy.ROSException("Failed to send AUTO.MISSION mode request.")

        rospy.loginfo("Mission started.")
        rospy.loginfo("Mission summary:")
        rospy.loginfo(
            "  speed=%.2fm/s hold=%.2fs accept_radius=%.2fm",
            self.mission_speed_mps,
            self.waypoint_hold_s,
            self.waypoint_accept_radius_m,
        )
        rospy.loginfo("  1. TAKEOFF to %.2fm (GLOBAL_REL_ALT)", self.takeoff_height_m)
        summary_index = 2
        for index, (x, y, z) in enumerate(self.waypoints_local_enu):
            if index < len(self.waypoints_local_enu) - 1:
                yaw_deg = self._yaw_deg_from_local_points(
                    self.waypoints_local_enu[index],
                    self.waypoints_local_enu[index + 1],
                )
                rospy.loginfo(
                    "  %d. WAYPOINT from local ENU target (%.2f, %.2f, %.2f), hold %.1fs then yaw %.1fdeg",
                    summary_index,
                    x,
                    y,
                    z,
                    self.waypoint_hold_s,
                    yaw_deg,
                )
            else:
                rospy.loginfo(
                    "  %d. WAYPOINT from local ENU target (%.2f, %.2f, %.2f)",
                    summary_index,
                    x,
                    y,
                    z,
                )
            summary_index += 1
        rospy.loginfo(
            "  %d. LOITER_UNLIM at final waypoint converted from local ENU (%.2f, %.2f, %.2f)",
            summary_index,
            self.waypoints_local_enu[-1][0],
            self.waypoints_local_enu[-1][1],
            self.waypoints_local_enu[-1][2],
        )


def main() -> int:
    rospy.init_node("mission_publish", anonymous=False)
    try:
        node = MissionPublisher()
        node.upload_and_start()
    except rospy.ROSInterruptException:
        return 1
    except Exception as exc:  # pylint: disable=broad-except
        rospy.logerr("mission_publish failed: %s", exc)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
