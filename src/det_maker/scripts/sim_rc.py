#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import select
import sys
import termios
import tty
from typing import List

import rospy
from mavros_msgs.msg import ManualControl, OverrideRCIn
from mavros_msgs.srv import SetMode
from std_msgs.msg import String


def clamp_pwm(value: int) -> int:
    return max(1000, min(2000, int(value)))


def build_override_channels(ch_values: List[int]) -> List[int]:
    channels = [OverrideRCIn.CHAN_NOCHANGE] * 18
    for i, val in enumerate(ch_values[:18]):
        channels[i] = clamp_pwm(val)
    return channels


def normalize_mode_name(mode_text: str) -> str:
    text = mode_text.strip().upper()
    aliases = {
        "1": "STABILIZED",
        "S": "STABILIZED",
        "STAB": "STABILIZED",
        "STABILIZE": "STABILIZED",
        "STABILIZED": "STABILIZED",
        "自稳": "STABILIZED",
        "2": "ALTCTL",
        "A": "ALTCTL",
        "ALT": "ALTCTL",
        "ALTCTL": "ALTCTL",
        "高度": "ALTCTL",
        "3": "POSCTL",
        "P": "POSCTL",
        "POS": "POSCTL",
        "POSCTL": "POSCTL",
        "位置": "POSCTL",
    }
    return aliases.get(text, "")


def normalize_ns(ns_text: str) -> str:
    text = str(ns_text).strip()
    if not text:
        return "mavros"
    if text.startswith("/"):
        text = text[1:]
    return text.rstrip("/")


def join_ns(ns_prefix: str, suffix: str) -> str:
    if not ns_prefix:
        return suffix.lstrip("/")
    return f"{ns_prefix}/{suffix.lstrip('/')}"


def main() -> None:
    rospy.init_node("sim_rc", anonymous=False)

    rate_hz = float(rospy.get_param("~rate_hz", 30.0))
    use_manual_control = bool(rospy.get_param("~use_manual_control", True))
    use_rc_override = bool(rospy.get_param("~use_rc_override", True))
    enable_keyboard_mode_switch = bool(rospy.get_param("~enable_keyboard_mode_switch", True))
    mavros_ns = normalize_ns(rospy.get_param("~mavros_ns", "mavros"))

    # MAVLink MANUAL_CONTROL neutral values:
    # x/y/r in [-1000, 1000], z in [0, 1000].
    manual_x = float(rospy.get_param("~manual_x", 0.0))
    manual_y = float(rospy.get_param("~manual_y", 0.0))
    manual_z = float(rospy.get_param("~manual_z", 500.0))
    manual_r = float(rospy.get_param("~manual_r", 0.0))
    manual_buttons = int(rospy.get_param("~manual_buttons", 0))

    # RC override neutral values (roll, pitch, throttle, yaw, ch5..ch8).
    default_channels = [1500, 1500, 1000, 1500, 1500, 1500, 1500, 1500]
    rc_channels = rospy.get_param("~rc_channels", default_channels)
    if not isinstance(rc_channels, list) or len(rc_channels) < 4:
        rospy.logwarn("~rc_channels invalid, using defaults")
        rc_channels = default_channels
    rc_channels = [clamp_pwm(v) for v in rc_channels]

    manual_topic = join_ns(mavros_ns, "manual_control/send")
    override_topic = join_ns(mavros_ns, "rc/override")
    set_mode_service = join_ns(mavros_ns, "set_mode")

    pub_manual = rospy.Publisher(manual_topic, ManualControl, queue_size=20)
    pub_override = rospy.Publisher(override_topic, OverrideRCIn, queue_size=20)
    rospy.wait_for_service(set_mode_service)
    set_mode_client = rospy.ServiceProxy(set_mode_service, SetMode)

    def request_mode(custom_mode: str) -> None:
        try:
            response = set_mode_client(base_mode=0, custom_mode=custom_mode)
            if response.mode_sent:
                rospy.loginfo("sim_rc mode request sent: %s", custom_mode)
            else:
                rospy.logwarn("sim_rc mode request rejected: %s", custom_mode)
        except rospy.ServiceException as exc:
            rospy.logwarn("sim_rc mode request failed (%s): %s", custom_mode, str(exc))

    def mode_cmd_callback(msg: String) -> None:
        mode = normalize_mode_name(msg.data)
        if not mode:
            rospy.logwarn("sim_rc unsupported mode command: '%s'", msg.data)
            return
        request_mode(mode)

    rospy.Subscriber("~mode_cmd", String, mode_cmd_callback, queue_size=5)

    rospy.loginfo(
        "sim_rc started: rate=%.1fHz manual_control=%s rc_override=%s",
        rate_hz,
        "on" if use_manual_control else "off",
        "on" if use_rc_override else "off",
    )
    rospy.loginfo(
        "manual=(x=%.0f y=%.0f z=%.0f r=%.0f buttons=%d) rc_channels=%s",
        manual_x,
        manual_y,
        manual_z,
        manual_r,
        manual_buttons,
        rc_channels,
    )
    rospy.loginfo("Mode switch: publish to ~mode_cmd or press keyboard keys [1=STABILIZED, 2=ALTCTL, 3=POSCTL]")

    keyboard_active = False
    keyboard_fd = None
    keyboard_old_settings = None
    if enable_keyboard_mode_switch and sys.stdin.isatty():
        keyboard_fd = sys.stdin.fileno()
        keyboard_old_settings = termios.tcgetattr(keyboard_fd)
        tty.setcbreak(keyboard_fd)
        keyboard_active = True
    elif enable_keyboard_mode_switch:
        rospy.logwarn("sim_rc keyboard mode switch disabled: stdin is not a TTY")

    loop = rospy.Rate(max(1.0, rate_hz))
    try:
        while not rospy.is_shutdown():
            stamp = rospy.Time.now()

            if keyboard_active and keyboard_fd is not None:
                readable, _, _ = select.select([sys.stdin], [], [], 0.0)
                if readable:
                    key = sys.stdin.read(1)
                    mode = normalize_mode_name(key)
                    if mode:
                        request_mode(mode)

            if use_manual_control:
                msg = ManualControl()
                msg.header.stamp = stamp
                msg.x = manual_x
                msg.y = manual_y
                msg.z = manual_z
                msg.r = manual_r
                msg.buttons = manual_buttons
                pub_manual.publish(msg)

            if use_rc_override:
                msg = OverrideRCIn()
                msg.channels = build_override_channels(rc_channels)
                pub_override.publish(msg)

            loop.sleep()
    finally:
        if keyboard_active and keyboard_fd is not None and keyboard_old_settings is not None:
            termios.tcsetattr(keyboard_fd, termios.TCSADRAIN, keyboard_old_settings)


if __name__ == "__main__":
    main()
