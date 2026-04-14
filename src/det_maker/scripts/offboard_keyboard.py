#!/usr/bin/env python3

import math
import select
import sys
import termios
import tty

import rospy
from geometry_msgs.msg import PoseStamped
from mavros_msgs.srv import CommandBool, SetMode


def get_key(settings):
    tty.setraw(sys.stdin.fileno())
    rlist, _, _ = select.select([sys.stdin], [], [], 0.1)
    key = sys.stdin.read(1) if rlist else ""
    termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
    return key


def print_status(pose, yaw, publishing_enabled):
    mode_text = "ON" if publishing_enabled else "OFF"
    print(
        f"publish:{mode_text} "
        f"x:{pose.pose.position.x:.2f} "
        f"y:{pose.pose.position.y:.2f} "
        f"z:{pose.pose.position.z:.2f} "
        f"yaw:{yaw:.2f}"
    )


if __name__ == "__main__":
    settings = termios.tcgetattr(sys.stdin)

    rospy.init_node("offboard_keyboard")

    local_pos_pub = rospy.Publisher(
        "/mavros/setpoint_position/local", PoseStamped, queue_size=10
    )

    rospy.wait_for_service("/mavros/cmd/arming")
    rospy.wait_for_service("/mavros/set_mode")

    arming_client = rospy.ServiceProxy("/mavros/cmd/arming", CommandBool)
    set_mode_client = rospy.ServiceProxy("/mavros/set_mode", SetMode)

    rate = rospy.Rate(20)

    pose = PoseStamped()
    pose.pose.position.x = 0.0
    pose.pose.position.y = 0.0
    pose.pose.position.z = 2.0

    yaw = 0.0
    publishing_enabled = True

    print("Sending initial setpoints...")
    for _ in range(100):
        local_pos_pub.publish(pose)
        rate.sleep()

    print("Switching to OFFBOARD...")
    set_mode_client(base_mode=0, custom_mode="OFFBOARD")

    print("Arming...")
    arming_client(True)

    print("Ready")
    print("w/s/a/d: xy move   i/k: z move   j/l: yaw")
    print("P: stop sending setpoints   M: resume sending setpoints   q: quit")

    try:
        while not rospy.is_shutdown():
            key = get_key(settings)
            state_changed = False

            if key == "w":
                pose.pose.position.x += 0.2
            elif key == "s":
                pose.pose.position.x -= 0.2
            elif key == "a":
                pose.pose.position.y += 0.2
            elif key == "d":
                pose.pose.position.y -= 0.2
            elif key == "i":
                pose.pose.position.z += 0.2
            elif key == "k":
                pose.pose.position.z -= 0.2
            elif key == "j":
                yaw += 0.1
            elif key == "l":
                yaw -= 0.1
            elif key in ("p", "P"):
                if publishing_enabled:
                    publishing_enabled = False
                    state_changed = True
                    print("Setpoint publishing paused")
            elif key in ("m", "M"):
                if not publishing_enabled:
                    publishing_enabled = True
                    state_changed = True
                    print("Setpoint publishing resumed")
            elif key == "q":
                print("Exit")
                break

            pose.pose.orientation.z = math.sin(yaw / 2.0)
            pose.pose.orientation.w = math.cos(yaw / 2.0)

            if publishing_enabled:
                local_pos_pub.publish(pose)

            if key or state_changed:
                print_status(pose, yaw, publishing_enabled)

            rate.sleep()
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
