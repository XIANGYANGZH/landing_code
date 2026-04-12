#!/usr/bin/env python3
import rospy
from geometry_msgs.msg import PoseStamped
from mavros_msgs.srv import CommandBool, SetMode
import sys, select, termios, tty
import math

def getKey():
    tty.setraw(sys.stdin.fileno())
    rlist, _, _ = select.select([sys.stdin], [], [], 0.1)
    if rlist:
        key = sys.stdin.read(1)
    else:
        key = ''
    termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
    return key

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
    pose.pose.position.x = 0
    pose.pose.position.y = 0
    pose.pose.position.z = 2.0

    yaw = 0

    print("Sending setpoints...")

    # 先发一段 setpoint（必须）
    for i in range(100):
        local_pos_pub.publish(pose)
        rate.sleep()

    print("Switching to OFFBOARD...")
    set_mode_client(base_mode=0, custom_mode="OFFBOARD")

    print("Arming...")
    arming_client(True)

    print("Ready! Control with keyboard")

    while not rospy.is_shutdown():
        key = getKey()

        # 平移控制
        if key == 'w':
            pose.pose.position.x += 0.2
        elif key == 's':
            pose.pose.position.x -= 0.2
        elif key == 'a':
            pose.pose.position.y += 0.2
        elif key == 'd':
            pose.pose.position.y -= 0.2
        elif key == 'i':
            pose.pose.position.z += 0.2
        elif key == 'k':
            pose.pose.position.z -= 0.2

        # 偏航控制
        elif key == 'j':
            yaw += 0.1
        elif key == 'l':
            yaw -= 0.1

        elif key == 'q':
            print("Exit")
            break

        # 转换 yaw → quaternion
        pose.pose.orientation.z = math.sin(yaw / 2.0)
        pose.pose.orientation.w = math.cos(yaw / 2.0)

        local_pos_pub.publish(pose)

        print(f"x:{pose.pose.position.x:.2f} "
              f"y:{pose.pose.position.y:.2f} "
              f"z:{pose.pose.position.z:.2f} "
              f"yaw:{yaw:.2f}")

        rate.sleep()
