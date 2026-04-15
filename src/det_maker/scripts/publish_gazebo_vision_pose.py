#!/usr/bin/env python3
import rospy
from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import PoseStamped, TwistStamped


class GazeboVisionPoseBridge:
    def __init__(self):
        self.model_name = rospy.get_param("~model_name", "landing_zxy")
        self.frame_id = rospy.get_param("~frame_id", "map")
        self.mavros_ns = self._normalize_ns(rospy.get_param("~mavros_ns", "mavros"))
        self.max_rate_hz = float(rospy.get_param("~max_rate_hz", 60.0))
        self.min_period = rospy.Duration(0.0 if self.max_rate_hz <= 0.0 else 1.0 / self.max_rate_hz)
        self.last_pub_time = rospy.Time(0)

        self.pose_pub = rospy.Publisher(self._mavros("vision_pose/pose"), PoseStamped, queue_size=10)
        self.speed_pub = rospy.Publisher(self._mavros("vision_speed/speed_twist"), TwistStamped, queue_size=10)
        self.sub = rospy.Subscriber("/gazebo/model_states", ModelStates, self.model_states_cb, queue_size=1)

    @staticmethod
    def _normalize_ns(ns_text: str) -> str:
        text = str(ns_text).strip()
        if not text:
            return "mavros"
        if text.startswith("/"):
            text = text[1:]
        return text.rstrip("/")

    def _mavros(self, suffix: str) -> str:
        if not self.mavros_ns:
            return suffix.lstrip("/")
        return f"{self.mavros_ns}/{suffix.lstrip('/')}"

    def model_states_cb(self, msg):
        try:
            index = msg.name.index(self.model_name)
        except ValueError:
            return

        now = rospy.Time.now()
        if self.min_period.to_sec() > 0.0 and now - self.last_pub_time < self.min_period:
            return
        self.last_pub_time = now

        pose_msg = PoseStamped()
        pose_msg.header.stamp = now
        pose_msg.header.frame_id = self.frame_id
        pose_msg.pose = msg.pose[index]
        self.pose_pub.publish(pose_msg)

        twist_msg = TwistStamped()
        twist_msg.header = pose_msg.header
        twist_msg.twist = msg.twist[index]
        self.speed_pub.publish(twist_msg)


def main():
    rospy.init_node("publish_gazebo_vision_pose")
    GazeboVisionPoseBridge()
    rospy.spin()


if __name__ == "__main__":
    main()
