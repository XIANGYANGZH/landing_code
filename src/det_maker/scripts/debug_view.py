#!/usr/bin/env python3

import argparse
import os
import threading
import time

import rospy
from std_msgs.msg import String


class DebugView:
    def __init__(self, topic: str, title: str) -> None:
        self._topic = topic
        self._title = title
        self._lock = threading.Lock()
        self._last_text = "Waiting for debug data..."
        self._last_update_wall_time = 0.0
        self._subscriber = rospy.Subscriber(topic, String, self._callback, queue_size=5)

    def _callback(self, msg: String) -> None:
        with self._lock:
            self._last_text = msg.data
            self._last_update_wall_time = time.time()

    def render(self, stale_timeout_s: float) -> str:
        with self._lock:
            text = self._last_text
            last_update_wall_time = self._last_update_wall_time

        age_text = "n/a"
        stale_text = "WAITING"
        if last_update_wall_time > 0.0:
            age_s = max(0.0, time.time() - last_update_wall_time)
            age_text = f"{age_s:.2f}s"
            stale_text = "STALE" if age_s > stale_timeout_s else "LIVE"

        lines = [
            self._title,
            f"Topic: {self._topic}",
            f"Status: {stale_text}  Last update: {age_text}",
            "-" * 72,
            text,
            "",
            "Close this window or press Ctrl+C to stop this view.",
        ]
        return "\n".join(lines)


def main() -> None:
    parser = argparse.ArgumentParser(description="Simple terminal viewer for det_maker debug text topics.")
    parser.add_argument("--topic", required=True, help="ROS topic name that publishes std_msgs/String.")
    parser.add_argument("--title", required=True, help="Window title and header text.")
    parser.add_argument("--refresh-rate", type=float, default=5.0, help="Screen refresh rate in Hz.")
    parser.add_argument("--stale-timeout", type=float, default=1.5, help="Mark data stale after this many seconds.")
    args = parser.parse_args()

    node_name = "det_maker_debug_view"
    rospy.init_node(node_name, anonymous=True)

    viewer = DebugView(args.topic, args.title)
    rate_hz = max(1.0, args.refresh_rate)
    rate = rospy.Rate(rate_hz)

    while not rospy.is_shutdown():
        screen = viewer.render(max(0.1, args.stale_timeout))
        print("\033[2J\033[H", end="")
        print(screen, flush=True)
        rate.sleep()


if __name__ == "__main__":
    main()
