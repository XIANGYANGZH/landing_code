#!/usr/bin/env python3

import os
import shlex
import shutil
import subprocess

import rospy


PANE_CONFIGS = [
    ("/det_maker/debug/flight", "det_maker Flight Debug"),
    ("/det_maker/debug/vision", "det_maker Vision Debug"),
    ("/det_maker/debug/control", "det_maker Control Debug"),
]


def build_terminal_command(title: str, shell_command: str):
    terminal = None
    for candidate in ("gnome-terminal", "x-terminal-emulator", "xfce4-terminal", "konsole", "xterm"):
        if shutil.which(candidate):
            terminal = candidate
            break

    if terminal is None:
        rospy.logwarn("No supported terminal emulator found; skip launching debug terminals.")
        return None

    if terminal == "gnome-terminal":
        return [terminal, f"--title={title}", "--", "bash", "-lc", shell_command]
    if terminal == "xfce4-terminal":
        return [terminal, "--title", title, "--hold", "-e", f"bash -lc {shlex.quote(shell_command)}"]
    if terminal == "konsole":
        return [terminal, "--new-tab", "-p", f"tabtitle={title}", "-e", "bash", "-lc", shell_command]
    if terminal == "xterm":
        return [terminal, "-T", title, "-e", "bash", "-lc", shell_command]

    return [terminal, "-T", title, "-e", "bash", "-lc", shell_command]


def main() -> None:
    rospy.init_node("det_maker_debug_terminals", anonymous=False)

    if not os.environ.get("DISPLAY"):
        rospy.logwarn("DISPLAY is not set; skip launching debug terminals.")
        return

    package_name = rospy.get_param("~package_name", "det_maker")
    rospy.sleep(1.0)

    launched_any = False
    for topic, title in PANE_CONFIGS:
        view_command = (
            f"rosrun {shlex.quote(package_name)} debug_view.py "
            f"--topic {shlex.quote(topic)} "
            f"--title {shlex.quote(title)}"
        )
        terminal_command = build_terminal_command(title, view_command)
        if terminal_command is None:
            break
        try:
            subprocess.Popen(terminal_command)
            launched_any = True
        except Exception as exc:  # pragma: no cover
            rospy.logwarn("Failed to launch debug terminal '%s': %s", title, exc)

    if launched_any:
        rospy.loginfo("det_maker debug terminals launched.")
    else:
        rospy.logwarn("No det_maker debug terminals were launched.")


if __name__ == "__main__":
    main()
