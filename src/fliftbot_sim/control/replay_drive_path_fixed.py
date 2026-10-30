#!/usr/bin/env python3
"""Separate smooth-steering launcher; the proven replay remains untouched."""
import rclpy

from . import replay_drive_path as stable_replay
from .gt_path_follow_fixed import command as fixed_command


def main():
    # DrivePathReplay resolves this module-level callback on every tick.  Swap
    # it only in this dedicated process; the original executable is unchanged.
    stable_replay.gt_command = fixed_command
    rclpy.init()
    node = stable_replay.DrivePathReplay()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        try:
            node.pub.publish(stable_replay.Twist())
        except Exception:
            pass
        try:
            node.destroy_node()
        except Exception:
            pass
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
