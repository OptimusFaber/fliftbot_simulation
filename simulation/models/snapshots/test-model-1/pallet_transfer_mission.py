#!/usr/bin/env python3
"""Fixed marchroute with active fork lift.

Driving convention: head (+X) forward, forks (-X) rear.
Pickup: approach → face slot → BACK onto pallet → lift forks → extract.
Cargo stays STATIC (set_pose only) so boxes do not drift.
"""
from __future__ import annotations

import math
import subprocess
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node


def yaw_from_quat(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def ang_diff(a, b):
    return (a - b + math.pi) % (2.0 * math.pi) - math.pi


class PalletTransferMission(Node):
    SPAWN_XYYAW = (0.0, 2.5, math.pi / 2.0)
    # Fork mid under pallet when carried
    FORK_CARRY_X = -0.85
    FORK_DOWN = 0.0
    FORK_UP = 0.22

    STATION_A = (-2.475, 3.60)
    STATION_B = (2.475, 1.20)
    # Head away from wall; back forks into pallet
    APPROACH_A = (-0.95, 3.60)
    INSERT_A = (-1.575, 3.60)
    APPROACH_B = (0.95, 1.20)
    INSERT_B = (1.575, 1.20)

    PATH_A_TO_B = [
        (-0.95, 3.60),
        (-0.40, 3.20),
        (0.00, 2.50),
        (0.40, 1.80),
        (0.95, 1.20),
    ]
    PATH_B_TO_A = [
        (0.95, 1.20),
        (0.40, 1.80),
        (0.00, 2.50),
        (-0.40, 3.20),
        (-0.95, 3.60),
    ]
    PATH_AWAY_FROM_B = [(0.95, 1.20), (0.40, 1.80), (0.0, 2.50)]
    PATH_AWAY_FROM_A = [(-0.95, 3.60), (-0.40, 3.00), (0.0, 2.50)]

    # yaw=0: head +X east, forks into A (west). yaw=pi: forks into B (east).
    YAW_A = 0.0
    YAW_B = math.pi
    PALLET_YAW = math.pi / 2.0

    def __init__(self):
        super().__init__('pallet_transfer_mission')
        self.declare_parameter('loops', 0)
        self.declare_parameter('lin_speed', 0.50)
        self.declare_parameter('ang_speed', 0.185)
        self.declare_parameter('world', 'loader_polygon')
        self.declare_parameter('cargo_name', 'cargo_pallet')
        self.declare_parameter('model_name', 'flifltbot')

        self.loops = int(self.get_parameter('loops').value)
        self.v = float(self.get_parameter('lin_speed').value)
        self.w = float(self.get_parameter('ang_speed').value)
        self.world = self.get_parameter('world').get_parameter_value().string_value
        self.cargo = self.get_parameter('cargo_name').get_parameter_value().string_value
        self.model = self.get_parameter('model_name').get_parameter_value().string_value

        self.pose = None
        self.carrying = False
        self.fork_z = self.FORK_DOWN
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Odometry, '/odom', self._odom, 10)
        self.create_timer(0.05, self._tick)

        self.state = 'wait_odom'
        self.loop_i = 0
        self.hold_until = 0.0
        self.waypoints = []
        self.wp_i = 0
        self.face_yaw = None
        self.after_path = None
        self.phase = 'boot'
        self.reverse = False
        self._last_log = 0.0
        self._last_attach = 0.0
        self._last_fork = 0.0

        self.get_logger().info(
            f'Fork pickup route A{self.STATION_A}<->B{self.STATION_B} '
            f'(head forward, forks rear) model={self.model}'
        )

    def world_to_odom_xy(self, wx, wy):
        sx, sy, syaw = self.SPAWN_XYYAW
        dx, dy = wx - sx, wy - sy
        c, s = math.cos(syaw), math.sin(syaw)
        return (c * dx + s * dy, -s * dx + c * dy)

    def world_to_odom_yaw(self, wyaw):
        return ang_diff(wyaw, self.SPAWN_XYYAW[2])

    def odom_to_world_xy(self, ox, oy):
        sx, sy, syaw = self.SPAWN_XYYAW
        c, s = math.cos(syaw), math.sin(syaw)
        return sx + c * ox - s * oy, sy + s * ox + c * oy

    def _odom(self, msg: Odometry):
        p = msg.pose.pose.position
        self.pose = (p.x, p.y, yaw_from_quat(msg.pose.pose.orientation))
        if self.state == 'wait_odom':
            self.state = 'run'
            self._set_fork(self.FORK_DOWN)
            self._start_pick_a()
            self.get_logger().info('Odometry OK — fork marchroute start')

    def _stop(self):
        self.cmd_pub.publish(Twist())

    def _set_fork(self, z: float):
        self.fork_z = max(self.FORK_DOWN, min(self.FORK_UP, float(z)))
        try:
            subprocess.run(
                [
                    'ign', 'topic', '-t', f'/model/{self.model}/fork_cmd',
                    '-m', 'ignition.msgs.Double',
                    '-p', f'data: {self.fork_z}',
                ],
                check=False, capture_output=True, text=True, timeout=0.8,
            )
        except Exception as e:
            self.get_logger().warn(f'fork_cmd: {e}')
        self._last_fork = time.time()

    def _path_odom(self, world_pts):
        return [self.world_to_odom_xy(x, y) for x, y in world_pts]

    def _begin_path(self, world_pts, face_yaw_w, after, reverse=False):
        self.waypoints = self._path_odom(world_pts)
        self.wp_i = 0
        self.face_yaw = None if face_yaw_w is None else self.world_to_odom_yaw(face_yaw_w)
        self.after_path = after
        self.reverse = reverse
        self.phase = 'follow'
        self.get_logger().info(
            f'ROUTE → {after}: {len(self.waypoints)} wps reverse={reverse}'
        )

    def _drive_toward(self, tx, ty, stop_dist=0.35):
        x, y, yaw = self.pose
        dx, dy = tx - x, ty - y
        dist = math.hypot(dx, dy)
        if dist < stop_dist:
            self._stop()
            return True
        bearing = math.atan2(dy, dx)
        if self.reverse:
            # Back up: face away from target, negative linear.x
            err = ang_diff(bearing + math.pi, yaw)
            cmd = Twist()
            if abs(err) > 0.28:
                cmd.angular.z = self.w if err > 0 else -self.w
            else:
                cmd.linear.x = -self.v * 0.7
                cmd.angular.z = max(-self.w, min(self.w, 1.5 * err))
        else:
            err = ang_diff(bearing, yaw)
            cmd = Twist()
            if abs(err) > 0.30:
                cmd.angular.z = self.w if err > 0 else -self.w
            else:
                cmd.linear.x = self.v
                cmd.angular.z = max(-self.w, min(self.w, 1.5 * err))
        self.cmd_pub.publish(cmd)
        now = time.time()
        if now - self._last_log > 2.0:
            wx, wy = self.odom_to_world_xy(x, y)
            self.get_logger().info(
                f'dist={dist:.2f} cmd=({cmd.linear.x:.2f},{cmd.angular.z:.2f}) '
                f'world≈({wx:.2f},{wy:.2f}) fork={self.fork_z:.2f}'
            )
            self._last_log = now
        return False

    def _face(self, desired_yaw, tol=0.10):
        err = ang_diff(desired_yaw, self.pose[2])
        if abs(err) < tol:
            self._stop()
            return True
        cmd = Twist()
        cmd.angular.z = self.w if err > 0 else -self.w
        self.cmd_pub.publish(cmd)
        return False

    def _set_cargo_pose(self, x, y, z, yaw):
        req = (
            f'name: "{self.cargo}", '
            f'position: {{x: {x}, y: {y}, z: {z}}}, '
            f'orientation: {{z: {math.sin(yaw/2):.6f}, w: {math.cos(yaw/2):.6f}}}'
        )
        try:
            subprocess.run(
                [
                    'ign', 'service', '-s', f'/world/{self.world}/set_pose',
                    '--reqtype', 'ignition.msgs.Pose',
                    '--reptype', 'ignition.msgs.Boolean',
                    '--timeout', '400',
                    '--req', req,
                ],
                check=False, capture_output=True, text=True, timeout=1.5,
            )
        except Exception as e:
            self.get_logger().warn(f'set_pose: {e}')

    def _attach_cargo_to_forks(self):
        ox, oy, yaw_o = self.pose
        wx, wy = self.odom_to_world_xy(ox, oy)
        wyaw = yaw_o + self.SPAWN_XYYAW[2]
        cx = wx + self.FORK_CARRY_X * math.cos(wyaw)
        cy = wy + self.FORK_CARRY_X * math.sin(wyaw)
        # Deck rides on raised forks
        cz = 0.02 + self.fork_z
        self._set_cargo_pose(cx, cy, cz, wyaw + math.pi / 2.0)

    def _place_cargo(self, station):
        self._set_cargo_pose(station[0], station[1], 0.0, self.PALLET_YAW)

    def _start_pick_a(self):
        self.loop_i += 1
        self.get_logger().info(f'=== cycle {self.loop_i}: approach A (head first) ===')
        self._set_fork(self.FORK_DOWN)
        self._begin_path([self.APPROACH_A], self.YAW_A, 'insert_a')

    def _on_insert_a(self):
        self.get_logger().info('BACK into A with forks')
        self._begin_path([self.INSERT_A], self.YAW_A, 'lift_a', reverse=True)

    def _on_lift_a(self):
        self.get_logger().info('LIFT forks @ A (pick pallet+boxes)')
        self._stop()
        self._set_fork(self.FORK_UP)
        self.carrying = True
        self._attach_cargo_to_forks()
        self.hold_until = time.time() + 1.2
        self.after_path = 'extract_a'
        self.phase = 'idle'

    def _on_extract_a(self):
        self.get_logger().info('EXTRACT from A (drive head-forward)')
        self._begin_path([self.APPROACH_A], None, 'go_b')

    def _on_go_b(self):
        self._begin_path(self.PATH_A_TO_B, self.YAW_B, 'insert_b')

    def _on_insert_b(self):
        self.get_logger().info('BACK into B with forks')
        self._begin_path([self.INSERT_B], self.YAW_B, 'drop_b', reverse=True)

    def _on_drop_b(self):
        self.get_logger().info('LOWER forks @ B (drop)')
        self._stop()
        self._set_fork(self.FORK_DOWN)
        self.carrying = False
        self._place_cargo(self.STATION_B)
        self.hold_until = time.time() + 1.0
        self.after_path = 'leave_b'
        self.phase = 'idle'

    def _on_leave_b(self):
        self._begin_path(self.PATH_AWAY_FROM_B, None, 'approach_b_pick')

    def _on_approach_b_pick(self):
        self.get_logger().info('approach B to pick')
        self._set_fork(self.FORK_DOWN)
        self._begin_path([self.APPROACH_B], self.YAW_B, 'insert_b_pick')

    def _on_insert_b_pick(self):
        self._begin_path([self.INSERT_B], self.YAW_B, 'lift_b', reverse=True)

    def _on_lift_b(self):
        self.get_logger().info('LIFT forks @ B')
        self._stop()
        self._set_fork(self.FORK_UP)
        self.carrying = True
        self._attach_cargo_to_forks()
        self.hold_until = time.time() + 1.2
        self.after_path = 'extract_b'
        self.phase = 'idle'

    def _on_extract_b(self):
        self._begin_path([self.APPROACH_B], None, 'go_a')

    def _on_go_a(self):
        self._begin_path(self.PATH_B_TO_A, self.YAW_A, 'insert_a_drop')

    def _on_insert_a_drop(self):
        self._begin_path([self.INSERT_A], self.YAW_A, 'drop_a', reverse=True)

    def _on_drop_a(self):
        self.get_logger().info('LOWER forks @ A (drop)')
        self._stop()
        self._set_fork(self.FORK_DOWN)
        self.carrying = False
        self._place_cargo(self.STATION_A)
        self.hold_until = time.time() + 1.0
        self.after_path = 'leave_a'
        self.phase = 'idle'

    def _on_leave_a(self):
        self._begin_path(self.PATH_AWAY_FROM_A, None, 'after_away_a')

    def _on_after_away_a(self):
        if self.loops > 0 and self.loop_i >= self.loops:
            self.get_logger().info('Done')
            self._stop()
            self.state = 'done'
            return
        self._start_pick_a()

    def _finish(self):
        actions = {
            'insert_a': self._on_insert_a,
            'lift_a': self._on_lift_a,
            'extract_a': self._on_extract_a,
            'go_b': self._on_go_b,
            'insert_b': self._on_insert_b,
            'drop_b': self._on_drop_b,
            'leave_b': self._on_leave_b,
            'approach_b_pick': self._on_approach_b_pick,
            'insert_b_pick': self._on_insert_b_pick,
            'lift_b': self._on_lift_b,
            'extract_b': self._on_extract_b,
            'go_a': self._on_go_a,
            'insert_a_drop': self._on_insert_a_drop,
            'drop_a': self._on_drop_a,
            'leave_a': self._on_leave_a,
            'after_away_a': self._on_after_away_a,
        }
        fn = actions.get(self.after_path)
        self.after_path = None
        if fn:
            fn()

    def _tick(self):
        if self.state != 'run' or self.pose is None:
            return
        now = time.time()
        # Keep fork command + cargo glued while carrying
        if now - self._last_fork > 0.25:
            self._set_fork(self.fork_z)
        if now < self.hold_until:
            if self.carrying:
                self._attach_cargo_to_forks()
            else:
                self._stop()
            return
        if self.carrying and now - self._last_attach > 0.12:
            self._attach_cargo_to_forks()
            self._last_attach = now
        if self.phase == 'idle' and self.after_path:
            self._finish()
            return
        if self.phase != 'follow':
            return
        if self.wp_i < len(self.waypoints):
            if self._drive_toward(*self.waypoints[self.wp_i]):
                self.wp_i += 1
            return
        if self.face_yaw is not None and not self._face(self.face_yaw):
            return
        self.phase = 'idle'
        self._finish()


def main():
    rclpy.init()
    node = PalletTransferMission()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
