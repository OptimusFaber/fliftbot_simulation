#!/usr/bin/env python3
"""Logical forklift scenario (test-model-2).

Sequence at each station:
  1) Drive HEAD-FIRST to approach (aligned with pallet Y)
  2) Face so FORKS point into pallet holes
  3) BACK slowly until forks are under the deck
  4) Lift forks, seat pallet on forks
  5) Drive HEAD-FIRST out
  6) Transit corridor to other station → repeat place/pick

Pallet is STATIC — set_pose only on lift/carry/drop (no jumping).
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

    # Geometry: fork mid under pallet center when inserted
    FORK_CARRY_X = -0.85
    FORK_DOWN = 0.0
    FORK_UP = 0.22

    STATION_A = (-2.475, 3.60)
    STATION_B = (2.475, 1.20)

    # Approach far enough to turn/align; insert = forks centered under pallet
    # robot_x = pallet_x - FORK_CARRY_X * cos(yaw)
    # yaw_A=0 → INSERT_A.x = -2.475 - (-0.85) = -1.625
    # yaw_B=π → INSERT_B.x =  2.475 - (-0.85)*(-1) = 1.625
    APPROACH_A = (-0.55, 3.60)
    PREINSERT_A = (-1.15, 3.60)   # lined up, still clear of pallet
    INSERT_A = (-1.625, 3.60)

    APPROACH_B = (0.55, 1.20)
    PREINSERT_B = (1.15, 1.20)
    INSERT_B = (1.625, 1.20)

    CORRIDOR = (0.0, 2.50)

    YAW_A = 0.0      # head east, forks west into A
    YAW_B = math.pi  # head west, forks east into B
    PALLET_YAW = 0.0

    def __init__(self):
        super().__init__('pallet_transfer_mission')
        self.declare_parameter('loops', 0)
        self.declare_parameter('lin_speed', 0.40)
        self.declare_parameter('ang_speed', 0.16)
        self.declare_parameter('insert_speed', 0.18)
        self.declare_parameter('world', 'loader_polygon')
        self.declare_parameter('cargo_name', 'cargo_pallet')
        self.declare_parameter('model_name', 'flifltbot')

        self.loops = int(self.get_parameter('loops').value)
        self.v = float(self.get_parameter('lin_speed').value)
        self.w = float(self.get_parameter('ang_speed').value)
        self.v_ins = float(self.get_parameter('insert_speed').value)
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
        self.phase = 'idle'
        self.loop_i = 0
        self.hold_until = 0.0
        self.step_i = 0
        self.steps = []  # list of dicts
        self._last_log = 0.0
        self._last_fork = 0.0
        self._last_attach = 0.0

        self.get_logger().info(
            'Logical fork scenario: align → back into holes → lift → carry → lower'
        )

    # --- frames ---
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
            self._place_cargo(self.STATION_A)
            self.loop_i = 1
            self._queue_pick_a()
            self.get_logger().info('Odometry OK — start cycle 1')

    def _stop(self):
        self.cmd_pub.publish(Twist())

    # --- actuators ---
    def _set_fork(self, z: float):
        self.fork_z = max(0.0, min(0.80, float(z)))
        try:
            subprocess.run(
                [
                    'ign', 'topic', '-t', f'/model/{self.model}/fork_cmd',
                    '-m', 'ignition.msgs.Double',
                    '-p', f'data: {self.fork_z}',
                ],
                check=False, capture_output=True, text=True, timeout=0.6,
            )
        except Exception as e:
            self.get_logger().warn(f'fork_cmd: {e}')
        self._last_fork = time.time()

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
                    '--timeout', '300',
                    '--req', req,
                ],
                check=False, capture_output=True, text=True, timeout=1.2,
            )
        except Exception as e:
            self.get_logger().warn(f'set_pose: {e}')

    def _attach_cargo_to_forks(self):
        ox, oy, yaw_o = self.pose
        wx, wy = self.odom_to_world_xy(ox, oy)
        wyaw = yaw_o + self.SPAWN_XYYAW[2]
        cx = wx + self.FORK_CARRY_X * math.cos(wyaw)
        cy = wy + self.FORK_CARRY_X * math.sin(wyaw)
        cz = 0.02 + self.fork_z
        # pallet +X // robot +X
        self._set_cargo_pose(cx, cy, cz, wyaw)

    def _place_cargo(self, station):
        self._set_cargo_pose(station[0], station[1], 0.0, self.PALLET_YAW)

    # --- motion primitives ---
    def _drive_to(self, tx_o, ty_o, reverse=False, slow=False, stop_dist=0.28):
        x, y, yaw = self.pose
        dx, dy = tx_o - x, ty_o - y
        dist = math.hypot(dx, dy)
        if dist < stop_dist:
            self._stop()
            return True
        bearing = math.atan2(dy, dx)
        v = self.v_ins if slow else self.v
        cmd = Twist()
        if reverse:
            err = ang_diff(bearing + math.pi, yaw)
            if abs(err) > 0.22:
                cmd.angular.z = self.w if err > 0 else -self.w
            else:
                cmd.linear.x = -v
                cmd.angular.z = max(-self.w, min(self.w, 1.8 * err))
        else:
            err = ang_diff(bearing, yaw)
            if abs(err) > 0.25:
                cmd.angular.z = self.w if err > 0 else -self.w
            else:
                cmd.linear.x = v
                cmd.angular.z = max(-self.w, min(self.w, 1.8 * err))
        self.cmd_pub.publish(cmd)
        now = time.time()
        if now - self._last_log > 2.0:
            wx, wy = self.odom_to_world_xy(x, y)
            self.get_logger().info(
                f'{self.phase} dist={dist:.2f} rev={reverse} '
                f'world≈({wx:.2f},{wy:.2f}) fork={self.fork_z:.2f}'
            )
            self._last_log = now
        return False

    def _face(self, yaw_o, tol=0.08):
        err = ang_diff(yaw_o, self.pose[2])
        if abs(err) < tol:
            self._stop()
            return True
        cmd = Twist()
        cmd.angular.z = self.w if err > 0 else -self.w
        self.cmd_pub.publish(cmd)
        return False

    # --- scenario queues ---
    def _w(self, wx, wy):
        return self.world_to_odom_xy(wx, wy)

    def _queue_pick_a(self):
        """Pick at A: approach → face → creep → insert → lift → extract → corridor."""
        ya = self.world_to_odom_yaw(self.YAW_A)
        self.steps = [
            {'op': 'log', 'msg': f'=== cycle {self.loop_i}: PICK A ==='},
            {'op': 'fork', 'z': self.FORK_DOWN},
            {'op': 'goto', 'xy': self._w(*self.APPROACH_A), 'rev': False},
            {'op': 'face', 'yaw': ya},
            {'op': 'goto', 'xy': self._w(*self.PREINSERT_A), 'rev': False, 'slow': True},
            {'op': 'face', 'yaw': ya},
            {'op': 'log', 'msg': 'BACK into pallet holes @ A'},
            {'op': 'goto', 'xy': self._w(*self.INSERT_A), 'rev': True, 'slow': True, 'stop': 0.18},
            {'op': 'face', 'yaw': ya},
            {'op': 'stop'},
            {'op': 'log', 'msg': 'LIFT @ A'},
            {'op': 'fork', 'z': self.FORK_UP},
            {'op': 'pick'},
            {'op': 'wait', 't': 1.4},
            {'op': 'log', 'msg': 'EXTRACT A (head forward)'},
            {'op': 'goto', 'xy': self._w(*self.APPROACH_A), 'rev': False},
            {'op': 'goto', 'xy': self._w(*self.CORRIDOR), 'rev': False},
            {'op': 'call', 'fn': self._queue_place_b},
        ]
        self.step_i = 0
        self.phase = 'run_steps'

    def _queue_place_b(self):
        yb = self.world_to_odom_yaw(self.YAW_B)
        self.steps = [
            {'op': 'log', 'msg': '=== PLACE B ==='},
            {'op': 'goto', 'xy': self._w(*self.APPROACH_B), 'rev': False},
            {'op': 'face', 'yaw': yb},
            {'op': 'goto', 'xy': self._w(*self.PREINSERT_B), 'rev': False, 'slow': True},
            {'op': 'face', 'yaw': yb},
            {'op': 'log', 'msg': 'BACK to place @ B'},
            {'op': 'goto', 'xy': self._w(*self.INSERT_B), 'rev': True, 'slow': True, 'stop': 0.18},
            {'op': 'stop'},
            {'op': 'log', 'msg': 'LOWER @ B'},
            {'op': 'fork', 'z': self.FORK_DOWN},
            {'op': 'drop', 'station': self.STATION_B},
            {'op': 'wait', 't': 1.2},
            {'op': 'goto', 'xy': self._w(*self.APPROACH_B), 'rev': False},
            {'op': 'goto', 'xy': self._w(*self.CORRIDOR), 'rev': False},
            {'op': 'call', 'fn': self._queue_pick_b},
        ]
        self.step_i = 0

    def _queue_pick_b(self):
        yb = self.world_to_odom_yaw(self.YAW_B)
        self.steps = [
            {'op': 'log', 'msg': '=== PICK B ==='},
            {'op': 'fork', 'z': self.FORK_DOWN},
            {'op': 'goto', 'xy': self._w(*self.APPROACH_B), 'rev': False},
            {'op': 'face', 'yaw': yb},
            {'op': 'goto', 'xy': self._w(*self.PREINSERT_B), 'rev': False, 'slow': True},
            {'op': 'face', 'yaw': yb},
            {'op': 'log', 'msg': 'BACK into pallet holes @ B'},
            {'op': 'goto', 'xy': self._w(*self.INSERT_B), 'rev': True, 'slow': True, 'stop': 0.18},
            {'op': 'face', 'yaw': yb},
            {'op': 'stop'},
            {'op': 'log', 'msg': 'LIFT @ B'},
            {'op': 'fork', 'z': self.FORK_UP},
            {'op': 'pick'},
            {'op': 'wait', 't': 1.4},
            {'op': 'goto', 'xy': self._w(*self.APPROACH_B), 'rev': False},
            {'op': 'goto', 'xy': self._w(*self.CORRIDOR), 'rev': False},
            {'op': 'call', 'fn': self._queue_place_a},
        ]
        self.step_i = 0

    def _queue_place_a(self):
        ya = self.world_to_odom_yaw(self.YAW_A)
        self.steps = [
            {'op': 'log', 'msg': '=== PLACE A ==='},
            {'op': 'goto', 'xy': self._w(*self.APPROACH_A), 'rev': False},
            {'op': 'face', 'yaw': ya},
            {'op': 'goto', 'xy': self._w(*self.PREINSERT_A), 'rev': False, 'slow': True},
            {'op': 'face', 'yaw': ya},
            {'op': 'log', 'msg': 'BACK to place @ A'},
            {'op': 'goto', 'xy': self._w(*self.INSERT_A), 'rev': True, 'slow': True, 'stop': 0.18},
            {'op': 'stop'},
            {'op': 'log', 'msg': 'LOWER @ A'},
            {'op': 'fork', 'z': self.FORK_DOWN},
            {'op': 'drop', 'station': self.STATION_A},
            {'op': 'wait', 't': 1.2},
            {'op': 'goto', 'xy': self._w(*self.APPROACH_A), 'rev': False},
            {'op': 'goto', 'xy': self._w(*self.CORRIDOR), 'rev': False},
            {'op': 'call', 'fn': self._queue_next_cycle},
        ]
        self.step_i = 0

    def _queue_next_cycle(self):
        if self.loops > 0 and self.loop_i >= self.loops:
            self.get_logger().info('Done')
            self._stop()
            self.state = 'done'
            self.steps = []
            return
        self.loop_i += 1
        self._queue_pick_a()

    def _run_step(self):
        if self.step_i >= len(self.steps):
            return
        s = self.steps[self.step_i]
        op = s['op']

        if op == 'log':
            self.get_logger().info(s['msg'])
            self.step_i += 1
            return
        if op == 'fork':
            self._set_fork(s['z'])
            self.step_i += 1
            return
        if op == 'stop':
            self._stop()
            self.step_i += 1
            return
        if op == 'wait':
            self._stop()
            self.hold_until = time.time() + s['t']
            self.phase = 'hold'
            self.step_i += 1
            return
        if op == 'pick':
            self.carrying = True
            self._attach_cargo_to_forks()
            self.step_i += 1
            return
        if op == 'drop':
            self.carrying = False
            self._place_cargo(s['station'])
            self.step_i += 1
            return
        if op == 'face':
            if self._face(s['yaw']):
                self.step_i += 1
            return
        if op == 'goto':
            xy = s['xy']
            done = self._drive_to(
                xy[0], xy[1],
                reverse=s.get('rev', False),
                slow=s.get('slow', False),
                stop_dist=s.get('stop', 0.28),
            )
            if done:
                self.step_i += 1
            return
        if op == 'call':
            s['fn']()
            return

        self.get_logger().warn(f'unknown step {op}')
        self.step_i += 1

    def _tick(self):
        if self.state != 'run' or self.pose is None:
            return
        now = time.time()

        # refresh fork cmd occasionally
        if now - self._last_fork > 0.4:
            self._set_fork(self.fork_z)

        # while carrying: glue pallet to forks (static model teleport)
        if self.carrying and now - self._last_attach > 0.15:
            self._attach_cargo_to_forks()
            self._last_attach = now

        if self.phase == 'hold':
            if self.carrying:
                self._attach_cargo_to_forks()
            if now < self.hold_until:
                self._stop()
                return
            self.phase = 'run_steps'

        if self.phase == 'run_steps':
            self._run_step()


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
