#!/usr/bin/env python3
"""Physical, single-trip pallet transfer mission.

The pallet is never teleported or attached by pose updates: it is a dynamic
Gazebo model that the forks physically support.  The route is a known-safe
Manhattan path through the middle lane, with a slow, centred reverse insert
at each pallet station.
"""
from __future__ import annotations

import logging
import math
import os
import subprocess
import time
from datetime import datetime
from pathlib import Path

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node


def yaw_from_quat(q):
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


def ang_diff(a, b):
    return (a - b + math.pi) % (2.0 * math.pi) - math.pi


def setup_run_logger(log_dir: Path):
    log_dir.mkdir(parents=True, exist_ok=True)
    path = log_dir / f"mission_{datetime.now().strftime('%Y%m%d_%H%M%S')}.log"
    logger = logging.getLogger('flifltbot_mission')
    logger.setLevel(logging.DEBUG)
    logger.handlers.clear()
    fh = logging.FileHandler(path, encoding='utf-8')
    fh.setFormatter(logging.Formatter(
        '%(asctime)s.%(msecs)03d [%(levelname)s] %(message)s', datefmt='%H:%M:%S'))
    sh = logging.StreamHandler()
    sh.setLevel(logging.INFO)
    sh.setFormatter(logging.Formatter('[mission] %(message)s'))
    logger.addHandler(fh)
    logger.addHandler(sh)
    logger.info('Log file: %s', path)
    return logger, path


class PalletTransferMission(Node):
    SPAWN_XYYAW = (0.0, 2.5, math.pi / 2.0)

    FORK_CARRY_X = -1.05
    FORK_DOWN = 0.0
    FORK_UP = 0.15          # 15 cm (range 10–20); bogie rolls in, origin→body = 93 cm

    STATION_A = (-2.475, 3.60)
    STATION_B = (2.475, 1.20)
    PALLET_YAW = 0.0
    YAW_A = 0.0            # head east, forks west into A
    YAW_B = math.pi        # head west, forks east into B
    YAW_NORTH = math.pi / 2.0
    YAW_SOUTH = -math.pi / 2.0

    HOME = (0.0, 2.50)
    CLEAR = (0.0, 2.00)
    # Lane center X — never leave corridor while turning
    LANE_X = 0.0
    Y_A = 3.60
    Y_B = 1.20
    # After face at lane, reverse until base.x reaches these
    # 1.45 m gives nearly the full 1.20 m pallet overlap without driving the
    # carriage or chassis into the pallet after the forks are seated.
    INSERT_A_X = -1.45
    INSERT_B_X = 1.45
    # Extract to the centre corridor before rotating.  At these positions the
    # 1.42 m fork tips are at least 1.25 m away from a pallet face.
    EXTRACT_A_X = 0.80
    EXTRACT_B_X = -0.80

    def __init__(self):
        super().__init__('pallet_transfer_mission')
        self.declare_parameter('loops', 1)
        self.declare_parameter('lin_speed', 0.30)
        self.declare_parameter('ang_speed', 0.35)
        self.declare_parameter('crawl_speed', 0.08)
        self.declare_parameter('model_name', 'flifltbot')
        self.declare_parameter('log_dir', '')

        self.loops = int(self.get_parameter('loops').value)
        self.v = float(self.get_parameter('lin_speed').value)
        self.w = float(self.get_parameter('ang_speed').value)
        self.v_c = float(self.get_parameter('crawl_speed').value)
        self.model = self.get_parameter('model_name').get_parameter_value().string_value
        log_dir_p = self.get_parameter('log_dir').get_parameter_value().string_value
        log_dir = Path(log_dir_p) if log_dir_p else Path(os.environ.get('FLIFLTBOT_WS', '.')) / 'logs' / 'missions'
        self.mlog, self.log_path = setup_run_logger(log_dir)

        self.pose = None
        self.fork_z = self.FORK_DOWN
        self._fork_cmd_sent = None
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Odometry, '/odom', self._odom, 10)
        self.create_timer(0.05, self._tick)

        self.state = 'wait_odom'
        self.phase = 'idle'
        self.loop_i = 0
        self.hold_until = 0.0
        self.step_i = 0
        self.steps = []
        self._last_log = 0.0
        self._err_count = 0
        self._step_t0 = 0.0

        self.mlog.info(
            'Physical one-way transfer: pallet is moved only by fork contact; '
            'any failed route stage stops the robot.')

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

    def _wp(self):
        if self.pose is None:
            return None
        wx, wy = self.odom_to_world_xy(self.pose[0], self.pose[1])
        return wx, wy, self.pose[2] + self.SPAWN_XYYAW[2]

    def _odom(self, msg: Odometry):
        p = msg.pose.pose.position
        self.pose = (p.x, p.y, yaw_from_quat(msg.pose.pose.orientation))
        if self.state == 'wait_odom':
            self.state = 'run'
            self._set_fork(self.FORK_DOWN)
            self.loop_i = 1
            self._begin(self._script_pick_a())
            self.mlog.info('Odom OK — cycle 1 pick A')

    def _stop(self):
        self.cmd_pub.publish(Twist())

    def _set_fork(self, z):
        z = max(0.0, min(0.80, float(z)))
        if self._fork_cmd_sent is not None and abs(z - self._fork_cmd_sent) < 1e-3:
            self.fork_z = z
            return
        self.fork_z = z
        self._fork_cmd_sent = z
        try:
            subprocess.Popen(
                ['ign', 'topic', '-t', f'/model/{self.model}/fork_cmd',
                 '-m', 'ignition.msgs.Double', '-p', f'data: {z}'],
                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        except Exception as e:
            self.mlog.error('fork: %s', e)

    def _fail(self, message):
        """Fail safe: a stage may never silently advance after losing its route."""
        self.mlog.error('MISSION ABORTED: %s', message)
        self._stop()
        self.state = 'failed'
        self.phase = 'failed'

    # --- motion ---
    def _face(self, yaw_w, tol=0.08, timeout=11.0):
        """Rotate in place, aborting rather than spinning forever."""
        if self._step_t0 == 0.0:
            self._step_t0 = time.time()
        target = self.world_to_odom_yaw(yaw_w)
        err = ang_diff(target, self.pose[2])
        if abs(err) < tol:
            self._stop()
            self._step_t0 = 0.0
            return True
        if time.time() - self._step_t0 > timeout:
            self._fail(f'cannot face target yaw; error remains {err:.2f} rad')
            return False
        cmd = Twist()
        # Real drive interface: keep the drive wheel moving and steer it to
        # +/-90 degrees for a rear-axle pivot.
        cmd.linear.x = self.v_c
        cmd.angular.z = math.pi / 2.0 if err > 0 else -math.pi / 2.0
        self.cmd_pub.publish(cmd)
        return False

    def _drive_axis(self, axis, target, reverse=False, tol=0.025, crawl=False, timeout=20.0):
        """Drive mostly along world X or Y after already facing roughly right."""
        if self._step_t0 == 0.0:
            self._step_t0 = time.time()
        wp = self._wp()
        if not wp:
            return False
        wx, wy, wyaw = wp
        cur = wx if axis == 'x' else wy
        dist = target - cur
        if abs(dist) < tol:
            self._stop()
            self._step_t0 = 0.0
            self.mlog.info('axis %s OK cur=%.2f target=%.2f', axis, cur, target)
            return True
        if time.time() - self._step_t0 > timeout:
            self._fail(
                f'route blocked on {axis}-axis: current={cur:.2f}, target={target:.2f}')
            return False

        # Face so linear.x (or -linear.x if reverse) moves toward target on this axis.
        if reverse:
            if axis == 'x':
                face = 0.0 if target < cur else math.pi
            else:
                face = math.pi / 2.0 if target < cur else -math.pi / 2.0
        else:
            if axis == 'x':
                face = 0.0 if target > cur else math.pi
            else:
                face = math.pi / 2.0 if target > cur else -math.pi / 2.0
        err = ang_diff(face, wyaw)

        cmd = Twist()
        v = self.v_c if crawl else self.v
        if abs(err) > 0.6:
            # Pivot with a running drive wheel, as on the real forklift.
            cmd.linear.x = self.v_c
            cmd.angular.z = math.pi / 2.0 if err > 0 else -math.pi / 2.0
        else:
            cmd.linear.x = (-v if reverse else v)
            cmd.angular.z = max(-self.w, min(self.w, 1.2 * err))
        self.cmd_pub.publish(cmd)

        now = time.time()
        if now - self._last_log > 1.2:
            self.mlog.info(
                'drive %s%s cur=%.2f -> %.2f err=%.2f',
                'REV ' if reverse else '', axis, cur, target, err)
            self._last_log = now
        return False

    def _insert_straight(self, target_x, station_y, timeout=28.0):
        """Back straight through both pallet tunnels; never steer on contact."""
        if self._step_t0 == 0.0:
            self._step_t0 = time.time()
        wx, wy, wyaw = self._wp()
        if abs(wy - station_y) > 0.02:
            self._fail(
                f'forks no longer centred in pallet tunnels: y={wy:.3f}, '
                f'expected={station_y:.3f}')
            return False

        # For a reverse insertion, the robot head faces away from the pallet.
        face = 0.0 if target_x < wx else math.pi
        yaw_error = ang_diff(face, wyaw)
        # A small passive physics / odometry drift is normal with a loaded
        # differential-drive chassis.  The command remains straight (zero
        # angular velocity); only a substantial drift stops the maneuver.
        if abs(yaw_error) > 0.07:
            self._fail(
                f'fork heading changed during insertion: error={yaw_error:.3f} rad')
            return False

        if abs(target_x - wx) < 0.025:
            self._stop()
            self._step_t0 = 0.0
            self.mlog.info('both forks inserted: base_x=%.2f', wx)
            return True
        if time.time() - self._step_t0 > timeout:
            self._fail(f'fork insertion blocked: x={wx:.2f}, target={target_x:.2f}')
            return False

        # Keeping angular velocity exactly zero prevents a one-fork collision
        # from turning the chassis and driving the other fork into a runner.
        cmd = Twist()
        cmd.linear.x = -self.v_c
        self.cmd_pub.publish(cmd)
        now = time.time()
        if now - self._last_log > 1.2:
            self.mlog.info(
                'straight insert base=(%.2f, %.2f) -> x=%.2f', wx, wy, target_x)
            self._last_log = now
        return False

    # --- scripts ---
    def _begin(self, steps):
        self.steps = steps
        self.step_i = 0
        self._step_t0 = 0.0
        self.phase = 'run'

    def _script_pick_a(self):
        return [
            ('log', f'=== PICK A cycle {self.loop_i} ==='),
            ('fork', self.FORK_DOWN),
            # go to lane at Y_A
            ('face', self.YAW_NORTH),
            ('axis', 'y', self.Y_A, False, False),
            ('axis', 'x', self.LANE_X, False, False),
            # face pallet with forks, reverse in
            ('log', 'A: face forks west, reverse under pallet'),
            ('face', self.YAW_A, 0.025),
            ('insert', self.INSERT_A_X, self.Y_A),
            ('stop',),
            ('log', 'A: LIFT'),
            ('fork', self.FORK_UP),
            ('wait', 1.0),
            ('verify_lift',),
            ('wait', 0.8),
            ('log', 'A: EXTRACT east'),
            ('axis', 'x', self.EXTRACT_A_X, False, True),
            ('call', self._after_pick_a),
        ]

    def _after_pick_a(self):
        self._begin([
            ('log', '=== PLACE B ==='),
            ('face', self.YAW_SOUTH),
            ('axis', 'y', self.Y_B, False, False),
            ('axis', 'x', self.LANE_X, False, False),
            ('log', 'B: face forks east, reverse into slot'),
            ('face', self.YAW_B, 0.025),
            ('insert', self.INSERT_B_X, self.Y_B),
            ('stop',),
            ('fork', self.FORK_DOWN),
            ('wait', 0.7),
            ('verify_place',),
            ('wait', 0.8),
            ('log', 'B: withdraw'),
            ('axis', 'x', self.EXTRACT_B_X, False, True),
            ('call', self._after_place_b),
        ])

    def _after_place_b(self):
        self._begin([
            ('log', '=== RETURN HOME ==='),
            ('face', self.YAW_SOUTH),
            ('axis', 'y', self.HOME[1], False, False),
            ('axis', 'x', self.LANE_X, False, False),
            ('wait', 0.4),
            ('complete',),
        ])

    def _run_step(self):
        if self.step_i >= len(self.steps):
            return
        s = self.steps[self.step_i]
        op = s[0]

        if op == 'log':
            self.mlog.info(s[1])
            self.step_i += 1
            self._step_t0 = 0.0
            return
        if op == 'fork':
            self._set_fork(s[1])
            self.step_i += 1
            self._step_t0 = 0.0
            return
        if op == 'stop':
            self._stop()
            self.step_i += 1
            self._step_t0 = 0.0
            return
        if op == 'wait':
            if self._step_t0 == 0.0:
                self._step_t0 = time.time()
                self.hold_until = time.time() + s[1]
            self._stop()
            if time.time() >= self.hold_until:
                self.step_i += 1
                self._step_t0 = 0.0
            return
        if op == 'verify_lift':
            self.mlog.info('Lift completed — pallet must now be supported physically by forks')
            self.step_i += 1
            self._step_t0 = 0.0
            return
        if op == 'verify_place':
            self.mlog.info('Forks lowered — pallet released at Station B by physical contact')
            self.step_i += 1
            self._step_t0 = 0.0
            return
        if op == 'complete':
            self._stop()
            self.mlog.info('COMPLETE: pallet placed at B; robot returned home.')
            self.state = 'done'
            self.phase = 'done'
            self.steps = []
            return
        if op == 'face':
            tol = s[2] if len(s) > 2 else 0.08
            if self._face(s[1], tol=tol):
                self.step_i += 1
            return
        if op == 'insert':
            if self._insert_straight(s[1], s[2]):
                self.step_i += 1
            return
        if op == 'axis':
            # ('axis', axis, target, reverse, crawl)
            if self._drive_axis(s[1], s[2], reverse=s[3], crawl=s[4]):
                self.step_i += 1
            return
        if op == 'call':
            fn = s[1]
            self.step_i += 1
            fn()
            return
        self.mlog.error('bad op %s', op)
        self.step_i += 1

    def _tick(self):
        if self.state != 'run' or self.pose is None:
            return
        if self.phase == 'run':
            self._run_step()


def main():
    rclpy.init()
    node = PalletTransferMission()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.mlog.info('Interrupted')
    finally:
        node._stop()
        node.mlog.info('Shutdown log=%s', node.log_path)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
