#!/usr/bin/env python3
"""Replay a recorded drive_path.jsonl.

mode=track (default): follow the polyline in order. Speed is shaped like
src/fliftbot_global_control (steer >10° and CTE → 0.5 m/s, brake a=2.3,
creep last 0.6 m). Timed open_loop / nav_enc remain available.
"""
from __future__ import annotations

import bisect
import json
import math
from pathlib import Path

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node

from .gt_path_follow import FollowState, command as gt_command, cum_s, load_gt_track
from .tricycle_model import (
    WHEELBASE_M,
    body_twist_to_wheel,
    drive_twist_to_wheel,
)

# Speed law from src/fliftbot_global_control (.../utils.py RobotKinematics
# and robotMoveAPI.goToPointNew / goToPointFast / moveLine).
SRC_MAX_CRUISE_MPS = 1.3
SRC_FREE_MANEUVER_MPS = 0.5
SRC_MIN_TORQUE_MPS = 0.02
SRC_TOP_SPEED_STEER_DEG = 10.0
SRC_BRAKE_ACCEL_MPS2 = 2.3
SRC_CREEP_DIST_M = 0.6
SRC_CREEP_VEL_MPS = 0.05
SRC_CTE_SLOW_M = 0.05
SRC_TURN_ZERO_DEG = 45.0
SRC_TURN_SLOW_DEG = 15.0
SRC_MID_TURN_VEL_MPS = 0.4
SRC_INPLACE_YAW_DEG = 70.0
SRC_ROTATE_SLOW_DEG = 30.0
SRC_ROTATE_VEL_MPS = 0.5
SRC_ROTATE_CREEP_MPS = 0.1
SRC_LEASH_MIN_M = 0.35
SRC_LEASH_MAX_M = 0.70
SRC_LEASH_PER_SPEED = 2.0
SRC_DRIVE_STEER_LIMIT_DEG = 50.0
SRC_ADVANCE_T = 0.72
SRC_ARRIVE_M = 0.55


def yaw_from_quat(q) -> float:
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


class DrivePathReplay(Node):
    def __init__(self):
        super().__init__('replay_drive_path')
        self.declare_parameter('path_file', 'drive_path.jsonl')
        self.declare_parameter('linear_speed', SRC_MAX_CRUISE_MPS)
        self.declare_parameter('angular_speed', 0.15)
        self.declare_parameter('mode', 'track')  # track | open_loop | pursue | nav_enc
        self.declare_parameter('pose_correct_gain', 0.28)
        self.declare_parameter('yaw_gain', 0.35)
        self.declare_parameter('yaw_deadband_deg', 4.0)
        self.declare_parameter('cmd_lpf', 0.45)
        self.declare_parameter('cte_gain', 1.1)
        self.declare_parameter('max_steer_correct_deg', 8.0)
        self.declare_parameter('lag_pause_m', 0.45)
        self.declare_parameter('allow_reverse', False)
        self.declare_parameter('stop_speed_deadband', 0.02)
        self.declare_parameter('max_cross_track_m', 1.00)
        self.declare_parameter('stall_s', 6.0)
        self.declare_parameter('start_tol_m', 0.40)
        self.declare_parameter('lookahead_m', SRC_LEASH_MIN_M)
        self.declare_parameter('actions_file', '')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')

        path = Path(
            self.get_parameter('path_file').get_parameter_value().string_value
        ).expanduser()
        if not path.is_file():
            raise SystemExit(f'path file not found: {path}')

        self.waypoints = load_gt_track(path)
        self._s = cum_s(self.waypoints)
        self._path_len = self._s[-1]
        self._s_along = 0.0
        self._log_t = -1.0
        self._yaw_lock = False
        self._rev_latch = False
        self.vi = 0
        self.nodes = self.waypoints
        self._follow = FollowState()

        self.v_max = min(
            SRC_MAX_CRUISE_MPS,
            max(SRC_MIN_TORQUE_MPS, float(self.get_parameter('linear_speed').value)),
        )
        self.w_max = float(self.get_parameter('angular_speed').value)
        self.lookahead_min = max(
            SRC_LEASH_MIN_M,
            float(self.get_parameter('lookahead_m').value),
        )
        self.mode = (
            self.get_parameter('mode').get_parameter_value().string_value
            or 'open_loop'
        ).lower()
        self.pose_gain = float(self.get_parameter('pose_correct_gain').value)
        self.yaw_gain = float(self.get_parameter('yaw_gain').value)
        self.yaw_deadband = math.radians(
            float(self.get_parameter('yaw_deadband_deg').value))
        self.cmd_lpf = max(0.0, min(0.95, float(self.get_parameter('cmd_lpf').value)))
        raw_rev = self.get_parameter('allow_reverse').value
        if isinstance(raw_rev, str):
            self.allow_reverse = raw_rev.lower() in ('1', 'true', 'yes')
        else:
            self.allow_reverse = bool(raw_rev)
        self.stop_speed_deadband = max(
            0.0, float(self.get_parameter('stop_speed_deadband').value))
        self.cte_gain = float(self.get_parameter('cte_gain').value)
        self.max_steer_correct = math.radians(
            float(self.get_parameter('max_steer_correct_deg').value))
        self.lag_pause = max(0.0, float(self.get_parameter('lag_pause_m').value))
        recorded_v_max = max(
            abs(float(wp.get('vx', wp.get('enc_v', 0.0))))
            for wp in self.waypoints)
        # Preserve the spatial timing of a recorded route when replay is
        # intentionally speed-limited.  Without this, waypoints run ahead of
        # the robot and pose correction starts fighting the drive controller.
        self.time_scale = max(
            1.0, recorded_v_max / max(self.v_max, 1e-6))
        self.max_cross = float(self.get_parameter('max_cross_track_m').value)
        self.stall_s = float(self.get_parameter('stall_s').value)
        self.start_tol = float(self.get_parameter('start_tol_m').value)

        self.idx = 0
        self.pose = None
        self.twist = (0.0, 0.0)  # vx, wz from odom
        self._t0_path = float(self.waypoints[0]['t'])
        self._t0_sim = None
        self._started = False
        self._stall_t = None
        self._stall_pose = None
        self._warned_start = False
        self._cmd_v = 0.0
        self._cmd_w = 0.0
        self._wheel_ang = 0.0

        self.pub = self.create_publisher(
            Twist,
            self.get_parameter('cmd_vel_topic').get_parameter_value().string_value,
            10,
        )
        self.create_subscription(
            Odometry,
            self.get_parameter('odom_topic').get_parameter_value().string_value,
            self._on_odom,
            20,
        )
        self.create_timer(0.05, self._tick)

        start = self.waypoints[0]
        end = self.waypoints[-1]
        span = math.hypot(end['x'] - start['x'], end['y'] - start['y'])
        duration = float(end['t']) - float(start['t'])
        self.get_logger().info(
            f'Replaying {len(self.waypoints)} samples from {path} '
            f'mode={self.mode} ({len(self.nodes)} track vertices, '
            f'v≤{self.v_max}, path_span≈{span:.2f} m, duration≈{duration:.1f} s)')
        self.get_logger().info(
            f'Start must be near ({start["x"]:.2f},{start["y"]:.2f},'
            f'yaw={start["yaw"]:.2f}) — abort if cross-track > {self.max_cross} m '
            f'or stuck > {self.stall_s} s')

    def _on_odom(self, msg: Odometry):
        self.pose = (
            float(msg.pose.pose.position.x),
            float(msg.pose.pose.position.y),
            yaw_from_quat(msg.pose.pose.orientation),
        )
        self.twist = (
            float(msg.twist.twist.linear.x),
            float(msg.twist.twist.angular.z),
        )
        if not self._warned_start and self.waypoints:
            sx, sy = self.waypoints[0]['x'], self.waypoints[0]['y']
            d0 = math.hypot(self.pose[0] - sx, self.pose[1] - sy)
            if d0 > self.start_tol:
                self.get_logger().warn(
                    f'Robot is {d0:.2f} m from path start '
                    f'({sx:.2f},{sy:.2f}). Expect drift / collisions — '
                    f'respawn near start.')
            self._warned_start = True

    def _nearest_index(self, x: float, y: float) -> int:
        best_i = self.idx
        best_d = 1e9
        lo = max(0, self.idx - 80)
        hi = min(len(self.waypoints), self.idx + 120)
        for i in range(lo, hi):
            wp = self.waypoints[i]
            d = math.hypot(wp['x'] - x, wp['y'] - y)
            if d < best_d:
                best_d = d
                best_i = i
        return best_i

    def _cross_track(self, x: float, y: float) -> float:
        i = self._nearest_index(x, y)
        wp = self.waypoints[i]
        return math.hypot(wp['x'] - x, wp['y'] - y)

    def _abort(self, reason: str):
        self.pub.publish(Twist())
        self.get_logger().error(f'Replay aborted: {reason}')
        raise SystemExit(1)

    def _publish_wheel(self, wheel_v: float, wheel_angle: float):
        out = Twist()
        out.linear.x = float(wheel_v)
        out.angular.z = float(wheel_angle)
        self.pub.publish(out)

    def _publish_body_twist(self, cmd: Twist):
        """Convert recorded/controller body vx,wz to the real wheel interface."""
        wheel_v, wheel_angle = body_twist_to_wheel(
            cmd.linear.x, cmd.angular.z)
        self._publish_wheel(wheel_v, wheel_angle)

    def _check_stall(self, x: float, y: float, commanding: bool,
                     turning_in_place: bool = False):
        # In-place steering first parks the wheel at ±90°, so x/y/yaw can stay
        # still for longer than stall_s without a collision.
        if not commanding or turning_in_place:
            self._stall_t = None
            self._stall_pose = None
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        if self._stall_pose is None:
            self._stall_pose = (x, y, self.pose[2])
            self._stall_t = now
            return
        moved_xy = math.hypot(x - self._stall_pose[0], y - self._stall_pose[1])
        moved_yaw = abs(wrap(self.pose[2] - self._stall_pose[2]))
        speed = abs(self.twist[0]) + 0.3 * abs(self.twist[1])
        # A tricycle can turn about the rear-axle origin.  During that motion
        # x/y barely change, so yaw must participate in stall detection.
        if moved_xy > 0.04 or moved_yaw > math.radians(2.0) or speed > 0.04:
            self._stall_pose = (x, y, self.pose[2])
            self._stall_t = now
            return
        if (now - self._stall_t) > self.stall_s:
            self._abort(
                f'stuck ~{self.stall_s:.0f}s near ({x:.2f},{y:.2f}) — '
                f'likely collision; not pushing into obstacle'
            )

    def _sample_at_elapsed(self, elapsed: float) -> dict:
        target_t = self._t0_path + elapsed
        while (
            self.idx < len(self.waypoints) - 1
            and float(self.waypoints[self.idx]['t']) < target_t
        ):
            self.idx += 1
        b = self.waypoints[self.idx]
        if self.idx <= 0:
            return b
        a = self.waypoints[self.idx - 1]
        span = float(b['t']) - float(a['t'])
        u = 0.0 if span < 1e-6 else max(0.0, min(1.0, (target_t - float(a['t'])) / span))
        out = dict(b)
        for key in ('x', 'y', 'vx', 'wz', 'enc_v', 'enc_dgr'):
            if key in a and key in b:
                out[key] = (1.0 - u) * float(a[key]) + u * float(b[key])
        out['yaw'] = wrap(float(a['yaw']) + u * wrap(float(b['yaw']) - float(a['yaw'])))
        return out

    def _load_nodes(self, path: Path) -> list[dict]:
        raw = self.get_parameter('actions_file').get_parameter_value().string_value.strip()
        if raw:
            act = Path(raw).expanduser()
            if not act.is_file():
                raise SystemExit(f'actions file not found: {act}')
            rows = [
                json.loads(line)
                for line in act.read_text(encoding='utf-8').splitlines()
                if line.strip()
            ]
            nodes = [{
                'x': float(rows[0]['x0']),
                'y': float(rows[0]['y0']),
                'yaw': float(rows[0].get('yaw0', 0.0)),
            }]
            for row in rows:
                nodes.append({
                    'x': float(row['x1']),
                    'y': float(row['y1']),
                    'yaw': float(row.get('yaw1', 0.0)),
                    'next_turn_deg': float(row.get('next_turn_deg', 0.0)),
                    'dock': row.get('dock'),
                })
            self.get_logger().info(f'Loaded {len(rows)} follow_track legs from {act}')
            return nodes
        self.get_logger().info(
            f'Track nodes = {len(self.waypoints)} nav poses (no action chords)')
        return list(self.waypoints)

    def _simplify_nodes(self) -> list[dict]:
        wps = self.waypoints
        idx = [0]
        last = 0
        min_sep, max_sep, corner = 0.70, 2.4, 32.0
        for i in range(1, len(wps) - 1):
            d = math.hypot(wps[i]['x'] - wps[last]['x'], wps[i]['y'] - wps[last]['y'])
            h0 = math.atan2(
                wps[i]['y'] - wps[last]['y'], wps[i]['x'] - wps[last]['x'])
            h1 = math.atan2(
                wps[i + 1]['y'] - wps[i]['y'], wps[i + 1]['x'] - wps[i]['x'])
            turn = abs(math.degrees(wrap(h1 - h0)))
            if d >= max_sep or (d >= min_sep and turn >= corner):
                idx.append(i)
                last = i
        if idx[-1] != len(wps) - 1:
            idx.append(len(wps) - 1)
        return [wps[i] for i in idx]

    def _project_leg(self, x: float, y: float, i: int):
        a = self.nodes[i]
        b = self.nodes[min(i + 1, len(self.nodes) - 1)]
        dx, dy = b['x'] - a['x'], b['y'] - a['y']
        span2 = dx * dx + dy * dy
        if span2 < 1e-10:
            return 1.0, math.hypot(x - a['x'], y - a['y']), a['x'], a['y'], 0.0
        t = ((x - a['x']) * dx + (y - a['y']) * dy) / span2
        t_cl = max(0.0, min(1.0, t))
        px = a['x'] + t_cl * dx
        py = a['y'] + t_cl * dy
        return t, math.hypot(px - x, py - y), px, py, math.sqrt(span2)

    def _leash_on_legs(self, i: int, t_cl: float, dist: float) -> tuple[float, float]:
        remain = max(0.05, dist)
        j = i
        u = t_cl
        while j < len(self.nodes) - 1 and remain > 0.0:
            a, b = self.nodes[j], self.nodes[j + 1]
            span = math.hypot(b['x'] - a['x'], b['y'] - a['y'])
            left = span * (1.0 - u)
            if left >= remain or j == len(self.nodes) - 2:
                frac = 1.0 if span < 1e-9 else min(1.0, u + remain / span)
                return (
                    a['x'] + frac * (b['x'] - a['x']),
                    a['y'] + frac * (b['y'] - a['y']),
                )
            remain -= left
            u = 0.0
            j += 1
        last = self.nodes[-1]
        return last['x'], last['y']

    def _seg_len(self, i: int) -> float:
        a = self.waypoints[i]
        b = self.waypoints[i + 1]
        return math.hypot(b['x'] - a['x'], b['y'] - a['y'])

    def _index_at_s(self, s: float) -> int:
        s = max(0.0, min(self._path_len, float(s)))
        i = bisect.bisect_right(self._s, s) - 1
        return max(0, min(i, len(self.waypoints) - 2))

    def _point_at_s(self, s: float) -> tuple[float, float]:
        s = max(0.0, min(self._path_len, float(s)))
        i = self._index_at_s(s)
        span = self._s[i + 1] - self._s[i]
        u = 0.0 if span < 1e-9 else (s - self._s[i]) / span
        a, b = self.waypoints[i], self.waypoints[i + 1]
        return a['x'] + u * (b['x'] - a['x']), a['y'] + u * (b['y'] - a['y'])

    def _yaw_at_s(self, s: float) -> float:
        s = max(0.0, min(self._path_len, float(s)))
        i = self._index_at_s(s)
        span = self._s[i + 1] - self._s[i]
        u = 0.0 if span < 1e-9 else (s - self._s[i]) / span
        a, b = self.waypoints[i], self.waypoints[i + 1]
        return wrap(float(a['yaw']) + u * wrap(float(b['yaw']) - float(a['yaw'])))

    def _locate(self, x: float, y: float) -> tuple[int, float, float]:
        """Nearest point on the remaining polyline. Returns idx, s, cte."""
        n = len(self.waypoints)
        best_d = 1e9
        best_i = self.idx
        best_s = self._s_along
        # Only look a short distance ahead so self-overlapping docks cannot
        # snap the cursor onto a later pass of the same aisle.
        s_hi = self._s_along + 1.5
        hi = min(n - 1, self.idx + 400)
        for i in range(self.idx, hi):
            if self._s[i] > s_hi:
                break
            a = self.waypoints[i]
            b = self.waypoints[min(i + 1, n - 1)]
            dx, dy = b['x'] - a['x'], b['y'] - a['y']
            span2 = dx * dx + dy * dy
            if span2 < 1e-12:
                t = 0.0
                px, py = a['x'], a['y']
            else:
                t = max(0.0, min(1.0, ((x - a['x']) * dx + (y - a['y']) * dy) / span2))
                px = a['x'] + t * dx
                py = a['y'] + t * dy
            d = math.hypot(px - x, py - y)
            s = self._s[i] + t * math.sqrt(span2)
            if d < best_d:
                best_d = d
                best_i = i
                best_s = s
        return best_i, best_s, best_d

    def _steer_to_leash(self, x: float, y: float, yaw: float,
                        lx: float, ly: float) -> tuple[float, float]:
        """Aim the drive wheel at the leash point. Returns (steer, body_x)."""
        wx = x + WHEELBASE_M * math.cos(yaw)
        wy = y + WHEELBASE_M * math.sin(yaw)
        vx = lx - wx
        vy = ly - wy
        body_x = math.cos(yaw) * vx + math.sin(yaw) * vy
        body_y = -math.sin(yaw) * vx + math.cos(yaw) * vy
        steer = max(-math.pi / 2, min(math.pi / 2, math.atan2(body_y, body_x)))
        return steer, body_x

    def _src_speed(self, cruise: float, steer_rad: float, cte: float,
                   remaining: float, turn_deg: float, last_leg: bool) -> float:
        """Match src: cruise unless steer, CTE, corner, or brake distance."""
        v = max(SRC_MIN_TORQUE_MPS, min(self.v_max, cruise))
        if abs(math.degrees(steer_rad)) >= SRC_TOP_SPEED_STEER_DEG:
            v = min(v, SRC_FREE_MANEUVER_MPS)
        if cte > SRC_CTE_SLOW_M:
            v = min(v, SRC_FREE_MANEUVER_MPS)
        if turn_deg > SRC_TURN_ZERO_DEG:
            end_vel = 0.15 if not last_leg else 0.0
        elif turn_deg > SRC_TURN_SLOW_DEG:
            end_vel = min(v, SRC_MID_TURN_VEL_MPS)
        else:
            end_vel = v
        brake_s = max(
            0.0, (v * v - end_vel * end_vel) / (2.0 * SRC_BRAKE_ACCEL_MPS2))
        if remaining <= brake_s:
            v = max(end_vel, SRC_MIN_TORQUE_MPS)
        if remaining < SRC_CREEP_DIST_M:
            v = min(v, SRC_FREE_MANEUVER_MPS if remaining > 0.25 else 0.15)
        if last_leg and remaining < 0.18:
            v = 0.0
        return v

    def _rotate_in_place(self, x: float, y: float, heading_err: float) -> None:
        speed = SRC_ROTATE_VEL_MPS
        if abs(math.degrees(heading_err)) < SRC_ROTATE_SLOW_DEG:
            speed = SRC_ROTATE_CREEP_MPS
        wheel_v, wheel_ang = body_twist_to_wheel(
            0.0, math.copysign(speed / max(WHEELBASE_M, 1e-3), heading_err))
        self._check_stall(x, y, True, turning_in_place=True)
        self._publish_wheel(wheel_v, wheel_ang)

    def _tick_track(self, x: float, y: float, yaw: float) -> None:
        """Follow room-GT nav (x, y) with logged enc_v. No in-place spins."""
        now = self.get_clock().now().nanoseconds * 1e-9
        cmd = gt_command(
            self.nodes, self._s, self._follow, x, y, yaw, now, self.v_max)
        self.vi = self._follow.i
        if self._follow.done:
            self.pub.publish(Twist())
            self.get_logger().info('Path replay finished (track)')
            raise SystemExit(0)

        a = self.nodes[self._follow.i]
        b = self.nodes[min(self._follow.i + 1, len(self.nodes) - 1)]
        dx, dy = b['x'] - a['x'], b['y'] - a['y']
        span = math.hypot(dx, dy)
        if span < 1e-6:
            cte = math.hypot(x - a['x'], y - a['y'])
        else:
            t = max(0.0, min(1.0, ((x - a['x']) * dx + (y - a['y']) * dy) / (span * span)))
            cte = math.hypot(a['x'] + t * dx - x, a['y'] + t * dy - y)
        fixed_pivot = cmd.info.startswith('fixed-pivot')
        if fixed_pivot:
            # A zero-length yaw block can sit beside the following polyline,
            # so its segment CTE is not a meaningful safety measurement.
            # During the dedicated fixed follower's pivot, guard translation
            # away from the fixed pivot anchor instead.
            cte = math.hypot(x - cmd.carrot[0], y - cmd.carrot[1])
        if cte > self.max_cross:
            self._abort(
                f'cross-track {cte:.2f} m > {self.max_cross:.2f} m '
                f'at ({x:.2f},{y:.2f}) pose {self._follow.i}/{len(self.nodes)-1}'
            )

        self._check_stall(
            x, y, abs(cmd.wheel_v) > 0.02, turning_in_place=fixed_pivot)
        self._publish_wheel(cmd.wheel_v, cmd.steer)
        if self._log_t < 0.0 or now - self._log_t >= 1.0:
            self._log_t = now
            lx, ly = cmd.carrot
            self.get_logger().info(
                f'track {cmd.info} carrot=({lx:.2f},{ly:.2f}) '
                f'enc={cmd.wheel_v:.2f} steer={math.degrees(cmd.steer):.1f}deg '
                f'rev={int(cmd.reverse)} dock={int(cmd.dock)} cte={cte:.2f}m '
                f'pose=({x:.2f},{y:.2f},{math.degrees(yaw):.1f}deg)')

    def _tick(self):
        if self.pose is None:
            return

        x, y, yaw = self.pose
        start = self.waypoints[0]

        # Wait until roughly at start before playing tape
        if not self._started:
            d0 = math.hypot(x - start['x'], y - start['y'])
            if d0 > self.start_tol:
                bearing = math.atan2(start['y'] - y, start['x'] - x)
                herr = wrap(bearing - yaw)
                cmd = Twist()
                cmd.angular.z = max(-self.w_max, min(self.w_max, 1.8 * herr))
                if abs(herr) < math.radians(50):
                    cmd.linear.x = min(self.v_max, 0.35)
                self._publish_body_twist(cmd)
                return
            self._started = True
            self._t0_sim = self.get_clock().now().nanoseconds * 1e-9
            self.get_logger().info(
                'At path start — beginning spatial track'
                if self.mode == 'track' else
                'At path start — beginning timed replay')

        if self.mode == 'track':
            self._tick_track(x, y, yaw)
            return

        if self.idx >= len(self.waypoints) - 1:
            self.pub.publish(Twist())
            self.get_logger().info('Path replay finished')
            raise SystemExit(0)

        now = self.get_clock().now().nanoseconds * 1e-9
        elapsed_sim = now - self._t0_sim
        elapsed = elapsed_sim / self.time_scale
        total = float(self.waypoints[-1]['t']) - self._t0_path
        if elapsed_sim >= total * self.time_scale + 0.5:
            self.pub.publish(Twist())
            self.get_logger().info('Path replay finished (time)')
            raise SystemExit(0)

        wp = self._sample_at_elapsed(elapsed)
        rec_vx = float(wp.get('vx', 0.0))
        rec_wz = float(wp.get('wz', 0.0))
        dx = float(wp['x']) - x
        dy = float(wp['y']) - y
        timed_dist = math.hypot(dx, dy)
        cross = self._cross_track(x, y)
        if cross > self.max_cross:
            self._abort(
                f'cross-track {cross:.2f} m > {self.max_cross:.2f} m '
                f'at ({x:.2f},{y:.2f}) — left recorded route'
            )
        if timed_dist > self.lag_pause:
            self._t0_sim += 0.05

        cmd = Twist()
        if self.mode == 'nav_enc':
            enc_v = float(wp.get('enc_v', 0.0))
            steer = math.radians(float(wp.get('enc_dgr', 0.0)))
            commanding = abs(enc_v) > 0.02 or abs(steer) > 0.02
            turning_in_place = (
                abs(enc_v) <= self.stop_speed_deadband
                and abs(float(wp.get('enc_dgr', 0.0))) > 5.0
            )
            self._check_stall(x, y, commanding, turning_in_place=turning_in_place)
            self._publish_wheel(enc_v, steer)
            if self.idx % 40 == 0:
                self.get_logger().info(
                    f't={elapsed:.1f}/{total:.1f}s wp={self.idx}/{len(self.waypoints)} '
                    f'cross={cross:.2f}m enc=({enc_v:.2f},{math.degrees(steer):.1f}deg)')
            return
        if self.mode == 'open_loop':
            c, s = math.cos(yaw), math.sin(yaw)
            err_x = c * dx + s * dy
            err_y = -s * dx + c * dy
            yaw_err = wrap(float(wp['yaw']) - yaw)
            if abs(yaw_err) < self.yaw_deadband:
                yaw_err = 0.0
            lat = self.pose_gain * err_y
            yaw_term = self.pose_gain * self.yaw_gain * yaw_err

            if (not self.allow_reverse
                    and rec_vx <= self.stop_speed_deadband):
                cmd.linear.x = 0.0
            else:
                cmd.linear.x = rec_vx + self.pose_gain * 0.5 * err_x
                if not self.allow_reverse:
                    cmd.linear.x = max(0.0, cmd.linear.x)
            cmd.angular.z = rec_wz + lat + yaw_term
            a = min(self.cmd_lpf, 0.45)
            self._cmd_v = a * self._cmd_v + (1.0 - a) * cmd.linear.x
            self._cmd_w = a * self._cmd_w + (1.0 - a) * cmd.angular.z
            cmd.linear.x = self._cmd_v
            cmd.angular.z = self._cmd_w
        else:
            # Legacy pure-pursuit fallback
            target = wp
            for j in range(self.idx, len(self.waypoints)):
                cand = self.waypoints[j]
                if math.hypot(cand['x'] - x, cand['y'] - y) >= 0.35:
                    target = cand
                    break
            bearing = math.atan2(target['y'] - y, target['x'] - x)
            herr = wrap(bearing - yaw)
            cmd.angular.z = 1.8 * herr
            slow = max(0.15, 1.0 - abs(herr) / (math.pi / 2))
            cmd.linear.x = self.v_max * slow
            if abs(herr) > math.radians(70):
                cmd.linear.x = 0.0

        cmd.linear.x = max(-self.v_max, min(self.v_max, cmd.linear.x))
        cmd.angular.z = max(-self.w_max, min(self.w_max, cmd.angular.z))
        commanding = abs(cmd.linear.x) > 0.02 or abs(cmd.angular.z) > 0.02
        turning_in_place = (
            abs(rec_vx) <= self.stop_speed_deadband
            and abs(rec_wz) > 0.20
        )
        self._check_stall(x, y, commanding, turning_in_place=turning_in_place)
        if self.mode == 'open_loop':
            wheel_v, wheel_ang = drive_twist_to_wheel(cmd.linear.x, cmd.angular.z)
            a = min(self.cmd_lpf, 0.45)
            self._wheel_ang = a * self._wheel_ang + (1.0 - a) * wheel_ang
            self._publish_wheel(wheel_v, self._wheel_ang)
        else:
            self._publish_body_twist(cmd)

        if self.idx % 40 == 0:
            self.get_logger().info(
                f't={elapsed:.1f}/{total:.1f}s wp={self.idx}/{len(self.waypoints)} '
                f'cross={cross:.2f}m cmd=({cmd.linear.x:.2f},{cmd.angular.z:.2f})')


def main():
    rclpy.init()
    node = DrivePathReplay()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        try:
            node.pub.publish(Twist())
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
