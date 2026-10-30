#!/usr/bin/env python3
"""Kinematic replay of the 182826 nav GT track (no Gazebo)."""
from __future__ import annotations

import math
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src'))

from fliftbot_sim.control.gt_path_follow import (  # noqa: E402
    FollowState,
    command,
    cum_s,
    load_gt_track,
    pallet_docks,
    wrap,
)
from fliftbot_sim.control.tricycle_model import wheel_command_to_body  # noqa: E402

TRACK = (
    ROOT / 'data' / 'real_room' / 'nav_from_13801_enc.jsonl'
)
STEER_RATE = math.radians(60.0)


class GtPathFollowTest(unittest.TestCase):
    def test_nav_to_room_start_matches_track(self):
        wps = load_gt_track(TRACK)
        self.assertGreater(len(wps), 200)
        self.assertIn('enc_v', wps[10])
        # Tag (nav_x, nav_y) → room, same formula as import_nav_logger.
        row = wps[0]
        self.assertAlmostEqual(row['x'], 11.685 + row['nav_y'], places=3)
        self.assertAlmostEqual(row['y'], 3.525 - row['nav_x'], places=3)
        docks = [wp for wp in wps if wp.get('dock')]
        self.assertGreaterEqual(len(docks), 4, docks)
        named = {wp['dock'] for wp in docks}
        self.assertEqual(named, {'south', 'north'})

    def test_direction_reverse_on_south_approach(self):
        wps = load_gt_track(TRACK)
        south = next(i for i, wp in enumerate(wps) if wp.get('dock') == 'south')
        inbound = next(
            wps[i]['direction'] for i in range(south - 1, -1, -1)
            if wps[i]['direction'])
        self.assertEqual(inbound, -1)

    def test_synthetic_reverse_puts_origin_on_dock(self):
        _, nx, ny, nyaw = pallet_docks()[0]
        # South bay: yaw +90°, reverse along -Y onto the snapped origin.
        wps = []
        for k in range(25):
            y = ny + 2.0 - 0.08 * k
            wps.append({
                'x': nx, 'y': y, 'yaw': nyaw,
                'direction': -1, 'enc_v': 0.35,
            })
        wps.append({
            'x': nx, 'y': ny, 'yaw': nyaw,
            'direction': 1, 'enc_v': 0.0, 'dock': 'south',
        })
        s = cum_s(wps)
        state = FollowState()
        x, y, yaw = wps[0]['x'], wps[0]['y'], wps[0]['yaw']
        steer = 0.0
        dt, now = 0.05, 0.0
        arrived = False
        for _ in range(2500):
            cmd = command(wps, s, state, x, y, yaw, now, v_max=0.70)
            if cmd.info.startswith('arrive dock='):
                arrived = True
                dist = math.hypot(x - nx, y - ny)
                self.assertLess(dist, 0.12, f'origin {dist:.3f}m from dock')
                break
            if state.done:
                break
            dsteer = max(-STEER_RATE * dt, min(STEER_RATE * dt, cmd.steer - steer))
            steer += dsteer
            if abs(wrap(cmd.steer - steer)) > math.radians(8.0):
                vx, wz = 0.0, 0.0
            else:
                vx, wz = wheel_command_to_body(cmd.wheel_v, steer)
            x += vx * math.cos(yaw) * dt
            y += vx * math.sin(yaw) * dt
            yaw = wrap(yaw + wz * dt)
            now += dt
        self.assertTrue(arrived, f'never docked ({x:.3f},{y:.3f}) t={now:.1f}s')

    def test_182826_gets_past_first_hairpin(self):
        wps = load_gt_track(TRACK)
        s = cum_s(wps)
        state = FollowState()
        x, y, yaw = float(wps[0]['x']), float(wps[0]['y']), float(wps[0]['yaw'])
        steer = 0.0
        dt, now = 0.05, 0.0
        for _ in range(2500):
            cmd = command(wps, s, state, x, y, yaw, now, v_max=0.70)
            dsteer = max(-STEER_RATE * dt, min(STEER_RATE * dt, cmd.steer - steer))
            steer += dsteer
            if abs(wrap(cmd.steer - steer)) > math.radians(8.0):
                vx, wz = 0.0, 0.0
            else:
                vx, wz = wheel_command_to_body(cmd.wheel_v, steer)
            x += vx * math.cos(yaw) * dt
            y += vx * math.sin(yaw) * dt
            yaw = wrap(yaw + wz * dt)
            now += dt
            if state.i >= 70:
                break
        self.assertGreaterEqual(
            state.i, 70,
            f'still at start i={state.i} t={now:.1f}s pose=({x:.2f},{y:.2f})',
        )
        self.assertGreater(y, 1.0)
        self.assertLess(y, 8.0)

    def test_stationary_nav_turn_commands_pivot_not_translation(self):
        wps = [
            {'x': 1.0, 'y': 2.0, 'yaw': 0.0, 'enc_v': -0.18},
            {'x': 1.002, 'y': 2.001, 'yaw': math.radians(8), 'enc_v': -0.18},
            {'x': 1.004, 'y': 2.001, 'yaw': math.radians(16), 'enc_v': -0.18},
        ]
        # Keep explicit directions because this unit isolates pivot handling.
        for wp in wps:
            wp['direction'] = 0
        state = FollowState()
        cmd = command(wps, cum_s(wps), state, 1.0, 2.0, 0.0, 0.0)
        self.assertIn('align-pivot', cmd.info)
        self.assertEqual(cmd.wheel_v, 0.0)
        cmd = command(wps, cum_s(wps), state, 1.0, 2.0, 0.0, 1.0)
        self.assertIn('pivot-yaw', cmd.info)
        vx, wz = wheel_command_to_body(cmd.wheel_v, cmd.steer)
        self.assertAlmostEqual(vx, 0.0, places=6)
        self.assertGreater(wz, 0.0)

    def test_182826_does_not_skip_stationary_turn_at_590(self):
        wps = load_gt_track(TRACK)
        state = FollowState(i=588)
        # Sitting at the end of the moving approach must advance only to the
        # stationary turn, never across it to ~626 as the old projection did.
        x, y = float(wps[590]['x']), float(wps[590]['y'])
        track_s = cum_s(wps)
        command(wps, track_s, state, x, y, float(wps[590]['yaw']), 0.0)
        self.assertLessEqual(state.i, 593)
        cmd = command(wps, track_s, state, x, y, float(wps[590]['yaw']), 0.05)
        self.assertTrue(
            cmd.info.startswith(('align-pivot', 'pivot-yaw')),
            (state.i, cmd.info),
        )


if __name__ == '__main__':
    unittest.main()
