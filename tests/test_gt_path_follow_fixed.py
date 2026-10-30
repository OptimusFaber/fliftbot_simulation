#!/usr/bin/env python3
from __future__ import annotations

import math
import sys
import unittest
from pathlib import Path
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src'))

from fliftbot_sim.control.gt_path_follow import FollowCommand, FollowState  # noqa: E402
from fliftbot_sim.control.gt_path_follow_fixed import command  # noqa: E402
from fliftbot_sim.control.gt_path_follow_fixed import _smooth_rolling_steer  # noqa: E402


class SmoothGtPathFollowTest(unittest.TestCase):
    def _raw(self, steer: float, info: str = 'i=10/20') -> FollowCommand:
        return FollowCommand(-0.2, steer, (0.0, 0.0), 1.0, False, False, info)

    def test_rolling_steer_is_rate_limited(self):
        state = FollowState()
        with patch(
            'fliftbot_sim.control.gt_path_follow_fixed.stable_command',
            side_effect=[self._raw(0.0), self._raw(math.radians(80.0))],
        ):
            command([], [], state, 0, 0, 0, 0.0)
            out = command([], [], state, 0, 0, 0, 0.05)
        self.assertLessEqual(abs(math.degrees(out.steer)), 2.75 + 1e-6)
        self.assertIn('smooth=1', out.info)

    def test_pivot_command_is_not_filtered(self):
        state = FollowState()
        raw = self._raw(math.pi / 2.0, 'pivot-yaw i=10')
        with patch(
            'fliftbot_sim.control.gt_path_follow_fixed.stable_command',
            return_value=raw,
        ):
            out = command([], [], state, 0, 0, 0, 1.0)
        self.assertEqual(out, raw)

    def test_straight_speed_reaches_room_cruise(self):
        state = FollowState()
        raw = self._raw(0.0)
        with patch(
            'fliftbot_sim.control.gt_path_follow_fixed.stable_command',
            return_value=raw,
        ):
            command([], [], state, 0, 0, 0, 0.0)
            out = raw
            for step in range(1, 21):
                out = command([], [], state, 0, 0, 0, step * 0.05)
        self.assertAlmostEqual(abs(out.wheel_v), 0.45, places=2)

    def test_brief_opposite_turn_is_rejected(self):
        state = FollowState()
        right = self._raw(math.radians(-20.0))
        left = self._raw(math.radians(20.0))
        with patch(
            'fliftbot_sim.control.gt_path_follow_fixed.stable_command',
            side_effect=[right, left, right],
        ):
            command([], [], state, 0, 0, 0, 0.0)
            twitch = command([], [], state, 0, 0, 0, 0.05)
            resumed = command([], [], state, 0, 0, 0, 0.10)
        self.assertLess(twitch.steer, 0.0)
        self.assertLess(resumed.steer, 0.0)

    def test_pivot_targets_block_end_without_reversing(self):
        # Current yaw is below the first intermediate sample but above the
        # final yaw. Per-sample control would twitch left, then turn right.
        wps = [
            {'x': 1.0, 'y': 2.0, 'yaw': math.radians(115 - 6 * i)}
            for i in range(11)
        ]
        state = FollowState()
        out = command(wps, [], state, 1.0, 2.0, math.radians(100), 0.0)
        self.assertIn('fixed-pivot-align', out.info)
        self.assertLess(out.steer, 0.0)
        # Crossing the final 55° target completes the block with zero speed;
        # it must not issue a small opposite correction.
        out = command(wps, [], state, 1.0, 2.0, math.radians(54), 1.0)
        self.assertIn('fixed-pivot-done', out.info)
        self.assertEqual(out.wheel_v, 0.0)

    def test_rolling_cte_correction_does_not_overreact(self):
        wps = [
            {'x': 0.0, 'y': 0.0, 'yaw': 0.0, 'direction': 1},
            {'x': 1.0, 'y': 0.0, 'yaw': 0.0, 'direction': 1},
            {'x': 2.0, 'y': 0.0, 'yaw': 0.0, 'direction': 0},
        ]
        raw = self._raw(math.radians(-40.0))
        steer = _smooth_rolling_steer(
            wps, [0.0, 1.0, 2.0], FollowState(), 0.2, 0.1, 0.0, raw,
        )
        self.assertGreater(math.degrees(steer), -30.0)
        self.assertLess(math.degrees(steer), 0.0)


if __name__ == '__main__':
    unittest.main()
