"""Smooth-output variant of the proven real-room GT follower.

The route, docking and safety behaviour remains in gt_path_follow. Rolling
steering is conditioned so centimetre-scale nav noise cannot make the actuator
hunt left/right. Stationary yaw blocks turn monotonically to their final yaw.
"""
from __future__ import annotations

import math
from dataclasses import replace

from .gt_path_follow import FollowCommand, FollowState, MAX_STEER_RAD, STEER_SETTLE_S
from .gt_path_follow import _is_pivot_segment, _leg_end
from .gt_path_follow import _point_on_leg, _travel_direction, wrap
from .gt_path_follow import command as stable_command
from .tricycle_model import WHEELBASE_M, body_twist_to_wheel

STEER_FILTER_TAU_S = 0.22
STEER_RATE_RAD_S = math.radians(55.0)
STEER_DEADBAND_RAD = math.radians(0.8)
MAX_FILTER_DT_S = 0.10
TURN_SIGN_ENTER_RAD = math.radians(5.0)
TURN_SIGN_CONFIRM_S = 0.30
STRAIGHT_STEER_RAD = math.radians(10.0)
TURN_STEER_RAD = math.radians(25.0)
STRAIGHT_SPEED_MPS = 0.45
TURN_SPEED_MPS = 0.19
SPEED_ACCEL_MPS2 = 0.70
SPEED_DECEL_MPS2 = 1.20
# The recorded real-room GT run stays below ~0.14 rad/s (99th percentile).
# Faster simulated pivots make adjacent scans differ too much and produce
# duplicated walls in LiDAR-only mapping.
PIVOT_RATE_RAD_S = 0.13
PIVOT_FINISH_RAD = math.radians(2.5)
ROLLING_LOOKAHEAD_M = 0.85
ROLLING_CTE_GAIN = 0.20


def _capped_target_s(wps, s, i0, i1, seg_s, lookahead):
    """Fixed-only lookahead that cannot see through a dense pivot block."""
    target = min(s[i1], seg_s + lookahead)
    j = i0
    while j < i1:
        if _is_pivot_segment(wps, j):
            return min(target, s[j] + 1e-6)
        if s[j + 1] >= target:
            break
        j += 1
    return target


def _smooth_rolling_steer(wps, s, state, x, y, yaw, raw):
    """Follow route geometry without chasing centimetre-scale GT scatter."""
    if not wps or state.i >= len(wps) - 1:
        return float(raw.steer)
    end = _leg_end(wps, state.i)
    a, b = wps[state.i], wps[state.i + 1]
    dx, dy = float(b['x']) - float(a['x']), float(b['y']) - float(a['y'])
    span2 = dx * dx + dy * dy
    if span2 < 1e-12:
        return float(raw.steer)
    t = max(0.0, min(1.0, ((x - a['x']) * dx + (y - a['y']) * dy) / span2))
    seg_s = s[state.i] + t * (s[state.i + 1] - s[state.i])
    target_s = _capped_target_s(
        wps, s, state.i, end, seg_s, ROLLING_LOOKAHEAD_M,
    )
    lx, ly = _point_on_leg(wps, s, state.i, end, target_s)
    reverse = _travel_direction(wps, state.i) < 0
    bearing = math.atan2(ly - y, lx - x)
    alpha = wrap(bearing - yaw - (math.pi if reverse else 0.0))
    ld = max(0.50, math.hypot(lx - x, ly - y))
    steer = math.atan2(2.0 * WHEELBASE_M * math.sin(alpha), ld)
    if reverse:
        steer = -steer

    px, py = a['x'] + t * dx, a['y'] + t * dy
    path_yaw = math.atan2(dy, dx)
    cte_l = -math.sin(path_yaw) * (x - px) + math.cos(path_yaw) * (y - py)
    correction = -math.atan(ROLLING_CTE_GAIN * cte_l / 0.50)
    if reverse:
        correction = -correction
    return max(-MAX_STEER_RAD, min(MAX_STEER_RAD, steer + correction))


def _pivot_block_end(wps, start: int) -> int:
    end = int(start)
    while end < len(wps) - 1 and _is_pivot_segment(wps, end):
        end += 1
    return end


def _fixed_pivot(wps, state: FollowState, x, y, yaw, now):
    """One monotonic turn to the final yaw of a stationary nav block."""
    active_end = getattr(state, '_fixed_pivot_end', None)
    if active_end is None:
        if state.i >= len(wps) - 1 or not _is_pivot_segment(wps, state.i):
            return None
        active_end = _pivot_block_end(wps, state.i)
        final_yaw = float(wps[active_end]['yaw'])
        initial_error = wrap(final_yaw - yaw)
        state._fixed_pivot_end = active_end
        state._fixed_pivot_yaw = final_yaw
        state._fixed_pivot_sign = 1 if initial_error >= 0.0 else -1
        state._fixed_pivot_ready_at = float(now) + STEER_SETTLE_S

    final_yaw = float(state._fixed_pivot_yaw)
    # Keep the physical pivot anchor fixed.  The replay safety layer uses the
    # command carrot to measure translation during a stationary yaw block.
    anchor = wps[int(state.i)]
    pivot_xy = (float(anchor['x']), float(anchor['y']))
    turn_sign = int(state._fixed_pivot_sign)
    error = wrap(final_yaw - yaw)
    crossed_target = error * turn_sign <= 0.0
    if abs(error) <= PIVOT_FINISH_RAD or crossed_target:
        state.i = int(active_end)
        state._fixed_pivot_end = None
        state._fixed_pivot_ready_at = None
        state.drive_ready_at = float(now) + STEER_SETTLE_S
        return FollowCommand(
            0.0, math.copysign(math.pi / 2.0, turn_sign), pivot_xy, 0.0,
            False, False, f'fixed-pivot-done i={state.i}',
        )

    steer = math.copysign(math.pi / 2.0, turn_sign)
    if float(now) < float(state._fixed_pivot_ready_at):
        wheel = 0.0
        info = f'fixed-pivot-align i={state.i}->{active_end}'
    else:
        wheel, steer = body_twist_to_wheel(
            0.0, math.copysign(PIVOT_RATE_RAD_S, turn_sign))
        info = (
            f'fixed-pivot i={state.i}->{active_end} '
            f'err={math.degrees(error):.1f}deg'
        )
    return FollowCommand(
        wheel, steer, pivot_xy, 0.0, False, False, info,
    )


def command(
    wps,
    s,
    state: FollowState,
    x: float,
    y: float,
    yaw: float,
    now: float,
    v_max: float = 0.70,
) -> FollowCommand:
    """Return the stable controller command with smooth rolling steering."""
    pivot = _fixed_pivot(wps, state, x, y, yaw, now)
    if pivot is not None:
        state._fixed_steer = float(pivot.steer)
        state._fixed_steer_t = float(now)
        state._fixed_speed = 0.0
        return pivot
    raw = stable_command(wps, s, state, x, y, yaw, now, v_max)

    previous = getattr(state, '_fixed_steer', None)
    previous_t = getattr(state, '_fixed_steer_t', None)
    special = (
        raw.info.startswith(('align-pivot', 'pivot-yaw', 'align-drive'))
        or raw.info.startswith(('arrive dock=', 'hold dock=', 'done'))
        or raw.dock
        or abs(raw.wheel_v) < 1e-6
    )
    if previous is None or previous_t is None or special:
        state._fixed_steer = float(raw.steer)
        state._fixed_steer_t = float(now)
        if abs(raw.steer) >= TURN_SIGN_ENTER_RAD:
            state._fixed_turn_sign = 1 if raw.steer > 0.0 else -1
        state._fixed_turn_candidate = 0
        state._fixed_turn_candidate_since = None
        state._fixed_speed = abs(float(raw.wheel_v))
        return raw

    dt = max(1e-3, min(MAX_FILTER_DT_S, float(now) - float(previous_t)))
    target = _smooth_rolling_steer(wps, s, state, x, y, yaw, raw)
    target_sign = (
        1 if target >= TURN_SIGN_ENTER_RAD
        else -1 if target <= -TURN_SIGN_ENTER_RAD
        else 0
    )
    turn_sign = int(getattr(state, '_fixed_turn_sign', 0))
    if target_sign and turn_sign and target_sign != turn_sign:
        candidate = int(getattr(state, '_fixed_turn_candidate', 0))
        since = getattr(state, '_fixed_turn_candidate_since', None)
        if candidate != target_sign or since is None:
            state._fixed_turn_candidate = target_sign
            state._fixed_turn_candidate_since = float(now)
            target = float(previous)
        elif float(now) - float(since) < TURN_SIGN_CONFIRM_S:
            # Do not twitch toward the opposite side on a one/two-frame
            # correction. A genuine S-bend persists and is accepted below.
            target = float(previous)
        else:
            state._fixed_turn_sign = target_sign
            state._fixed_turn_candidate = 0
            state._fixed_turn_candidate_since = None
    elif target_sign:
        state._fixed_turn_sign = target_sign
        state._fixed_turn_candidate = 0
        state._fixed_turn_candidate_since = None
    error = target - float(previous)
    if abs(error) <= STEER_DEADBAND_RAD:
        target = float(previous)

    alpha = dt / (STEER_FILTER_TAU_S + dt)
    filtered = float(previous) + alpha * (target - float(previous))
    max_step = STEER_RATE_RAD_S * dt
    filtered = float(previous) + max(-max_step, min(max_step, filtered - float(previous)))

    state._fixed_steer = filtered
    state._fixed_steer_t = float(now)

    # The log contains many near-zero enc_v samples even on long straights.
    # Preserve direction from the proven follower, but use a stable spatial
    # speed law: normal room cruise on straights and real-recording speed in
    # turns. Dock creep and all stationary phases were returned above.
    steer_abs = abs(filtered)
    u = max(0.0, min(1.0, (
        steer_abs - STRAIGHT_STEER_RAD
    ) / (TURN_STEER_RAD - STRAIGHT_STEER_RAD)))
    speed_target = min(v_max, (1.0 - u) * STRAIGHT_SPEED_MPS + u * TURN_SPEED_MPS)
    speed = float(getattr(state, '_fixed_speed', abs(float(raw.wheel_v))))
    rate = SPEED_ACCEL_MPS2 if speed_target > speed else SPEED_DECEL_MPS2
    speed += max(-rate * dt, min(rate * dt, speed_target - speed))
    state._fixed_speed = speed
    wheel = math.copysign(speed, raw.wheel_v)
    return replace(
        raw, wheel_v=wheel, steer=filtered,
        info=f'{raw.info} smooth=1 vprof={speed:.2f}',
    )
