"""Spatial follow of room-GT nav poses (rear-axle polyline).

Steering is pure-pursuit toward the next point on the recorded (x, y)
polyline. Speed is the logged encoder wheel speed ``enc_v``. There is no
in-place ±90° pivot: that is what turned a reverse dock into circles.
"""
from __future__ import annotations

import csv
import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from fliftbot_sim.support.real_room_gt import PALLET_ZONE_E, PALLET_ZONE_S

from .tricycle_model import WHEELBASE_M, body_twist_to_wheel

TINE_MID_X_M = 0.37
LOOKAHEAD_M = 0.40
# The real log reaches ~78 degrees on tight rolling arcs (not only pivots),
# and the simulated steering joint is physically limited to ±90 degrees.
MAX_STEER_RAD = math.radians(80.0)
DOCK_ARRIVE_M = 0.10
DOCK_HOLD_S = 1.5
SEG_ADVANCE_T = 0.90
SEG_ADVANCE_M = 0.12
DOCK_SNAP_M = 0.35
MIN_MOVING_ENC_MPS = 0.05
PAUSE_FILL_MPS = 0.32
CREEP_DIST_M = 0.45
PIVOT_SEGMENT_M = 0.020
PIVOT_STEP_DEG = 1.0
PIVOT_ARRIVE_DEG = 2.0
PIVOT_WINDOW = 8
PIVOT_WINDOW_RADIUS_M = 0.040
PIVOT_WINDOW_YAW_DEG = 10.0
STEER_SETTLE_S = 0.9


def wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def pallet_docks() -> list[tuple[str, float, float, float]]:
    south_x = PALLET_ZONE_S['x'] + PALLET_ZONE_S['w'] / 2.0
    south_y = PALLET_ZONE_S['y'] + PALLET_ZONE_S['d'] / 2.0
    north_x = PALLET_ZONE_E['x'] + PALLET_ZONE_E['w'] / 2.0
    north_y = PALLET_ZONE_E['y'] + PALLET_ZONE_E['d'] / 2.0
    return [
        ('south', south_x, south_y - TINE_MID_X_M, math.pi / 2.0),
        ('north', north_x, north_y + TINE_MID_X_M, -math.pi / 2.0),
    ]


def _chord_direction(yaw: float, dx: float, dy: float) -> int:
    if math.hypot(dx, dy) < 0.01:
        return 0
    along = math.cos(yaw) * dx + math.sin(yaw) * dy
    return 1 if along >= 0.0 else -1


def annotate_waypoints(wps: list[dict[str, Any]]) -> list[dict[str, Any]]:
    """Fill direction and snap reversal poses that already sit in a bay."""
    out = [dict(wp) for wp in wps]
    _fill_directions(out)

    docks = pallet_docks()
    for i in range(len(out) - 1):
        if not out[i]['direction']:
            continue
        j = i + 1
        while j < len(out) and not out[j]['direction']:
            j += 1
        if j >= len(out) or out[j]['direction'] == out[i]['direction']:
            continue
        endpoint = i + 1
        for name, dx, dy, dyaw in docks:
            if math.hypot(out[endpoint]['x'] - dx, out[endpoint]['y'] - dy) < DOCK_SNAP_M:
                out[endpoint]['x'] = round(dx, 4)
                out[endpoint]['y'] = round(dy, 4)
                out[endpoint]['yaw'] = round(dyaw, 5)
                out[endpoint]['dock'] = name
                _straighten_dock_approach(out, endpoint, dx, dy, dyaw)
                break
    _fill_directions(out)
    return out


def _fill_directions(out: list[dict[str, Any]]) -> None:
    for i, wp in enumerate(out):
        if i + 1 >= len(out):
            wp['direction'] = int(wp.get('direction') or 0)
            continue
        nxt = out[i + 1]
        wp['direction'] = _chord_direction(
            float(wp['yaw']),
            float(nxt['x']) - float(wp['x']),
            float(nxt['y']) - float(wp['y']),
        )


def _straighten_dock_approach(
    wps: list[dict[str, Any]],
    endpoint: int,
    dock_x: float,
    dock_y: float,
    dock_yaw: float,
) -> None:
    """Last metre of a bay approach is the dock centerline, not a dog-leg snap."""
    hx, hy = math.cos(dock_yaw), math.sin(dock_yaw)
    acc = 0.0
    i = endpoint
    while i > 0 and acc < 1.20:
        prev = wps[i - 1]
        acc += math.hypot(wps[i]['x'] - prev['x'], wps[i]['y'] - prev['y'])
        t = (prev['x'] - dock_x) * hx + (prev['y'] - dock_y) * hy
        t = max(0.0, t)
        if acc < 0.40:
            prev['yaw'] = round(dock_yaw, 5)
        i -= 1


def find_move_logger(track_path: Path) -> Path | None:
    parent = track_path.expanduser().resolve().parent
    for folder in (parent, parent.parent):
        hits = sorted(folder.glob('fliftbot_move_logger_*.log'))
        if hits:
            return hits[-1]
    return None


def attach_enc_v(wps: list[dict[str, Any]], logger: Path) -> None:
    wanted = {int(wp['line']) for wp in wps if 'line' in wp}
    if not wanted:
        return
    found: dict[int, tuple[float, float]] = {}
    with logger.open(encoding='utf-8', newline='') as stream:
        for lineno, row in enumerate(csv.DictReader(stream), start=2):
            if lineno not in wanted:
                continue
            try:
                found[lineno] = (float(row['enc_v']), float(row['enc_dgr']))
            except (KeyError, TypeError, ValueError):
                found[lineno] = (0.0, 0.0)
    for wp in wps:
        line = wp.get('line')
        if line is None or int(line) not in found:
            continue
        enc_v, enc_dgr = found[int(line)]
        wp['enc_v'] = round(enc_v, 4)
        wp['enc_dgr'] = round(enc_dgr, 3)


def load_gt_track(path: Path) -> list[dict[str, Any]]:
    raw = [
        json.loads(line)
        for line in path.read_text(encoding='utf-8').splitlines()
        if line.strip()
    ]
    if len(raw) < 2:
        raise ValueError(f'need ≥2 poses in {path}')
    if 'enc_v' not in raw[0]:
        logger = find_move_logger(path)
        if logger is not None:
            attach_enc_v(raw, logger)
    return annotate_waypoints(raw)


def cum_s(wps: list[dict[str, Any]]) -> list[float]:
    s = [0.0]
    for a, b in zip(wps, wps[1:]):
        s.append(s[-1] + math.hypot(b['x'] - a['x'], b['y'] - a['y']))
    return s


def _travel_direction(wps: list[dict[str, Any]], i: int) -> int:
    for k in range(i, len(wps)):
        d = int(wps[k].get('direction') or 0)
        if d:
            return d
    return 1


def _pivot_cmd(heading_err: float, carrot: tuple[float, float],
               remaining: float, reverse: bool, dock: bool,
               info: str) -> FollowCommand:
    wz = math.copysign(0.40, heading_err)
    wheel, steer = body_twist_to_wheel(0.0, wz)
    return FollowCommand(wheel, steer, carrot, remaining, reverse, dock, info)


def _is_pivot_segment(wps: list[dict[str, Any]], i: int) -> bool:
    if i < 0 or i + 1 >= len(wps):
        return False
    a, b = wps[i], wps[i + 1]
    chord = math.hypot(b['x'] - a['x'], b['y'] - a['y'])
    yaw_step = abs(wrap(float(b['yaw']) - float(a['yaw'])))
    if chord >= PIVOT_SEGMENT_M or yaw_step < math.radians(PIVOT_STEP_DEG):
        return False
    # A single dense sample on a normal curve can also move <2 cm and turn
    # >1 degree.  Require a sustained heading change while the nav origin
    # remains inside a 4 cm neighbourhood; this distinguishes true rear-axle
    # pivots from slow rolling bends.
    for direction in (1, -1):
        yaw_sum = 0.0
        x0, y0 = float(a['x']), float(a['y'])
        for step in range(PIVOT_WINDOW):
            k = i + direction * step
            if direction < 0:
                k -= 1
            if k < 0 or k + 1 >= len(wps):
                break
            p, q = wps[k], wps[k + 1]
            probe = q if direction > 0 else p
            if math.hypot(float(probe['x']) - x0, float(probe['y']) - y0) > PIVOT_WINDOW_RADIUS_M:
                break
            yaw_sum += abs(wrap(float(q['yaw']) - float(p['yaw'])))
            if yaw_sum >= math.radians(PIVOT_WINDOW_YAW_DEG):
                return True
    return False


def _leg_end(wps: list[dict[str, Any]], i: int) -> int:
    """Last vertex of the current ±1 direction run (the reversal/dock)."""
    n = len(wps)
    direction = _travel_direction(wps, i)
    k = i
    while k + 1 < n - 1:
        if _travel_direction(wps, k + 1) != direction:
            break
        k += 1
    return min(k + 1, n - 1)


def _point_on_leg(
    wps: list[dict[str, Any]],
    s: list[float],
    i0: int,
    i1: int,
    target_s: float,
) -> tuple[float, float]:
    target_s = max(s[i0], min(s[i1], target_s))
    j = i0
    while j < i1 and s[j + 1] < target_s:
        j += 1
    span = s[j + 1] - s[j]
    u = 0.0 if span < 1e-9 else (target_s - s[j]) / span
    a, b = wps[j], wps[j + 1]
    return a['x'] + u * (b['x'] - a['x']), a['y'] + u * (b['y'] - a['y'])


def _capped_target_s(
    wps: list[dict[str, Any]],
    s: list[float],
    i0: int,
    i1: int,
    seg_s: float,
    lookahead: float,
) -> float:
    """Lookahead that stops at a recorded in-place yaw change."""
    target = min(s[i1], seg_s + lookahead)
    j = i0
    while j < i1:
        span = s[j + 1] - s[j]
        yaw_jump = abs(wrap(float(wps[j + 1]['yaw']) - float(wps[j]['yaw'])))
        if span < 0.03 and yaw_jump > math.radians(8.0):
            return min(target, s[j] + 1e-6)
        if s[j + 1] >= target:
            break
        j += 1
    return target


@dataclass
class FollowState:
    i: int = 0
    hold_until: float | None = None
    done: bool = False
    last_enc_sign: float = -1.0
    pivot_sign: int = 0
    pivot_ready_at: float | None = None
    drive_ready_at: float | None = None


@dataclass
class FollowCommand:
    wheel_v: float
    steer: float
    carrot: tuple[float, float]
    remaining: float
    reverse: bool
    dock: bool
    info: str


def command(
    wps: list[dict[str, Any]],
    s: list[float],
    state: FollowState,
    x: float,
    y: float,
    yaw: float,
    now: float,
    v_max: float = 0.70,
) -> FollowCommand:
    n = len(wps)
    if state.done or state.i >= n - 1:
        state.done = True
        return FollowCommand(0.0, 0.0, (x, y), 0.0, False, False, 'done')

    # The real robot changes nav_dgr by tens of degrees while its rear-axle
    # origin is essentially stationary at every hairpin.  Treat those samples
    # as an explicit tricycle pivot.  Inferring a carrot direction from the
    # millimetre-scale GNSS/nav jitter makes the controller drive away from the
    # route (and was the cause of the first-turn collision).
    while state.i < n - 1:
        a0, b0 = wps[state.i], wps[state.i + 1]
        chord = math.hypot(b0['x'] - a0['x'], b0['y'] - a0['y'])
        if not _is_pivot_segment(wps, state.i):
            break
        yaw_err = wrap(float(b0['yaw']) - yaw)
        if abs(yaw_err) <= math.radians(PIVOT_ARRIVE_DEG):
            state.i += 1
            continue
        pivot_sign = 1 if yaw_err > 0.0 else -1
        if state.pivot_sign != pivot_sign:
            state.pivot_sign = pivot_sign
            state.pivot_ready_at = now + STEER_SETTLE_S
        if state.pivot_ready_at is not None and now < state.pivot_ready_at:
            return FollowCommand(
                0.0, math.copysign(math.pi / 2.0, yaw_err),
                (float(a0['x']), float(a0['y'])), chord, False, False,
                f'align-pivot i={state.i} err={math.degrees(yaw_err):.1f}deg',
            )
        return _pivot_cmd(
            yaw_err, (float(a0['x']), float(a0['y'])), chord,
            False, False,
            f'pivot-yaw i={state.i} err={math.degrees(yaw_err):.1f}deg',
        )

    # Leaving a ±90° pivot also needs a stationary steering-settle phase.
    # Otherwise the drive wheel produces a large sideways impulse while the
    # position controller slews back to the route steering angle.
    if state.pivot_sign:
        state.pivot_sign = 0
        state.pivot_ready_at = None
        state.drive_ready_at = now + STEER_SETTLE_S

    end = _leg_end(wps, state.i)
    direction = _travel_direction(wps, state.i)
    use_rev = direction < 0
    end_wp = wps[end]
    is_dock = bool(end_wp.get('dock'))
    more_after = end < n - 1
    endpoint_dist = math.hypot(end_wp['x'] - x, end_wp['y'] - y)

    if state.hold_until is not None:
        if now < state.hold_until:
            return FollowCommand(
                0.0, 0.0, (end_wp['x'], end_wp['y']), endpoint_dist,
                use_rev, is_dock, f'hold dock={end_wp.get("dock")}',
            )
        state.hold_until = None
        state.i = end
        if state.i >= n - 1:
            state.done = True
            return FollowCommand(0.0, 0.0, (x, y), 0.0, False, False, 'done')
        return command(wps, s, state, x, y, yaw, now, v_max)

    # Advance only along this direction-leg. Never nearest-point onto the
    # overlapping exit of a pallet bay.
    advances = 0
    while state.i < end:
        a, b = wps[state.i], wps[state.i + 1]
        dx, dy = b['x'] - a['x'], b['y'] - a['y']
        span2 = dx * dx + dy * dy
        if span2 < 1e-12:
            state.i += 1
            advances += 1
            if advances >= 5:
                break
            continue
        t = ((x - a['x']) * dx + (y - a['y']) * dy) / span2
        dist_b = math.hypot(b['x'] - x, b['y'] - y)
        last_on_leg = (state.i + 1) >= end
        if last_on_leg:
            break
        if t > SEG_ADVANCE_T or dist_b < SEG_ADVANCE_M:
            state.i += 1
            advances += 1
            # Dense stationary nav samples share virtually one coordinate.
            # Bounding progress per control tick guarantees that the next
            # invocation observes their nav_dgr turn instead of jumping over
            # the complete block (590 -> 626 in the reported failure).
            if advances >= 5:
                break
            continue
        break

    a, b = wps[state.i], wps[min(state.i + 1, n - 1)]
    dx, dy = b['x'] - a['x'], b['y'] - a['y']
    span2 = dx * dx + dy * dy
    if span2 < 1e-12:
        state.i += 1
        return command(wps, s, state, x, y, yaw, now, v_max)
    t = 0.0 if span2 < 1e-12 else ((x - a['x']) * dx + (y - a['y']) * dy) / span2
    t_cl = max(0.0, min(1.0, t))
    seg_s = s[state.i] + t_cl * (s[min(state.i + 1, n - 1)] - s[state.i])
    remaining = max(0.0, s[end] - seg_s)

    if more_after or is_dock:
        arrived = endpoint_dist < DOCK_ARRIVE_M
        if arrived:
            if is_dock:
                state.hold_until = now + DOCK_HOLD_S
                return FollowCommand(
                    0.0, 0.0, (end_wp['x'], end_wp['y']), endpoint_dist,
                    use_rev, True, f'arrive dock={end_wp.get("dock")}',
                )
            state.i = end
            if state.i >= n - 1:
                state.done = True
                return FollowCommand(0.0, 0.0, (x, y), 0.0, False, False, 'done')
            return command(wps, s, state, x, y, yaw, now, v_max)
        lx, ly = end_wp['x'], end_wp['y']
        if is_dock and endpoint_dist < 1.20:
            lx, ly = end_wp['x'], end_wp['y']
        elif remaining > LOOKAHEAD_M:
            lx, ly = _point_on_leg(
                wps, s, state.i, end,
                _capped_target_s(wps, s, state.i, end, seg_s, LOOKAHEAD_M),
            )
    else:
        if endpoint_dist < DOCK_ARRIVE_M:
            state.done = True
            return FollowCommand(0.0, 0.0, (x, y), 0.0, False, False, 'done')
        lx, ly = _point_on_leg(
            wps, s, state.i, end,
            _capped_target_s(wps, s, state.i, end, seg_s, LOOKAHEAD_M),
        )

    bearing = math.atan2(ly - y, lx - x)
    alpha = wrap(bearing - yaw - (math.pi if use_rev else 0.0))
    # Never invent an in-place turn merely because the carrot fell behind.
    # Recorded stationary turns are handled above from nav_dgr; pivoting here
    # makes a transient steering impulse and can move the chassis off-route.
    ld = max(0.20, math.hypot(lx - x, ly - y))
    steer = math.atan2(2.0 * WHEELBASE_M * math.sin(alpha), ld)
    # With negative body velocity the same steering angle produces the
    # opposite yaw rate.  Alpha above is measured from the reverse-facing
    # heading, therefore reverse the pure-pursuit curvature as well.
    if use_rev:
        steer = -steer
    enc = float(wps[state.i].get('enc_v', 0.0))
    px = a['x'] + t_cl * dx
    py = a['y'] + t_cl * dy
    path_yaw = math.atan2(dy, dx) if span2 > 1e-12 else float(a['yaw'])
    cte_l = -math.sin(path_yaw) * (x - px) + math.cos(path_yaw) * (y - py)
    # cte_l is positive when the robot is left of the directed path.  A
    # forward tricycle must steer right (negative) to return, hence the minus.
    # The previous sign reduced left steering while the robot was already
    # below the eastbound arc at poses 480--501 and caused monotonic runaway.
    stanley = -math.atan(
        1.4 * cte_l / max(0.20, abs(enc) if abs(enc) > 0.05 else 0.30))
    if use_rev:
        stanley = -stanley
    steer = max(-MAX_STEER_RAD, min(MAX_STEER_RAD, steer + stanley))

    if abs(enc) >= MIN_MOVING_ENC_MPS:
        state.last_enc_sign = 1.0 if enc > 0.0 else -1.0
        mag = min(v_max, abs(enc))
        wheel = math.copysign(mag, enc)
    else:
        mag = min(v_max, PAUSE_FILL_MPS)
        sign = state.last_enc_sign
        if direction:
            # body +X is direction==+1; enc_v = -body_vx
            sign = -1.0 if direction > 0 else 1.0
        wheel = sign * mag
    creep_d = endpoint_dist if (is_dock or more_after) else remaining
    if creep_d < CREEP_DIST_M:
        creep = max(0.08, 0.55 * creep_d)
        wheel = math.copysign(min(abs(wheel), creep), wheel)

    info = f'i={state.i}/{n-1} end={end} rem={remaining:.2f}'
    if state.drive_ready_at is not None:
        if now < state.drive_ready_at:
            wheel = 0.0
            info = f'align-drive i={state.i} steer={math.degrees(steer):.1f}deg'
        else:
            state.drive_ready_at = None
    return FollowCommand(
        wheel, steer, (lx, ly), remaining, use_rev, is_dock,
        info,
    )
