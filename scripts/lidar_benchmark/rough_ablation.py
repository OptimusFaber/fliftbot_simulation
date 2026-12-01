#!/usr/bin/python3
"""Replay experimental rough matcher variants on one recorded run.

GT is used only after estimation to calculate errors. The source matcher is
imported unchanged; experimental behavior is limited to this benchmark.
"""
import argparse
import csv
import json
import math
import sys
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np
from scipy.spatial import cKDTree

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'fliftbot_data_collect'))
from live_mapping import LiveState, RoughLidarMapper  # noqa: E402
from compare import cloud, compose, downsample, load, relative, rot, wrap  # noqa: E402


class ExperimentalMatcher(RoughLidarMapper):
    def __init__(self, args, state, predict=False, refine=False, stable_only=False):
        super().__init__(args, state)
        self.predict = predict
        self.refine = refine
        self.stable_only = stable_only
        self.current_t = None
        self.previous_t = None
        self.previous_step = np.zeros(3)
        self.predicted_pose = None
        self.previous_score = 0.
        self.refine_attempts = 0
        self.refine_applied = 0

    def process(self, points, timestamp=None, selected=False):
        old = np.array(self.pose)
        if self.stable_only and self.evidence:
            self.cells = {cell for cell, value in self.evidence.items()
                          if value >= self.args.display_threshold}
            self.near_cells = {
                neighbor for cx, cy in self.cells
                for neighbor in ((cx + 1, cy), (cx - 1, cy),
                                 (cx, cy + 1), (cx, cy - 1))
                if neighbor not in self.cells
            }
        if (self.predict and self.previous_t is not None and self.current_t is not None
                and timestamp is not None and timestamp > self.current_t):
            ratio = min(2.0, (timestamp - self.current_t) /
                        max(self.current_t - self.previous_t, .01))
            step = self.previous_step * ratio
            step[:2] = np.clip(step[:2], -.25, .25)
            step[2] = np.clip(step[2], -math.radians(6), math.radians(6))
            self.predicted_pose = compose(old, step)
        else:
            self.predicted_pose = None
        super().process(points, timestamp, selected)
        if timestamp is not None:
            if self.current_t is not None:
                self.previous_t = self.current_t
            self.current_t = timestamp
        self.previous_step = relative(old, np.array(self.pose))

    def _search(self, sample, center, xy_radius, xy_step,
                yaw_radius_deg, yaw_step_deg, motion_origin=None):
        if xy_radius == 0:
            result = super()._search(sample, center, xy_radius, xy_step,
                                     yaw_radius_deg, yaw_step_deg, motion_origin)
            self.previous_score = result[0][0]
            return result
        if xy_radius >= .4 and self.predicted_pose is not None:
            center = self.predicted_pose
        result = super()._search(sample, center, xy_radius, xy_step,
                                 yaw_radius_deg, yaw_step_deg, motion_origin)
        if self.refine and xy_radius <= .04 and result[0][0] >= self.previous_score + .02:
            score, x, y, yaw = result[0]
            revised = self.refine_on_map(np.asarray(sample), np.array([x, y, yaw]))
            result = ((score, *revised), result[1])
        return result

    def refine_on_map(self, points, initial):
        self.refine_attempts += 1
        if len(points) < 30:
            return initial
        # Confirmed occupied cells in a 10 m neighborhood form the local map.
        radius2 = 10.0 ** 2
        ref = np.array([(cx * self.resolution, cy * self.resolution)
                        for (cx, cy), evidence in self.evidence.items()
                        if evidence >= self.args.display_threshold and
                        (cx * self.resolution - initial[0]) ** 2 +
                        (cy * self.resolution - initial[1]) ** 2 <= radius2])
        if len(ref) < 60:
            return initial
        tree = cKDTree(ref)
        _, ids = tree.query(ref, k=6)
        neighbors = ref[ids]
        centered = neighbors - neighbors.mean(axis=1)[:, None, :]
        cov = np.einsum('nki,nkj->nij', centered, centered) / 6
        vals, vecs = np.linalg.eigh(cov)
        normals = vecs[:, :, 0]
        linear = vals[:, 1] > 4 * vals[:, 0] + 1e-6
        pose = initial.copy()
        for _ in range(6):
            rp = points @ rot(pose[2]).T
            world = rp + pose[:2]
            distance, nearest = tree.query(world)
            good = (distance < .25) & linear[nearest]
            if good.sum() < 30:
                return initial
            n = normals[nearest[good]]
            v = rp[good]
            residual = np.sum(n * (world[good] - ref[nearest[good]]), axis=1)
            jac = np.c_[n, -n[:, 0] * v[:, 1] + n[:, 1] * v[:, 0]]
            weights = np.minimum(1., .05 / np.maximum(abs(residual), 1e-8))
            delta = np.linalg.lstsq(jac.T @ (weights[:, None] * jac) +
                                    np.eye(3) * 1e-6,
                                    -jac.T @ (weights * residual), rcond=None)[0]
            pose += delta
            pose[2] = wrap(pose[2])
            if np.linalg.norm(delta) < 1e-5:
                break
        # Stay inside the rough matcher's fine-search neighborhood.
        if np.linalg.norm(pose[:2] - initial[:2]) > .04 or abs(wrap(pose[2] - initial[2])) > math.radians(.4):
            return initial
        self.refine_applied += 1
        return pose


def options():
    return SimpleNamespace(map_resolution=.06, mapping_every=1,
        map_observation_range=12., mapping_range=10., match_points=96,
        search_translation=.4, search_rotation_deg=12., min_match_score=.12,
        max_map_cells=60000, hit_increment=3, miss_decay=2,
        display_threshold=5, evidence_cap=15, max_display_speed=3.,
        speed_smoothing=.25, lidar_offset_x=0., lidar_offset_y=0.,
        map_point_stride=1, occluded_decay_every=0, pose_events=None)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('recording', type=Path)
    parser.add_argument('--variant', choices=['prediction', 'refine', 'combined', 'stable_map'], required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    pairs, gt = load(args.recording)
    ts = np.array([left['t'] for left, _ in pairs])
    truth = np.column_stack([np.interp(ts, gt[:, 0], gt[:, i]) for i in range(1, 4)])
    truth = np.array([relative(truth[0], pose) for pose in truth])
    state = LiveState()
    matcher = ExperimentalMatcher(options(), state,
                                 predict=args.variant in ('prediction', 'combined'),
                                 refine=args.variant in ('refine', 'combined'),
                                 stable_only=args.variant == 'stable_map')
    estimates = []
    started = time.perf_counter()
    try:
        for index, (left, right) in enumerate(pairs):
            points = downsample(np.concatenate([cloud(left, 'left'), cloud(right, 'right')]))
            matcher.process(points, ts[index], selected=True)
            x, y, yaw_deg = state.snapshot(False)['pose']
            estimates.append([x, y, math.radians(yaw_deg)])
            if index % 500 == 0:
                print(f'{args.variant}: {index}/{len(pairs)}', flush=True)
    finally:
        matcher.close()
    elapsed = time.perf_counter() - started
    estimates = np.array(estimates)
    error = np.linalg.norm(estimates[:, :2] - truth[:, :2], axis=1)
    yaw_error = np.degrees(np.arctan2(np.sin(estimates[:, 2] - truth[:, 2]),
                                     np.cos(estimates[:, 2] - truth[:, 2])))
    with (args.output / f'{args.variant}_comparison.csv').open('w') as f:
        writer = csv.writer(f)
        writer.writerow(['t', 'gt_x', 'gt_y', 'gt_yaw_rad', 'x', 'y', 'yaw_rad',
                         'position_error_m', 'yaw_error_deg'])
        writer.writerows(np.c_[ts, truth, estimates, error, yaw_error])
    metrics = dict(variant=args.variant, samples=len(ts), duration_s=float(ts[-1] - ts[0]),
                   position_rmse_m=float(np.sqrt(np.mean(error ** 2))),
                   position_p95_m=float(np.percentile(error, 95)),
                   final_error_m=float(error[-1]), max_error_m=float(error.max()),
                   yaw_rmse_deg=float(np.sqrt(np.mean(yaw_error ** 2))),
                   final_yaw_error_deg=float(yaw_error[-1]),
                   processing_ms_per_pair=1000 * elapsed / len(ts),
                   refine_attempts=matcher.refine_attempts,
                   refine_applied=matcher.refine_applied,
                   recording=str(args.recording.resolve()))
    (args.output / f'{args.variant}_summary.json').write_text(json.dumps(metrics, indent=2))
    print(json.dumps(metrics, indent=2), flush=True)


if __name__ == '__main__':
    main()
