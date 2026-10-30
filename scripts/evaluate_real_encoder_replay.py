#!/usr/bin/env python3
"""Compare a Gazebo encoder replay with source enc_* and nav_* ground truth."""
import argparse, csv, json, math
from datetime import datetime, timedelta
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

WHEELBASE = 1.410


def parse_time(value):
    return datetime.strptime(value, '%Y_%m_%d_%H_%M_%S_%f')


def relative(points):
    x0, y0, a0 = points[0][1:4]
    c, s = math.cos(a0), math.sin(a0)
    return [(t, c*(x-x0)+s*(y-y0), -s*(x-x0)+c*(y-y0),
             math.atan2(math.sin(a-a0), math.cos(a-a0))) for t, x, y, a in points]


def integrate(samples):
    x = y = yaw = 0.0
    out = [(samples[0][0], x, y, yaw)]
    for a, b in zip(samples, samples[1:]):
        dt = b[0] - a[0]
        if not 0 < dt <= .5:
            continue
        speed = -.5 * (a[1] + b[1])
        steer = math.radians(.5 * (a[2] + b[2]))
        vx = speed * math.cos(steer)
        wz = speed * math.sin(steer) / WHEELBASE
        da = wz * dt
        if abs(wz) < 1e-10:
            dx, dy = vx*dt, 0.0
        else:
            dx, dy = vx*math.sin(da)/wz, vx*(1-math.cos(da))/wz
        c, s = math.cos(yaw), math.sin(yaw)
        x += c*dx-s*dy; y += s*dx+c*dy
        yaw = math.atan2(math.sin(yaw+da), math.cos(yaw+da))
        out.append((b[0], x, y, yaw))
    return out


def interp_xy(reference, query):
    t = np.array([p[0] for p in reference])
    return np.column_stack([np.interp(query, t, [p[k] for p in reference]) for k in (1, 2)])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--encoder', required=True)
    ap.add_argument('--replay', required=True)
    ap.add_argument('--logger', required=True)
    ap.add_argument('--out-dir', required=True)
    args = ap.parse_args()
    enc_rows = [json.loads(x) for x in Path(args.encoder).read_text().splitlines() if x.strip()]
    t0 = float(enc_rows[0]['enc_unix'])
    source = [(float(r['enc_unix'])-t0, float(r['enc_v']), float(r['enc_dgr'])) for r in enc_rows]
    replay = [json.loads(x) for x in Path(args.replay).read_text().splitlines() if x.strip()]
    moving = [r for r in replay if r['replay_t'] >= 0 and r.get('wheel') and r.get('odom')]
    wheel = [(r['replay_t'], r['wheel']['enc_v'], r['wheel']['enc_dgr']) for r in moving]
    odom = relative([(r['replay_t'], r['odom']['x'], r['odom']['y'], r['odom']['yaw']) for r in moving])
    src_traj, wheel_traj = integrate(source), integrate(wheel)

    start_local = parse_time(enc_rows[0]['enc_t']) + timedelta(hours=3)
    end_local = start_local + timedelta(seconds=source[-1][0])
    nav = []
    with Path(args.logger).open(newline='') as f:
        for row in csv.DictReader(f):
            try:
                et = parse_time(row['enc_t'])
                if start_local <= et <= end_local and not row['nav_t'].startswith('1970_'):
                    nav.append(((et-start_local).total_seconds(), float(row['nav_x']),
                                float(row['nav_y']), math.radians(float(row['nav_dgr']))))
            except (ValueError, KeyError):
                pass
    nav = relative(nav)

    source_at = np.column_stack((
        np.interp([p[0] for p in wheel], [p[0] for p in source], [p[1] for p in source]),
        np.interp([p[0] for p in wheel], [p[0] for p in source], [p[2] for p in source])))
    feedback = np.array([[p[1], p[2]] for p in wheel])
    stationary = [r for r in replay if r['replay_t'] < 0 and r.get('odom')]
    sx = [r['odom']['x'] for r in stationary]; sy = [r['odom']['y'] for r in stationary]
    syaw = np.unwrap([r['odom']['yaw'] for r in stationary])

    common_t = np.array([p[0] for p in odom])
    odom_xy = np.array([[p[1], p[2]] for p in odom])
    src_xy = interp_xy(src_traj, common_t)
    wheel_xy = interp_xy(wheel_traj, common_t)
    nav_xy = interp_xy(nav, common_t)
    def pos_stats(a, b):
        e = np.linalg.norm(a-b, axis=1)
        return {'rmse_m': float(np.sqrt(np.mean(e*e))), 'final_m': float(e[-1]), 'max_m': float(e.max())}
    report = {
        'model': {'wheelbase_m': WHEELBASE, 'body_speed': '-enc_v', 'steering': 'enc_dgr'},
        'samples': {'source': len(source), 'replay': len(replay), 'nav': len(nav)},
        'stationary_steering_body_motion': {
            'translation_m': float(math.hypot(max(sx)-min(sx), max(sy)-min(sy))),
            'yaw_deg': float(math.degrees(max(syaw)-min(syaw)))},
        'wheel_feedback_vs_source': {
            'speed_rmse_mps': float(np.sqrt(np.mean((feedback[:,0]-source_at[:,0])**2))),
            'steering_rmse_deg': float(np.sqrt(np.mean((feedback[:,1]-source_at[:,1])**2)))},
        'gazebo_pose_vs_source_encoder_integration': pos_stats(odom_xy, src_xy),
        'gazebo_pose_vs_sim_wheel_integration': pos_stats(odom_xy, wheel_xy),
        'sim_wheel_integration_vs_source_encoder_integration': pos_stats(wheel_xy, src_xy),
        'source_encoder_integration_vs_nav': pos_stats(src_xy, nav_xy),
        'sim_wheel_integration_vs_nav': pos_stats(wheel_xy, nav_xy),
    }
    out = Path(args.out_dir); out.mkdir(parents=True, exist_ok=True)
    (out/'encoder_replay_report.json').write_text(json.dumps(report, indent=2)+'\n')
    plt.figure(figsize=(10, 9))
    for data, label, style in ((nav, 'nav_* GT', 'k-'), (src_traj, 'real enc_* integrated', 'C1-'),
                               (wheel_traj, 'sim wheel integrated', 'C2--'), (odom, 'Gazebo body pose', 'C0-')):
        plt.plot([p[1] for p in data], [p[2] for p in data], style, label=label, linewidth=1.4)
    plt.axis('equal'); plt.grid(True); plt.legend(); plt.xlabel('x, m'); plt.ylabel('y, m')
    plt.title('Real encoder replay in fliftbot_sim')
    plt.savefig(out/'encoder_replay_trajectories.png', dpi=180, bbox_inches='tight'); plt.close()
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()
