#!/usr/bin/env python3
"""Run and supervise Gazebo and ROS bridges as one simulation pipeline."""
import argparse
from datetime import datetime
import fcntl
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[2]
from check_runtime import wait_for_topics


def transport_topics():
    try:
        result = subprocess.run(['ign', 'topic', '-l'], capture_output=True,
                                text=True, timeout=3, check=False)
        return set(result.stdout.splitlines())
    except subprocess.TimeoutExpired:
        return set()


def stop_processes(processes):
    # Each child has its own process group; never signal unrelated Gazebo/ROS jobs.
    for sig, timeout in [(signal.SIGINT, 10), (signal.SIGTERM, 5), (signal.SIGKILL, 2)]:
        for _, process in reversed(processes):
            try:
                if sig == signal.SIGINT:
                    # ros2 launch and ign forward this signal to their children.
                    # Signalling the group as well would interrupt nodes twice.
                    if process.poll() is None:
                        process.send_signal(sig)
                else:
                    os.killpg(process.pid, sig)
            except ProcessLookupError:
                pass
        deadline = time.monotonic() + timeout
        for _, process in reversed(processes):
            try:
                process.wait(timeout=max(0.01, deadline - time.monotonic()))
            except subprocess.TimeoutExpired:
                pass
        if all(process.poll() is not None for _, process in processes):
            break


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('map', nargs='?', default='warehouse',
                        choices=['warehouse', 'room', 'real_room', 'bs', 'bs_new', 'bs_v21', 'bs_legacy', 'bs_new_workcell', 'test_polygon',
                                 'tver_agro'])
    parser.add_argument('lidar', nargs='?', default='rplidar_old',
                        choices=['none', 'dephan_stick', 'rplidar', 'rplidar_old', 'rplidar_box', 'pandar',
                                 '2d', 'dephan', 'no_top'])
    parser.add_argument('--lidar-rate', type=int, default=10, choices=[10, 20, 25])
    parser.add_argument('--odom-rate', type=int, default=20, choices=[10, 20])
    parser.add_argument('--headless', action='store_true')
    parser.add_argument('--ready-timeout', type=float, default=90.0)
    parser.add_argument('--duration', type=float, default=0.0,
                        help='Wall seconds after readiness; 0 waits for Ctrl+C')
    args = parser.parse_args()
    args.lidar = {'2d': 'rplidar_old', 'rplidar': 'rplidar_box', 'dephan': 'dephan_stick',
                  'no_top': 'none'}.get(args.lidar, args.lidar)
    if args.lidar_rate == 25 and args.lidar != 'dephan_stick':
        parser.error('25 Hz is supported only for dephan_stick')
    if args.duration < 0 or args.ready_timeout <= 0:
        parser.error('duration must be >= 0; ready-timeout must be > 0')
    data_root = Path(os.environ.get('ROS_DATA_ROOT', ROOT.parent / 'ros-data')).resolve()
    runtime = data_root / '.runtime'
    runtime.mkdir(parents=True, exist_ok=True)
    lock = (runtime / 'simulation.lock').open('w')
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        parser.exit(2, 'A simulation pipeline is already running for this data root.\n')
    odom_topic = '/model/flifltbot/odometry'
    if odom_topic in transport_topics():
        parser.exit(2, 'Gazebo already publishes Fliftbot in this IGN_PARTITION. Stop it first.\n')
    log_dir = runtime / ('simulation_' + datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
    log_dir.mkdir()
    print(f'Simulation: {args.map} / {args.lidar}; logs: {log_dir}', flush=True)
    env = dict(os.environ, SIM_LIDAR=args.lidar, ODOM_RATE=str(args.odom_rate))
    processes, handles = [], []

    def start(name, command):
        log = (log_dir / f'{name}.log').open('w')
        handles.append(log)
        process = subprocess.Popen(command, env=env, stdout=log, stderr=subprocess.STDOUT,
                                   start_new_session=True)
        processes.append((name, process))
        return process

    def interrupted(_signum, _frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, interrupted)
    try:
        command = [str(ROOT / 'scripts/simulator/gazebo.sh'), args.map, args.lidar,
                   '--lidar-rate', str(args.lidar_rate), '--odom-rate', str(args.odom_rate)]
        if args.headless:
            command.append('--headless')
        gazebo = start('gazebo', command)
        deadline = time.monotonic() + args.ready_timeout
        while odom_topic not in transport_topics():
            if gazebo.poll() is not None:
                raise RuntimeError(f'Gazebo exited with status {gazebo.returncode}')
            if time.monotonic() >= deadline:
                raise RuntimeError('Gazebo did not advertise robot odometry before timeout')
            time.sleep(0.3)
        start('bridges', [str(ROOT / 'scripts/simulator/bridges.sh')])
        wait_for_topics(args.ready_timeout, processes, upper_profile=args.lidar)
        print('Simulation ready. Use sim.sh teleop / record in another terminal. Ctrl+C stops it.',
              flush=True)
        deadline = time.monotonic() + args.duration if args.duration else None
        while deadline is None or time.monotonic() < deadline:
            for name, process in processes:
                if process.poll() is not None:
                    raise RuntimeError(f'{name} exited with status {process.returncode}')
            time.sleep(0.2)
        return 0
    except KeyboardInterrupt:
        return 0
    except RuntimeError as exc:
        print(f'ERROR: {exc}. See {log_dir}', file=sys.stderr)
        return 1
    finally:
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        stop_processes(processes)
        for handle in handles:
            handle.close()
        lock.close()


if __name__ == '__main__':
    raise SystemExit(main())
