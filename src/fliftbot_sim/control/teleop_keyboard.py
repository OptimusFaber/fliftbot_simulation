"""Stateful keyboard teleop for the real tricycle drive interface."""
import sys
import threading

import geometry_msgs.msg
import rclpy
from std_msgs.msg import Float64

if sys.platform == 'win32':
    import msvcrt
else:
    import termios
    import tty

HELP = """
Управление / Controls (US keyboard):
   u    i    o
   j    k    l
   w    ,    s

i / ,  — начать движение вилами вперёд / назад
u / o  — стоя установить угол колеса +90° / -90°
j / l  — стоя установить угол колеса +45° / -45°
↑ / ↓  — увеличить / уменьшить модуль скорости на 10%
← / →  — увеличить / уменьшить угол колеса на 1°
k      — остановить движение, сохранив угол колеса
r      — остановить движение и сбросить угол
f      — сбросить угол, сохранив движение
w / s  — поднять / опустить вилы на один шаг
   t      — переключить вилы между нижним и верхним положением (6 см)
Ctrl+C — выход

Команда запоминается: удерживать клавишу не нужно.
"""

def _get_key(settings):
    if sys.platform == 'win32':
        key = msvcrt.getwch()
        if key in ('\x00', '\xe0'):
            return {
                'H': 'UP', 'P': 'DOWN', 'K': 'LEFT', 'M': 'RIGHT',
            }.get(msvcrt.getwch(), '')
        return key
    tty.setraw(sys.stdin.fileno())
    try:
        key = sys.stdin.read(1)
        if key == '\x1b':
            sequence = sys.stdin.read(2)
            return {
                '[A': 'UP', '[B': 'DOWN', '[D': 'LEFT', '[C': 'RIGHT',
            }.get(sequence, '')
        return key
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)


def _save_tty():
    if sys.platform == 'win32':
        return None
    return termios.tcgetattr(sys.stdin)


def _restore_tty(settings):
    if sys.platform == 'win32':
        return
    termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)


def main():
    settings = _save_tty()
    rclpy.init()
    node = rclpy.create_node('teleop_keyboard')

    speed = float(node.declare_parameter('speed', 0.5).value)
    turn = float(node.declare_parameter('turn', 1.5707963267948966).value)
    steering_step = float(
        node.declare_parameter('steering_step_deg', 1.0).value
    ) * 3.141592653589793 / 180.0
    fork_step = float(node.declare_parameter('fork_step_m', 0.01).value)
    fork_min = float(node.declare_parameter('fork_min_m', 0.0).value)
    fork_max = float(node.declare_parameter('fork_max_m', 0.06).value)
    topic = node.declare_parameter('cmd_vel_topic', '/cmd_vel').value
    fork_topic = node.declare_parameter(
        'fork_command_topic', '/flifltbot/fork_height/command').value
    fork_state_topic = node.declare_parameter(
        'fork_state_topic', '/flifltbot/fork_height/state').value

    pub = node.create_publisher(geometry_msgs.msg.Twist, topic, 10)
    fork_pub = node.create_publisher(Float64, fork_topic, 10)
    state_lock = threading.Lock()
    # None prevents teleop startup from unexpectedly lowering already raised
    # forks before their current state has been received.
    state = {'drive': 0.0, 'steering': 0.0, 'fork_height': None}

    def on_fork_state(msg):
        with state_lock:
            if state['fork_height'] is None:
                state['fork_height'] = max(
                    fork_min, min(fork_max, float(msg.data)))

    node.create_subscription(Float64, fork_state_topic, on_fork_state, 10)

    def publish_state():
        with state_lock:
            drive = state['drive']
            steering = state['steering']
            fork_height = state['fork_height']
        twist = geometry_msgs.msg.Twist()
        twist.linear.x = drive
        twist.angular.z = steering
        pub.publish(twist)
        if fork_height is not None:
            fork_msg = Float64()
            fork_msg.data = fork_height
            fork_pub.publish(fork_msg)

    # Keep publishing the selected state so the drive watchdog does not make
    # the operator hold a key continuously.
    timer = node.create_timer(0.05, publish_state)
    # Create every callback entity before spinning. This guarantees the
    # executor sees the heartbeat timer immediately instead of waiting for
    # unrelated ROS traffic to wake its wait set.
    spinner = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spinner.start()

    try:
        print(HELP)
        print(f'wheel speed {speed:.3f} m/s, steering max {turn:.3f} rad → {topic}')
        while True:
            key = _get_key(settings)
            if len(key) == 1:
                key = key.lower()
            with state_lock:
                if key == 'i':
                    state['drive'] = speed
                elif key in (',', '<'):
                    state['drive'] = -speed
                elif key == 'LEFT':
                    state['steering'] = min(
                        turn, state['steering'] + steering_step)
                elif key == 'RIGHT':
                    state['steering'] = max(
                        -turn, state['steering'] - steering_step)
                elif key == 'u':
                    state['drive'], state['steering'] = 0.0, turn
                elif key == 'o':
                    state['drive'], state['steering'] = 0.0, -turn
                elif key == 'j':
                    state['drive'], state['steering'] = 0.0, 0.5 * turn
                elif key == 'l':
                    state['drive'], state['steering'] = 0.0, -0.5 * turn
                elif key == 'k':
                    state['drive'] = 0.0
                elif key == 'r':
                    state['drive'], state['steering'] = 0.0, 0.0
                elif key == 'f':
                    state['steering'] = 0.0
                elif key == 'UP':
                    speed *= 1.1
                    if state['drive'] != 0.0:
                        state['drive'] = (1.0 if state['drive'] > 0.0 else -1.0) * speed
                elif key == 'DOWN':
                    speed *= 0.9
                    if state['drive'] != 0.0:
                        state['drive'] = (1.0 if state['drive'] > 0.0 else -1.0) * speed
                elif key == 'w':
                    current = (fork_min if state['fork_height'] is None
                               else state['fork_height'])
                    state['fork_height'] = min(
                        fork_max, current + fork_step)
                elif key == 's':
                    current = (fork_min if state['fork_height'] is None
                               else state['fork_height'])
                    state['fork_height'] = max(
                        fork_min, current - fork_step)
                elif key == 't':
                    current = (fork_min if state['fork_height'] is None
                               else state['fork_height'])
                    state['fork_height'] = (
                        fork_max if current < 0.5 * fork_max else fork_min)
                elif key == '\x03':
                    break
                else:
                    continue
                print(
                    f"drive={state['drive']:+.3f} m/s, "
                    f"steering={state['steering'] * 180.0 / 3.141592653589793:+.1f}°, "
                    f"fork={state['fork_height'] if state['fork_height'] is not None else float('nan'):.3f} m")
    finally:
        timer.cancel()
        twist = geometry_msgs.msg.Twist()
        pub.publish(twist)
        rclpy.try_shutdown()
        spinner.join(timeout=1.0)
        _restore_tty(settings)


if __name__ == '__main__':
    main()
