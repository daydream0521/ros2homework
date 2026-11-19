#!/usr/bin/env python3
"""Send experiment inputs and log actual mission results; never publish sensor data."""
import argparse
import math
import time

from nav_msgs.msg import Odometry
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('mission')
    parser.add_argument('--single', action='store_true')
    parser.add_argument('--scenario', choices=['crossing', 'blocking'])
    parser.add_argument('--timeout', type=float, default=240.)
    parser.add_argument('--early-cancel', action='store_true')
    parser.add_argument('--urgent', choices=['ward_a', 'ward_b'])
    parser.add_argument('--cancel-urgent', action='store_true')
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node('hospital_v2_trial')
    task = node.create_publisher(String, '/mission/' + ('target' if args.single else 'task'), 10)
    scenario = node.create_publisher(String, '/scenario/control', 10)
    urgent = node.create_publisher(String, '/mission/task', 10)
    control = node.create_publisher(String, '/mission/control', 10)
    nav = ActionClient(node, NavigateToPose, '/navigate_to_pose')
    clock = node.get_clock()
    node.set_parameters([rclpy.parameter.Parameter('use_sim_time', value=True)])
    statuses, odom = [], None
    begin = clock.now()
    sent = False
    triggered = False
    cancelled = False
    preempted = False

    def elapsed():
        return (clock.now() - begin).nanoseconds / 1e9

    def status(msg):
        statuses.append(msg.data)
        print(f'{elapsed():.2f} {msg.data}', flush=True)

    def pose(msg):
        nonlocal odom
        odom = msg

    node.create_subscription(String, '/mission/status', status, 10)
    node.create_subscription(Odometry, '/odom', pose, qos_profile_sensor_data)
    try:
        deadline = time.monotonic() + args.timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.1)
            if not sent:
                if not (clock.now().nanoseconds > 0 and odom and nav.server_is_ready() and
                        task.get_subscription_count()):
                    continue
                if args.scenario and not scenario.get_subscription_count():
                    continue
                task.publish(String(data=args.mission))
                begin = clock.now()
                sent = True
                print(f'0.00 INPUT {args.mission}', flush=True)
            if (args.scenario and not triggered and odom and
                    odom.pose.pose.position.x >= -4.06 and math.hypot(
                        odom.twist.twist.linear.x, odom.twist.twist.linear.y) >= .10):
                scenario.publish(String(data='start ' + args.scenario))
                triggered = True
                print(f'{elapsed():.2f} INPUT start {args.scenario}', flush=True)
            if args.urgent and not preempted and 'ACTIVE patrol stage=2/3 area=ward_b' in statuses:
                urgent.publish(String(data='urgent ' + args.urgent))
                preempted = True
                print(f'{elapsed():.2f} INPUT urgent {args.urgent}', flush=True)
            if not cancelled and ((args.early_cancel and elapsed() >= 5.) or
                    (args.cancel_urgent and any(s.startswith('ACTIVE urgent ') for s in statuses))):
                control.publish(String(data='cancel'))
                cancelled = True
                print(f'{elapsed():.2f} INPUT cancel', flush=True)
            terminal = next((s for s in statuses if s.endswith(' ' + args.mission) and
                             s.split(' ', 1)[0] in {'SUCCEEDED', 'ABORTED', 'CANCELED', 'CANCELED_SUSPENDED',
                                                    'FAILED_STOP_UNCONFIRMED', 'FAILED_HANDOFF_TIMEOUT',
                                                    'BLOCKED', 'REJECTED_BY_NAV2',
                                                    'REJECTED_NAV_UNAVAILABLE'}), None)
            if terminal:
                return 0
        print('TRIAL_TIMEOUT', flush=True)
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
