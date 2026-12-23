#!/usr/bin/env python3
"""Send experiment inputs and log actual mission results; never publish sensor data."""
import argparse
import math
import time

from nav_msgs.msg import Odometry
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from std_msgs.msg import String


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('mission')
    parser.add_argument('--single', action='store_true')
    parser.add_argument('--next-target', action='append', default=[])
    parser.add_argument('--release-after-leg', type=int)
    parser.add_argument('--scenario', choices=['crossing', 'blocking', 'head_on'])
    parser.add_argument('--trigger-x', type=float, default=-4.06)
    parser.add_argument('--scenario-when-active')
    parser.add_argument('--release-after-stop', action='store_true')
    parser.add_argument('--release-at-east', action='store_true')
    parser.add_argument('--release-on-bypass', action='store_true')
    parser.add_argument('--await-recheck', action='store_true')
    parser.add_argument('--wait-for-traffic', action='store_true')
    parser.add_argument('--timeout', type=float, default=240.)
    parser.add_argument('--early-cancel', action='store_true')
    parser.add_argument('--urgent', choices=['ward_a', 'ward_b'])
    parser.add_argument('--urgent-after-hold', action='store_true')
    parser.add_argument('--release-after-urgent', action='store_true')
    parser.add_argument('--cancel-urgent', action='store_true')
    parser.add_argument('--confirm', action='store_true')
    args = parser.parse_args()
    mission = args.mission
    remaining = list(args.next_target)
    leg = 1
    rclpy.init()
    node = rclpy.create_node('hospital_v2_trial')
    task = node.create_publisher(String, '/mission/' + ('target' if args.single else 'task'), 10)
    scenario = node.create_publisher(String, '/scenario/control', 10)
    urgent = node.create_publisher(String, '/mission/task', 10)
    confirm = node.create_publisher(String, '/mission/confirm', 10)
    control = node.create_publisher(String, '/mission/control', 10)
    nav = ActionClient(node, NavigateToPose, '/navigate_to_pose')
    clock = node.get_clock()
    node.set_parameters([rclpy.parameter.Parameter('use_sim_time', value=True)])
    statuses, odom = [], None
    active = None
    patrol_anomaly = False
    recheck_navigation_failed = False
    traffic = None
    begin = clock.now()
    sent = False
    triggered = False
    cancelled = False
    preempted = False
    release_at = None
    released = False
    next_ready = 0.
    confirmed = set()
    confirmation_due = {}

    def elapsed():
        return (clock.now() - begin).nanoseconds / 1e9

    def status(msg):
        nonlocal active
        if msg.data.startswith('ACTIVE '):
            active = msg.data[7:]
        statuses.append(msg.data)
        print(f'{elapsed():.2f} {msg.data}', flush=True)

    def pose(msg):
        nonlocal odom
        odom = msg

    def anomaly(msg):
        nonlocal patrol_anomaly, recheck_navigation_failed
        if msg.data.startswith('DETECTED '):
            patrol_anomaly = True
        if msg.data.startswith('INSUFFICIENT ') and ' navigation=' in msg.data:
            recheck_navigation_failed = True

    def passage(msg):
        nonlocal traffic
        traffic = msg.data

    sticky = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(String, '/mission/status', status, 10)
    node.create_subscription(String, '/patrol/anomaly', anomaly, sticky)
    if args.wait_for_traffic:
        node.create_subscription(String, '/vision/traffic', passage, sticky)
    node.create_subscription(Odometry, '/odom', pose, qos_profile_sensor_data)
    try:
        deadline = time.monotonic() + args.timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.1)
            if not sent:
                clock_s = clock.now().nanoseconds / 1e9
                if clock_s < next_ready:
                    continue
                if not (clock_s > 0 and odom and nav.server_is_ready() and
                        task.get_subscription_count()):
                    continue
                if args.scenario and not scenario.get_subscription_count():
                    continue
                if args.wait_for_traffic and traffic not in ('CLEAR', 'SLOW'):
                    continue
                task.publish(String(data=mission))
                begin = clock.now()
                sent = True
                print(f'0.00 INPUT {mission}', flush=True)
            if (args.scenario and not triggered and odom and
                    (args.scenario_when_active is None or active == args.scenario_when_active) and
                    odom.pose.pose.position.x >= args.trigger_x and math.hypot(
                        odom.twist.twist.linear.x, odom.twist.twist.linear.y) >= .10):
                scenario.publish(String(data='start ' + args.scenario))
                triggered = True
                print(f'{elapsed():.2f} INPUT start {args.scenario} sim={clock.now().nanoseconds / 1e9} '
                      f'x={odom.pose.pose.position.x} y={odom.pose.pose.position.y} '
                      f'v={odom.twist.twist.linear.x}', flush=True)
            if args.release_at_east and not released and any(
                    s.startswith('ARRIVED patrol ') and s.endswith('area=hall_east') for s in statuses):
                scenario.publish(String(data='release'))
                released = True
                print(f'{elapsed():.2f} INPUT release at east', flush=True)
            if args.release_on_bypass and not released and 'DETOUR_WAYPOINT north_west' in statuses:
                scenario.publish(String(data='release'))
                released = True
                print(f'{elapsed():.2f} INPUT release on bypass', flush=True)
            if args.release_after_stop and not released and elapsed() > 1.5:
                if release_at is None and any(s.startswith('PAUSED ') for s in statuses):
                    release_at = elapsed() + 1.5
                if release_at is not None and elapsed() >= release_at:
                    scenario.publish(String(data='release'))
                    triggered = released = True
                    print(f'{elapsed():.2f} INPUT release', flush=True)
            if (args.urgent and not preempted and 'ACTIVE patrol stage=2/3 area=ward_b' in statuses
                    and (not args.urgent_after_hold or (patrol_anomaly and any(
                        state.startswith('PAUSED patrol stage=2/3 ') for state in statuses)))):
                urgent.publish(String(data='urgent ' + args.urgent))
                preempted = True
                print(f'{elapsed():.2f} INPUT urgent {args.urgent}', flush=True)
            if (args.release_after_urgent and not released and args.urgent and
                    'SUCCEEDED urgent ' + args.urgent in statuses):
                scenario.publish(String(data='release'))
                released = True
                print(f'{elapsed():.2f} INPUT release after urgent delivery', flush=True)
            if not cancelled and ((args.early_cancel and elapsed() >= 5.) or
                    (args.cancel_urgent and any(s.startswith('ACTIVE urgent ') for s in statuses))):
                control.publish(String(data='cancel'))
                cancelled = True
                print(f'{elapsed():.2f} INPUT cancel', flush=True)
            if args.confirm and confirm.get_subscription_count():
                for state in statuses:
                    if state.startswith('AWAITING_CONFIRMATION '):
                        ticket = state.split('ticket=', 1)[1]
                        due = confirmation_due.setdefault(ticket, elapsed() + 2.)
                        if ticket not in confirmed and elapsed() >= due:
                            confirm.publish(String(data=ticket))
                            confirmed.add(ticket)
                            print(f'{elapsed():.2f} INPUT confirmation {ticket}', flush=True)
            terminal = next((s for s in statuses if s.endswith(' ' + mission) and
                             s.split(' ', 1)[0] in {'SUCCEEDED', 'ABORTED', 'CANCELED', 'CANCELED_SUSPENDED',
                                                    'FAILED_STOP_UNCONFIRMED', 'FAILED_HANDOFF_TIMEOUT',
                                                    'BLOCKED', 'NO_CANDIDATE_PATH', 'NO_ROUTE_INFORMATION', 'FAILED_DOOR_NOT_CROSSED', 'FAILED_DOOR_ROUTE', 'FAILED_DOOR', 'FAILED_DOOR_TIMEOUT', 'REJECTED_BY_NAV2',
                                                    'REJECTED_NAV_UNAVAILABLE'}), None)
            if terminal:
                if args.await_recheck and terminal == 'SUCCEEDED patrol' and patrol_anomaly:
                    if not (recheck_navigation_failed or 'RECHECK_SKIPPED patrol' in statuses or any(
                        x.startswith(('RECHECK_FINISHED ', 'RECHECK_INSUFFICIENT ')) for x in statuses
                    )):
                        continue
                if not remaining or not terminal.startswith('SUCCEEDED '):
                    return 0
                if args.release_after_leg == leg:
                    scenario.publish(String(data='release'))
                    print(f'{elapsed():.2f} INPUT release between legs', flush=True)
                    released = True
                    next_ready = clock.now().nanoseconds / 1e9 + 6.
                leg += 1
                mission = remaining.pop(0)
                statuses.clear()
                active = None
                sent = False
        print('TRIAL_TIMEOUT', flush=True)
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
