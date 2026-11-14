"""Run named missions and record Nav2 status and odometry near the corridor cart."""
import argparse
import csv
import math
import time

import rclpy
from nav_msgs.msg import Odometry, Path
from std_msgs.msg import String


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('target')
    parser.add_argument('--log', required=True)
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node('hospital_mission_check')
    events = []
    poses = []
    plans = []
    pub = node.create_publisher(String, '/mission/target', 10)
    node.create_subscription(String, '/mission/status', lambda msg: events.append(msg.data), 10)
    node.create_subscription(
        Odometry, '/odom',
        lambda msg: poses.append((msg.pose.pose.position.x, msg.pose.pose.position.y)), 10)
    node.create_subscription(Path, '/plan', lambda msg: plans.append(len(msg.poses)), 10)
    final = None
    try:
        deadline = time.monotonic()+20
        while not pub.get_subscription_count() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.2)
        if not pub.get_subscription_count():
            raise RuntimeError('mission_manager subscription not found')
        pub.publish(String(data=args.target))
        deadline = time.monotonic()+155
        seen = 0
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.2)
            for event in events[seen:]:
                print(event, flush=True)
                state, _, target = event.partition(' ')
                if target == args.target and state not in ('SENT', 'ACTIVE'):
                    final = state
            seen = len(events)
            if final:
                break
        print(f'final={final}; poses={len(poses)}; plans={len(plans)}; last={poses[-1:]};', flush=True)
        if poses:
            # Euclidean clearance from the robot center to the cart rectangle.
            clearance = min(math.hypot(max(abs(x)-.325, 0), max(abs(y)-.31, 0)) for x,y in poses)
            print(f'min_center_to_cart_m={clearance:.3f}', flush=True)
    finally:
        with open(args.log, 'w', newline='') as stream:
            writer = csv.writer(stream)
            writer.writerow(['odom_x', 'odom_y'])
            writer.writerows(poses)
        node.destroy_node()
        rclpy.try_shutdown()
    expected = 'REJECTED_UNKNOWN' if args.target == 'unknown_location' else 'SUCCEEDED'
    return 0 if final == expected else 1


if __name__ == '__main__':
    raise SystemExit(main())
