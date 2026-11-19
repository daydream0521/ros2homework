"""Drive the simulated robot through the hospital using odometry feedback."""
import argparse
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--north-link', action='store_true')
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node('hospital_explorer')
    pub = node.create_publisher(Twist, '/cmd_vel', 10)
    pose = None

    def receive(msg):
        nonlocal pose
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        pose = (p.x, p.y, math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)))

    node.create_subscription(Odometry, '/odom', receive, 10)
    try:
        deadline = time.monotonic()+30
        while pose is None and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
        if pose is None:
            raise RuntimeError('No odometry received')
        print('Initial odometry:', pose, flush=True)
        dx, dy = pose[0]+4.5, pose[1]
        route = [
            (-3.6, 0), (-3.6, 2.55), (-2.0, 2.55), (-3.6, 2.55),
            (-3.6, 0), (-3.6, -2.55), (-2.0, -2.55), (-3.6, -2.55),
            (-3.6, .86), (3.6, .86), (3.6, 2.55), (2.0, 2.55),
            (3.6, 2.55), (3.6, -2.55), (2.0, -2.55), (3.6, -2.55),
            (3.6, -.86), (-3.6, -.86), (-4.5, 0),
        ]
        if args.north_link:
            route[3:3] = [(2.0, 2.55), (-2.0, 2.55)]
        for x, y in route:
            deadline = time.monotonic()+100
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.04)
                ex, ey = x+dx-pose[0], y+dy-pose[1]
                distance = math.hypot(ex, ey)
                if distance < .10:
                    print(f'Reached ({x:.2f}, {y:.2f}); odom={pose}', flush=True)
                    break
                error = wrap(math.atan2(ey, ex)-pose[2])
                cmd = Twist()
                cmd.angular.z = max(-1.25, min(1.25, 2.8*error))
                if abs(error) < .28:
                    cmd.linear.x = min(.30, .9*distance)
                pub.publish(cmd)
            else:
                raise RuntimeError(f'Timed out at ({x}, {y}), odom={pose}')
    finally:
        for _ in range(5):
            pub.publish(Twist())
            time.sleep(.05)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
