#!/usr/bin/env python3
"""Move the collision-bearing Gazebo model along configured corridors."""
import math

import rclpy
from gazebo_msgs.srv import SetEntityState
from rclpy.node import Node
from std_msgs.msg import String


class Pedestrian(Node):
    def __init__(self):
        super().__init__('hospital_pedestrian')
        self.speed = self.declare_parameter('speed', .30).value
        self.delay = self.declare_parameter('start_delay', 0.).value
        self.routes = {name: self.declare_parameter(name, [0., 0., 0., 0.]).value
                       for name in self.declare_parameter('routes', ['crossing', 'blocking']).value}
        self.selected = 'crossing'
        self.route = self.routes[self.selected]
        self.position = tuple(self.route[:2])
        self.elapsed = 0.
        self.last_time = self.get_clock().now()
        self.running = False
        self.dirty = True
        self.pending = None
        self.client = self.create_client(SetEntityState, '/gazebo/set_entity_state')
        self.status = self.create_publisher(String, '/scenario/status', 10)
        self.create_subscription(String, '/scenario/control', self.control, 10)
        if self.declare_parameter('wheelchair', False).value:
            self.create_subscription(String, '/scenario/obstacle', self.move_wheelchair, 10)
        self.create_timer(.05, self.update)

    def move_wheelchair(self, msg):
        if msg.data not in ('block', 'park') or not self.client.service_is_ready():
            return
        req = SetEntityState.Request()
        req.state.name = 'hospital_wheelchair'
        req.state.pose.position.x, req.state.pose.position.y = (
            (-2.35, -.12) if msg.data == 'block' else (-5.43, -2.17))
        req.state.pose.orientation.w = 1.
        future = self.client.call_async(req)
        future.add_done_callback(
            lambda result: self.report('wheelchair ' + (
                msg.data if result.result().success else 'failed')))

    def report(self, state):
        self.status.publish(String(data=state))
        self.get_logger().info(state)

    def control(self, msg):
        command = msg.data.split()
        if len(command) == 2 and command[0] == 'start' and command[1] in self.routes:
            self.selected = command[1]
            self.route = self.routes[self.selected]
            self.elapsed, self.running, self.dirty = 0., True, True
        elif command == ['pause']:
            self.running = False
        elif command == ['resume']:
            self.running = True
        elif command == ['release']:
            self.route = (*self.position, *self.routes['crossing'][2:])
            self.elapsed, self.running, self.dirty = self.delay, True, True
        elif command == ['reset']:
            self.route = self.routes[self.selected]
            self.elapsed, self.running, self.dirty = 0., False, True
        else:
            self.report('UNKNOWN ' + msg.data)
            return
        self.last_time = self.get_clock().now()
        self.report(msg.data)

    def update(self):
        now = self.get_clock().now()
        if self.pending is not None:
            if not self.pending.done():
                return
            if not self.pending.result().success:
                self.get_logger().warn('Gazebo rejected pedestrian state', throttle_duration_sec=2.)
                self.dirty = True
            self.pending = None
        if not (self.running or self.dirty) or not self.client.service_is_ready():
            self.last_time = now
            return
        if self.running:
            self.elapsed += max(0., (now - self.last_time).nanoseconds / 1e9)
        self.last_time = now
        x0, y0, x1, y1 = self.route
        duration = math.hypot(x1-x0, y1-y0) / self.speed
        fraction = min(1., max(0., (self.elapsed - self.delay) / duration)) if duration else 1.
        req = SetEntityState.Request()
        req.state.name = 'hospital_pedestrian'
        self.position = (x0 + fraction * (x1-x0), y0 + fraction * (y1-y0))
        req.state.pose.position.x, req.state.pose.position.y = self.position
        req.state.pose.orientation.z = 1.
        self.pending = self.client.call_async(req)
        self.dirty = False
        if fraction == 1.:
            self.running = False
            self.report('AT_END')


def main():
    rclpy.init()
    node = Pedestrian()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
