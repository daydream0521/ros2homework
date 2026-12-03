#!/usr/bin/env python3
"""Operate the physical Gazebo door and report sensor-confirmed passage."""
import math

import rclpy
from gazebo_msgs.msg import ModelStates
from gazebo_msgs.srv import SetEntityState
from nav2_msgs.srv import ClearEntireCostmap
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener


class Door(Node):
    def __init__(self):
        super().__init__('hospital_door')
        self.mode = self.declare_parameter('fault_mode', 'normal').value
        self.state = 'CLOSED'
        self.height = 0.
        self.models = self.pending = None
        self.tf = Buffer(node=self)
        self.listener = TransformListener(self.tf, self)
        self.model_at = self.now()
        self.open_at = self.clear_after = 0.
        self.clear_scans = 0
        self.client = self.create_client(SetEntityState, '/gazebo/set_entity_state')
        self.clear_maps = [self.create_client(ClearEntireCostmap, f'/{name}/clear_entirely_{name}')
                           for name in ('global_costmap', 'local_costmap')]
        self.map_updates = []
        self.refreshed = False
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status = self.create_publisher(String, '/facility/door/status', qos)
        self.create_subscription(String, '/facility/door/request', self.request, 10)
        self.create_subscription(String, '/scenario/door_mode', self.fault, 10)
        self.create_subscription(ModelStates, '/gazebo/model_states', self.receive_models, qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan', self.receive_scan, qos_profile_sensor_data)
        self.loaded = False
        self.applied_cargo = None
        self.cargo_pending = None
        self.create_subscription(String, '/mission/cargo', self.cargo, qos)
        self.cargo_visible = self.create_publisher(String, '/facility/cargo/status', qos)
        self.create_timer(.1, self.update)
        self.create_timer(.05, self.update_cargo)
        self.get_logger().info('Initial door mode: ' + self.mode)
        self.report('CLOSED')

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def report(self, state):
        self.state = state
        self.status.publish(String(data=state))
        self.get_logger().info(state)

    def fault(self, msg):
        if msg.data in ('normal', 'delayed', 'failed'):
            self.mode = msg.data
            self.get_logger().info('Door mode: ' + self.mode)

    def request(self, msg):
        if msg.data == 'open':
            if self.state in ('WAITING', 'OPENING'):
                return
            if self.state in ('OPEN', 'READY', 'CLOSING', 'CLOSE_DEFERRED'):
                self.clear_after = self.now()
                self.clear_scans = 0
                self.report('OPENING')
            elif self.mode == 'failed':
                self.report('FAILED')
            else:
                self.open_at = self.now() + (5. if self.mode == 'delayed' else 0.)
                self.report('WAITING')
        elif msg.data == 'close' and self.state in ('WAITING', 'OPENING', 'OPEN', 'READY'):
            self.report('CLOSE_DEFERRED')

    def receive_models(self, msg):
        self.models = dict(zip(msg.name, msg.pose))
        self.model_at = self.now()

    def receive_scan(self, msg):
        if self.state != 'OPEN':
            return
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
        if stamp <= self.clear_after or self.now() - stamp > .7:
            return
        try:
            tf = self.tf.lookup_transform('map', msg.header.frame_id, Time())
        except TransformException as error:
            self.get_logger().info(f'Door scan waiting for TF: {error}', throttle_duration_sec=2.)
            self.clear_scans = 0
            return
        tf_stamp = tf.header.stamp.sec + tf.header.stamp.nanosec / 1e9
        pose = tf.transform
        x, y = pose.translation.x, pose.translation.y
        if abs(tf_stamp - stamp) > .45 or not .70 < abs(x) < 1.90 or abs(y - 2.75) > .45:
            self.get_logger().info(f'Door scan wait: x={x:.2f} y={y:.2f} dt={tf_stamp-stamp:.2f}',
                                   throttle_duration_sec=2.)
            self.clear_scans = 0
            return
        q = pose.rotation
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        bearing = math.atan2(2.75 - y, -x) - yaw
        front = []
        for i, value in enumerate(msg.ranges):
            heading = msg.angle_min + i * msg.angle_increment - bearing
            if abs(math.atan2(math.sin(heading), math.cos(heading))) < .13:
                if not math.isnan(value) and value >= msg.range_min:
                    front.append(value)
        clear = len(front) >= 5 and min(front) > math.hypot(x, 2.75-y) + .25
        if not clear:
            self.get_logger().info(f'Door scan blocked: beams={len(front)} min_m={min(front, default=0.):.2f}',
                                   throttle_duration_sec=2.)
        self.clear_scans = self.clear_scans + 1 if clear else 0
        if self.clear_scans < 3:
            return
        if self.refreshed:
            self.report('READY')
        elif not self.map_updates and all(client.service_is_ready() for client in self.clear_maps):
            self.map_updates = [client.call_async(ClearEntireCostmap.Request())
                                for client in self.clear_maps]
            self.get_logger().info('Door scan clear; refreshing navigation costmaps')

    def cargo(self, msg):
        self.loaded = msg.data == 'LOADED'

    def update_cargo(self):
        if self.cargo_pending is not None:
            future, requested = self.cargo_pending
            if not future.done():
                return
            self.cargo_pending = None
            if future.result().success and self.applied_cargo != requested:
                self.applied_cargo = requested
                self.cargo_visible.publish(String(data='VISIBLE' if requested else 'HIDDEN'))
        if self.models is None or 'hospital_medicine' not in self.models or not self.client.service_is_ready():
            return
        if not self.loaded and self.applied_cargo is False:
            return
        req = SetEntityState.Request()
        req.state.name = 'hospital_medicine'
        req.state.pose.orientation.w = 1.
        if self.loaded:
            req.state.reference_frame = 'waffle_pi::base_link'
            req.state.pose.position.x = -.165
            req.state.pose.position.z = .375
        else:
            req.state.pose.position.z = -5.
        self.cargo_pending = self.client.call_async(req), self.loaded

    def occupied(self):
        if self.models is None or 'waffle_pi' not in self.models or self.now() - self.model_at > .7:
            return True
        # Simulator-side interlock; these poses are never fed to the robot planner.
        for name, pose in self.models.items():
            if name not in ('waffle_pi', 'hospital_pedestrian'):
                continue
            if abs(pose.position.x) < .6 and abs(pose.position.y - 2.75) < .85:
                return True
        return False

    def update(self):
        if self.map_updates and all(future.done() for future in self.map_updates):
            self.refreshed = all(future.result() is not None for future in self.map_updates)
            self.map_updates.clear()
            self.clear_scans = 0
        if self.pending is not None:
            future, height = self.pending
            if not future.done():
                return
            self.pending = None
            if not future.result().success:
                self.report('FAILED')
                return
            self.height = height
        if self.state == 'WAITING' and self.now() >= self.open_at:
            self.report('OPENING')
        if self.state == 'CLOSE_DEFERRED' and not self.occupied():
            self.report('CLOSING')
        if self.state == 'CLOSING' and self.occupied():
            self.report('OPENING')
        if self.state == 'OPENING' and self.height >= 1.12:
            self.refreshed = False
            self.clear_after = self.now()
            self.clear_scans = 0
            self.report('OPEN')
        if self.state == 'CLOSING' and self.height <= 0.:
            self.report('CLOSED')
        if self.state not in ('OPENING', 'CLOSING') or not self.client.service_is_ready():
            return
        height = min(1.12, self.height + .07) if self.state == 'OPENING' else max(0., self.height - .07)
        req = SetEntityState.Request()
        req.state.name = 'hospital_sliding_door'
        req.state.pose.position.y = 2.75
        req.state.pose.position.z = height
        req.state.pose.orientation.w = 1.
        self.pending = self.client.call_async(req), height


def main():
    rclpy.init()
    node = Door()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
