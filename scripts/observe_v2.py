#!/usr/bin/env python3
"""Record real Gazebo/ROS evidence. Ground truth is used only by this observer."""
import argparse
import json
import math
from pathlib import Path

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav2_msgs.msg import SpeedLimit
from gazebo_msgs.msg import ModelStates
from nav_msgs.msg import OccupancyGrid, Odometry, Path as NavPath
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Image, LaserScan
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage


def yaw(pose):
    q = pose.orientation
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


class Observer(Node):
    def __init__(self, output, metrics_only):
        super().__init__('hospital_v2_observer')
        self.output = output
        self.metrics_only = metrics_only
        output.mkdir(parents=True, exist_ok=True)
        self.log = (output / 'events.jsonl').open('w', buffering=1)
        self.models = self.odom = self.scan = self.cost = self.frame = None
        self.phase = self.traffic = self.scenario = ''
        self.video = None
        self.tf = {}
        self.camera_at = None
        self.image_events = {}
        self.create_subscription(ModelStates, '/gazebo/model_states', self.models_cb, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self.odom_cb, qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan', self.scan_cb, qos_profile_sensor_data)
        self.create_subscription(OccupancyGrid, '/local_costmap/costmap', self.cost_cb, 10)
        self.create_subscription(NavPath, '/plan', self.plan_cb, 10)
        if not metrics_only:
            self.create_subscription(Image, '/vision/image', self.vision_cb, qos_profile_sensor_data)
        self.create_subscription(TFMessage, '/tf', self.tf_cb, qos_profile_sensor_data)
        self.create_subscription(String, '/mission/status', self.mission_cb, 10)
        self.create_subscription(String, '/scenario/status', self.scenario_cb, 10)
        self.create_subscription(String, '/vision/detections', self.detections_cb, 10)
        sticky = QoSProfile(depth=20, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for topic, kind in (('/traffic/decision','decision'),('/traffic/memory','memory'),
                            ('/patrol/anomaly','anomaly'),('/facility/door/status','door'),
                            ('/facility/cargo/status','cargo')):
            self.create_subscription(String, topic, lambda msg, k=kind: self.write(k, status=msg.data), sticky)
        self.record_speed = (output / 'yield.env').exists()
        if self.record_speed:
            for name in ('cmd_vel_nav', 'cmd_vel'):
                self.create_subscription(Twist, '/' + name, lambda m, k=name:
                                         self.write(k, v=m.linear.x, w=m.angular.z), qos_profile_sensor_data)
            self.create_subscription(SpeedLimit, '/speed_limit', lambda m:
                                     self.write('limit', value=m.speed_limit,
                                                image=m.header.stamp.sec+m.header.stamp.nanosec/1e9), 10)
        self.create_timer(.2, self.sample)

    def write(self, kind, **data):
        t = self.get_clock().now().nanoseconds / 1e9
        self.log.write(json.dumps(dict(t=t, kind=kind, **data), allow_nan=False) + '\n')

    def models_cb(self, msg):
        self.models = dict(zip(msg.name, msg.pose))

    def odom_cb(self, msg):
        self.odom = msg.twist.twist
        if self.record_speed:
            self.write('odom', stamp=msg.header.stamp.sec+msg.header.stamp.nanosec/1e9,
                       v=self.odom.linear.x, w=self.odom.angular.z)

    def scan_cb(self, msg):
        self.scan = msg

    def cost_cb(self, msg):
        self.cost = msg

    def tf_cb(self, msg):
        for tf in msg.transforms:
            if tf.child_frame_id in ('odom', 'base_footprint'):
                self.tf[tf.child_frame_id] = tf.header.stamp.sec + tf.header.stamp.nanosec / 1e9

    def plan_cb(self, msg):
        self.write('plan', points=[[round(p.pose.position.x, 3), round(p.pose.position.y, 3)]
                                   for p in msg.poses])

    def mission_cb(self, msg):
        self.phase = msg.data
        self.write('mission', status=msg.data)
        if not self.metrics_only:
            self.image_events[msg.data.split()[0]] = msg.data

    def scenario_cb(self, msg):
        self.scenario = msg.data
        self.write('scenario', status=msg.data)

    def detections_cb(self, msg):
        data = json.loads(msg.data)
        if not self.metrics_only and self.traffic != data['traffic']:
            self.image_events['TRAFFIC_' + data['traffic']] = 'TRAFFIC ' + data['traffic']
        self.traffic = data['traffic']
        self.write('vision', **(dict(image=data['stamp'], **data.get('yield_info', {}))
                               if self.record_speed else {}), detections=data['detections'], distance=data['front_scan_m'], traffic=self.traffic)

    def vision_cb(self, msg):
        self.camera_at = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
        a = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width*3]
        self.frame = a.reshape(msg.height, msg.width, 3).copy()

    def sample(self):
        models = self.models or {}
        robot = models.get('waffle_pi')
        person = models.get('hospital_pedestrian')
        if robot and self.odom:
            values = dict(robot=[robot.position.x, robot.position.y, yaw(robot)],
                          speed=self.odom.linear.x, turn=self.odom.angular.z)
            if person:
                p = person.position
                dx, dy = p.x-robot.position.x, p.y-robot.position.y
                values.update(person=[p.x, p.y], center_distance=math.hypot(dx, dy))
                if self.scan:
                    bearing = (math.atan2(dy, dx)-yaw(robot)+math.pi) % (2*math.pi)-math.pi
                    scan = self.scan
                    ranges = [d for i,d in enumerate(scan.ranges)
                              if math.isfinite(d) and abs((scan.angle_min+i*scan.angle_increment-bearing+
                                                          math.pi) % (2*math.pi)-math.pi) < .04]
                    values['scan_in_person_bearing'] = min(ranges, default=None)
                if self.cost:
                    c = self.cost
                    o = c.info.origin.position
                    x, y = int((p.x-o.x)/c.info.resolution), int((p.y-o.y)/c.info.resolution)
                    values['local_cost_near_person'] = max(
                        (c.data[j*c.info.width+i] for j in range(y-2,y+3) for i in range(x-2,x+3)
                         if 0 <= i < c.info.width and 0 <= j < c.info.height), default=None)
            for model_name, field in [('hospital_sliding_door', 'door_z'),
                                      ('hospital_medicine', 'cargo_pose')]:
                obj = models.get(model_name)
                if obj is not None:
                    q = obj.position
                    values[field] = q.z if field == 'door_z' else [q.x, q.y, q.z]
            if self.scan:
                values['scan_stamp'] = self.scan.header.stamp.sec + self.scan.header.stamp.nanosec / 1e9
            values.update(tf=self.tf, vision_image_stamp=self.camera_at)
            self.write('sample', **values)
        if self.frame is None:
            return
        frame = cv2.resize(self.frame, (640, 480))
        cv2.rectangle(frame, (0, 426), (640, 480), (25, 25, 25), -1)
        cv2.putText(frame, self.phase[:82], (8, 449), cv2.FONT_HERSHEY_SIMPLEX, .48, (255,255,255), 1)
        speed = self.odom.linear.x if self.odom else 0.
        cv2.putText(frame, f'{self.scenario}  {self.traffic}  odom {speed:+.3f} m/s',
                    (8, 472), cv2.FONT_HERSHEY_SIMPLEX, .49, (200,240,255), 1)
        if self.video is None:
            self.video = cv2.VideoWriter(str(self.output / 'camera.avi'),
                                        cv2.VideoWriter_fourcc(*'MJPG'), 5., (640, 480))
        self.video.write(frame)
        for name, event in self.image_events.items():
            path = self.output / f'{name}.png'
            if not path.exists():
                snapshot = frame.copy()
                cv2.rectangle(snapshot, (0, 427), (640, 452), (25, 25, 25), -1)
                cv2.putText(snapshot, event[:94], (8, 449), cv2.FONT_HERSHEY_SIMPLEX,
                            .45, (255,255,255), 1)
                cv2.imwrite(str(path), snapshot)
        self.image_events.clear()

    def close(self):
        if self.video:
            self.video.release()
        self.log.close()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('output', type=Path)
    parser.add_argument('--metrics-only', action='store_true')
    args = parser.parse_args()
    rclpy.init()
    node = Observer(args.output, args.metrics_only)
    node.set_parameters([rclpy.parameter.Parameter('use_sim_time', value=True)])
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
