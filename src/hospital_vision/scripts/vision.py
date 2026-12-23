#!/usr/bin/env python3
"""YOLOX Nano on the Gazebo camera, with scan-corroborated traffic observations."""
import json
import math
import os
from pathlib import Path
import time

import cv2
import numpy as np
import onnxruntime as ort
import rclpy
from geometry_msgs.msg import PointStamped, PoseWithCovarianceStamped
from nav2_msgs.msg import SpeedLimit
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, LaserScan
from std_msgs.msg import String
from rclpy.time import Time
from rclpy.duration import Duration
from tf2_ros import Buffer, TransformListener, TransformException
from yield_track import SurfaceTrack

LABELS = (
    'person bicycle car motorcycle airplane bus train truck boat traffic_light fire_hydrant '
    'stop_sign parking_meter bench bird cat dog horse sheep cow elephant bear zebra giraffe '
    'backpack umbrella handbag tie suitcase frisbee skis snowboard sports_ball kite baseball_bat '
    'baseball_glove skateboard surfboard tennis_racket bottle wine_glass cup fork knife spoon '
    'bowl banana apple sandwich orange broccoli carrot hot_dog pizza donut cake chair couch '
    'potted_plant bed dining_table toilet tv laptop mouse remote keyboard cell_phone microwave '
    'oven toaster sink refrigerator book clock vase scissors teddy_bear hair_drier toothbrush'
).split()


def stamp(header):
    return header.stamp.sec + header.stamp.nanosec / 1e9


class Vision(Node):
    def __init__(self):
        super().__init__('hospital_vision')
        self.dynamic = self.declare_parameter('dynamic_passage', False).value
        self.predictive = self.declare_parameter(
            'predictive_yield', os.environ.get('PREDICTIVE_YIELD') == 'true').value
        self.capped_at = None
        if self.dynamic:
            self.tf = Buffer()
            self.listener = TransformListener(self.tf, self)
            self.track = SurfaceTrack()
        capture = self.declare_parameter('anomaly_capture', '').value
        self.anomaly_capture = Path(capture).expanduser() if capture else None
        self.anomaly_frames = []

        self.confidence = self.declare_parameter('confidence', .30).value
        self.person_confidence = self.declare_parameter('person_confidence', .22).value
        hz = self.declare_parameter('inference_hz', 4.0).value
        self.slow = self.declare_parameter('slow_distance', 1.8).value
        self.pause = self.declare_parameter('pause_distance', 1.12).value
        if self.dynamic:
            self.pause = self.declare_parameter('dynamic_pause_distance', 1.30).value
        self.clear_frames = self.declare_parameter('clear_frames', 4).value
        self.scan_age = self.declare_parameter('scan_max_age', .5).value
        model = Path(self.declare_parameter('model_path', '').value).expanduser()
        options = ort.SessionOptions()
        options.intra_op_num_threads = 1
        options.inter_op_num_threads = 1
        self.net = ort.InferenceSession(str(model), options, providers=['CPUExecutionProvider'])
        self.input = self.net.get_inputs()[0].name
        self.size = int(self.net.get_inputs()[0].shape[-1])
        grids, strides = [], []
        for stride in (8, 16, 32):
            axis = np.arange(self.size // stride)
            grids.append(np.stack(np.meshgrid(axis, axis), axis=-1).reshape(-1, 2))
            strides.extend([stride] * axis.size**2)
        self.grid = np.concatenate(grids)
        self.strides = np.asarray(strides).reshape(-1, 1)
        self.regions = {
            name: self.declare_parameter(name, [0., 0., 0., 0.]).value
            for name in self.declare_parameter('regions', ['corridor']).value
        }
        cv2.setNumThreads(1)
        self.image = self.scan = self.info = self.pose = None
        self.task_area = ''
        self.patrol = False
        self.patrol_suspended = False
        self.observations = {}
        self.last_observed = {}
        self.traffic = 'CLEAR'
        self.pending = self.traffic
        self.count = 0
        self.last_frame = None
        self.person_sector = None
        self.person_seen_at = -100.
        sticky = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.output = self.create_publisher(String, '/vision/detections', 10)
        self.annotated = self.create_publisher(Image, '/vision/image', 2)
        self.limit = self.create_publisher(SpeedLimit, '/speed_limit', 10)
        self.guard = self.create_publisher(String, '/vision/traffic', sticky)
        if self.dynamic:
            self.person_point = self.create_publisher(PointStamped, '/vision/person_point', 10)
        self.semantic = self.create_publisher(String, '/semantic/observations', 10)
        self.patrol_report = self.create_publisher(String, '/semantic/patrol_report', sticky)
        if self.anomaly_capture:
            self.anomaly_capture.mkdir(parents=True, exist_ok=True)
            self.anomaly_images = self.create_publisher(String, '/patrol/anomaly_evidence', 10)
            self.create_subscription(String, '/patrol/anomaly',
                                     lambda m: self.anomaly_frames.append(m.data), 10)

        self.create_subscription(Image, '/camera/image_raw', self.receive_image, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, '/camera/camera_info', self.receive_info, qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan', self.receive_scan, qos_profile_sensor_data)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.receive_pose, 10)
        self.create_subscription(String, '/mission/area', self.receive_area, sticky)
        self.create_subscription(String, '/mission/status', self.receive_status, 10)
        self.create_timer(1 / hz, self.infer)
        self.guard.publish(String(data=self.traffic))
        self.get_logger().info(f'Loaded {model}, CPU, input={self.size}, requested rate={hz} Hz')

    def receive_image(self, msg):
        self.image = msg

    def receive_info(self, msg):
        self.info = msg

    def receive_scan(self, msg):
        self.scan = msg

    def receive_pose(self, msg):
        self.pose = msg

    def receive_area(self, msg):
        self.task_area = msg.data

    def receive_status(self, msg):
        if msg.data == 'PATROL_STARTED patrol':
            self.patrol = True
            self.observations.clear()
        elif msg.data.startswith('TASK_SUSPENDED patrol '):
            self.patrol_suspended = True
        elif msg.data.startswith('TASK_RESTORED patrol '):
            self.patrol_suspended = False
        elif msg.data.startswith('PATROL_FINISHED '):
            self.patrol_suspended = False
            report = json.dumps({'result': msg.data.split(' ', 1)[1],
                                 'findings': list(self.observations.values())})
            self.patrol_report.publish(String(data=report))
            self.get_logger().info('PATROL_REPORT ' + report)
            self.patrol = False

    def region(self):
        if self.pose is None:
            return 'unknown'
        point = self.pose.pose.pose.position
        for name, (xmin, xmax, ymin, ymax) in self.regions.items():
            if xmin <= point.x <= xmax and ymin <= point.y <= ymax:
                return name
        return 'corridor'

    def boxes(self, image):
        h, w = image.shape[:2]
        scale = min(self.size / h, self.size / w)
        feed = np.full((self.size, self.size, 3), 114, np.uint8)
        resized = cv2.resize(image, (int(w * scale), int(h * scale)))
        feed[:resized.shape[0], :resized.shape[1]] = resized
        pred = self.net.run(None, {self.input: feed.transpose(2, 0, 1)[None].astype(np.float32)})[0][0]
        pred[:, :2] = (pred[:, :2] + self.grid) * self.strides
        pred[:, 2:4] = np.exp(pred[:, 2:4]) * self.strides
        scores = pred[:, 4:5] * pred[:, 5:]
        primary = np.argmax(scores, axis=1)
        out = []
        for category in np.unique(np.append(primary, 0)):
            threshold = self.person_confidence if category == 0 else self.confidence
            group = np.flatnonzero((scores[:, category] >= threshold) &
                                   ((primary == category) | (category == 0)))
            if not len(group):
                continue
            boxes = (pred[group, :4] / scale).copy()
            boxes[:, :2] -= boxes[:, 2:] / 2
            selected = cv2.dnn.NMSBoxes(boxes.tolist(), scores[group, category].tolist(), threshold, .45)
            for index in np.asarray(selected, dtype=int).reshape(-1):
                x, y, bw, bh = boxes[index]
                rect = [int(np.clip(v, 0, limit - 1)) for v, limit in
                        zip((x, y, x+bw, y+bh), (w,h,w,h))]
                out.append({'class': LABELS[int(category)], 'confidence': round(float(scores[group[index], category]), 4),
                            'bbox_xyxy': rect})
        return out

    def scan_return(self, low, high):
        scan = self.scan
        valid = sorted(value for index, value in enumerate(scan.ranges)
                       if math.isfinite(value) and scan.range_min <= value <= scan.range_max
                       and (low <= scan.angle_min + index*scan.angle_increment <= high
                            or low <= scan.angle_min + index*scan.angle_increment - 2*math.pi <= high))
        return valid[1] if len(valid) >= 3 else None

    def front_scan(self, detections, observed_at):
        # Camera and laser on Waffle Pi face along base_link +X. Camera x-image
        # increases rightward, opposite to positive LaserScan sweep angles.
        scan, info = self.scan, self.info
        if scan is None or info is None or not info.k[0]:
            return None
        if abs(observed_at - stamp(scan.header)) > self.scan_age:
            return None
        distance = []
        for item in detections:
            if item['class'] != 'person':
                continue
            left, _, right, _ = item['bbox_xyxy']
            center = (left + right) / 2
            half = (right - left) * .33
            low, high = sorted(-math.atan((px - info.k[2]) / info.k[0]) for px in (center-half, center+half))
            low, high = max(low, -.42), min(high, .42)
            value = self.scan_return(low, high)
            if value is not None:
                distance.append(value)
                if value == min(distance):
                    self.person_sector = (low, high)
        return min(distance, default=None)

    def sector_clear(self, observed_at):
        if (self.person_sector is None and not self.dynamic) or self.scan is None:
            return False
        if abs(observed_at - stamp(self.scan.header)) > self.scan_age:
            return False
        low, high = self.person_sector or (-.30, .30)
        if self.dynamic:
            low, high = min(low, -.27), max(high, .27)
        angles = self.scan.angle_min + np.arange(len(self.scan.ranges))*self.scan.angle_increment
        angles = (angles + np.pi) % (2*np.pi) - np.pi
        ranges = np.asarray(self.scan.ranges)[(low <= angles) & (angles <= high)]
        usable = ranges[(ranges >= self.scan.range_min) & ~np.isnan(ranges)]
        return len(usable) >= 3 and np.count_nonzero(usable <= self.pause + .18) < 2

    def update_traffic(self, distance, has_person):
        wanted = 'CLEAR'
        if distance is not None:
            if distance <= self.pause + (.18 if self.traffic == 'HOLD' else 0):
                wanted = 'HOLD'
            elif distance <= self.slow:
                wanted = 'SLOW'
        elif has_person and self.traffic != 'CLEAR':
            # Missing scan does not certify that an observed person moved away.
            return
        leaving_hold = wanted == 'CLEAR' or (self.dynamic and wanted == 'SLOW')
        if self.traffic == 'HOLD' and leaving_hold and not self.sector_clear(self.last_frame):
            self.count = 0
            return
        if wanted == self.pending:
            self.count += 1
        else:
            self.pending, self.count = wanted, 1
        if wanted != self.traffic and self.count >= (self.clear_frames if wanted == 'CLEAR' or self.traffic == 'HOLD' else 1):
            self.traffic = wanted
            self.guard.publish(String(data=wanted))
            self.get_logger().info(f'TRAFFIC {wanted} front_scan_m={distance}')

    def predict(self, distance, now):
        scan = self.scan
        t = stamp(scan.header)
        if distance is None:
            return dict(valid=False, risk=False, reason='no_match')
        if not (0 <= now-t <= self.scan_age and 0 <= now-self.last_frame <= self.scan_age):
            return dict(valid=False, risk=False, reason='stale')
        low, high = self.person_sector
        a = scan.angle_min + np.arange(len(scan.ranges))*scan.angle_increment
        a = (a + np.pi) % (2*np.pi) - np.pi
        beams = a[(low <= a) & (a <= high) & (np.abs(np.asarray(scan.ranges)-distance) <= .06)]
        if len(beams) < 3 or np.ptp(beams)*distance > .55:
            return dict(valid=False, risk=False, reason='ambiguous')
        when = Time.from_msg(scan.header.stamp)

        def base(at):
            p = self.tf.lookup_transform('odom', 'base_footprint', at).transform.translation
            return np.array([p.x, p.y])

        try:
            laser = self.tf.lookup_transform('odom', scan.header.frame_id, when).transform
            robot = base(when)
            velocity = (robot - base(when - Duration(seconds=.12))) / .12
        except TransformException:
            return dict(valid=False, risk=False, reason='tf_unavailable')
        q = laser.rotation
        angle = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)) + np.mean(beams)
        point = np.array([laser.translation.x + distance*math.cos(angle),
                          laser.translation.y + distance*math.sin(angle)])
        return self.track.observe(t, point, robot, velocity)

    def publish_limit(self, speed):
        self.limit.publish(SpeedLimit(header=self.image.header, percentage=False, speed_limit=speed))

    def infer(self):
        msg = self.image
        current = self.get_clock().now().nanoseconds / 1e9
        if self.dynamic and (msg is None or current - stamp(msg.header) > 2.5 or
                             self.scan is None or current - stamp(self.scan.header) > 2.5):
            self.pending, self.count = 'HOLD', 0
            if self.traffic != 'HOLD':
                self.traffic = 'HOLD'
                self.guard.publish(String(data='HOLD'))
                self.get_logger().warn('TRAFFIC HOLD: camera or scan stale')
            return
        if msg is None or stamp(msg.header) == self.last_frame or msg.encoding not in ('rgb8', 'bgr8'):
            if self.capped_at is not None and current-self.capped_at > self.scan_age:
                self.publish_limit(0. if self.traffic == 'CLEAR' else .09)
                self.capped_at = None
            if msg is not None and msg.encoding not in ('rgb8', 'bgr8'):
                self.get_logger().error(f'Unsupported camera encoding {msg.encoding}', throttle_duration_sec=5.)
            return
        self.last_frame = stamp(msg.header)
        frame = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
        frame = frame[:, :msg.width*3].reshape(msg.height, msg.width, 3)
        frame = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR) if msg.encoding == 'rgb8' else frame.copy()
        started = time.monotonic()
        detections = self.boxes(frame)
        distance = self.front_scan(detections, self.last_frame)
        tracked = distance
        sector = self.person_sector
        if self.dynamic and distance is not None:
            self.person_seen_at = self.last_frame
        elif (self.dynamic and sector and self.traffic != 'CLEAR' and
                (self.last_frame - self.person_seen_at <= 3. or self.traffic == 'HOLD') and
                abs(self.last_frame - stamp(self.scan.header)) <= self.scan_age):
            low, high = sector
            tracked = self.scan_return(max(-.42, low - .14), min(.42, high + .14))
        if self.dynamic and tracked is not None:
            bearing = sum(sector) / 2
            point = PointStamped(header=self.scan.header)
            point.point.x = tracked * math.cos(bearing)
            point.point.y = tracked * math.sin(bearing)
            self.person_point.publish(point)
        self.update_traffic(tracked, any(item['class'] == 'person' for item in detections))
        base = 0. if self.traffic == 'CLEAR' else .09
        speed = base
        decision = {}
        if self.dynamic:
            info = self.predict(distance, self.get_clock().now().nanoseconds / 1e9)
            extra = self.predictive and not base and info['risk']
            self.capped_at = stamp(self.scan.header) if extra else None
            if extra:
                speed = .09
            action = ('traffic' if base else 'predict' if extra else
                      'shadow' if info['risk'] else 'clear')
            decision['yield_info'] = dict(**info, scan=stamp(self.scan.header),
                                          enabled=self.predictive, tracked=tracked,
                                          base=base, limit=speed, action=action,
                                          published=self.get_clock().now().nanoseconds / 1e9)
        self.publish_limit(speed)
        region = self.region()
        data = {**decision, 'stamp': self.last_frame, 'frame_id': msg.header.frame_id,
                'region': region, 'task_area': self.task_area, 'detections': detections,
                'front_scan_m': distance, 'traffic': self.traffic,
                'inference_ms': round((time.monotonic() - started) * 1000, 2)}
        self.output.publish(String(data=json.dumps(data)))
        for item in detections:
            key = (region, item['class'])
            obs = {'stamp': self.last_frame, 'region': region, 'task_area': self.task_area, **item}
            if self.patrol and not self.patrol_suspended and (key not in self.observations or
                                item['confidence'] > self.observations[key]['confidence']):
                self.observations[key] = obs
            if self.last_frame - self.last_observed.get(key, -100) >= 2:
                self.semantic.publish(String(data=json.dumps(obs)))
                self.get_logger().info('OBSERVED ' + json.dumps(obs))
                self.last_observed[key] = self.last_frame
            x, y, xx, yy = item['bbox_xyxy']
            cv2.rectangle(frame, (x,y), (xx,yy), (40,230,40), 2)
            cv2.putText(frame, f"{item['class']} {item['confidence']:.2f}", (x, max(16,y-4)),
                        cv2.FONT_HERSHEY_SIMPLEX, .6, (40,230,40), 2)
        cv2.putText(frame, f'{self.traffic} | {region}', (12,25),
                    cv2.FONT_HERSHEY_SIMPLEX, .65, (60,220,255), 2)
        for event in self.anomaly_frames:
            name = '-'.join(event.split()[:2])
            path = self.anomaly_capture / f'{name}-{self.last_frame:.3f}.jpg'
            if cv2.imwrite(str(path), frame):
                self.anomaly_images.publish(String(data=json.dumps({
                    'event': event, 'camera_stamp': self.last_frame, 'image': str(path)})))
        self.anomaly_frames.clear()
        self.annotated.publish(Image(header=msg.header, width=msg.width, height=msg.height,
                                    encoding='bgr8', step=msg.width*3, data=frame.tobytes()))


def main():
    rclpy.init()
    node = Vision()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
