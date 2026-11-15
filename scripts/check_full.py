"""Exercise the integrated system using real Gazebo camera and Nav2 messages."""
import argparse
import json
import math
import xml.etree.ElementTree as ET
from pathlib import Path
import time

import cv2
import numpy as np
import rclpy
from gazebo_msgs.srv import DeleteEntity, SpawnEntity
from nav_msgs.msg import Odometry
from nav2_msgs.msg import SpeedLimit
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('task')
    parser.add_argument('--single', action='store_true')
    parser.add_argument('--release-person', action='store_true')
    parser.add_argument('--deploy-person', type=Path)
    parser.add_argument('--observe-seconds', type=float, default=0.0)
    parser.add_argument('--deploy-distance', type=float, default=1.55)
    parser.add_argument('--release-delay', type=float, default=3.0)
    parser.add_argument('--record', type=Path)
    parser.add_argument('--cancel', action='store_true')
    parser.add_argument('--output', required=True)
    args = parser.parse_args()
    output = Path(args.output)
    output.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = rclpy.create_node('hospital_full_check')
    statuses, traffic = [], []
    frame = None
    speed = None
    pose = None
    writer = None
    last_record = 0.0
    speed_limit = None
    detections = {}
    captured = set()
    frame_requests = {}
    requested_at = 0.0

    def image(msg):
        nonlocal frame
        frame = msg
        key = round(msg.header.stamp.sec + msg.header.stamp.nanosec/1e9, 6)
        for label in frame_requests.pop(key, []):
            save_detection(msg, label)

    def save_detection(msg, label):
        cv2.imwrite(str(output / f'camera-{label}.png'),
                    np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3))
        captured.add(label)

    def odom(msg):
        nonlocal speed, pose
        speed = msg.twist.twist.linear.x
        pose = msg.pose.pose

    def limit(msg):
        nonlocal speed_limit
        speed_limit = msg.speed_limit

    def status(msg):
        statuses.append(msg.data)
        print(f'{time.monotonic()-requested_at:.2f}s STATUS {msg.data}', flush=True)

    def state(msg):
        traffic.append(msg.data)
        print(f'{time.monotonic()-requested_at:.2f}s TRAFFIC {msg.data} odom_v={speed} limit={speed_limit}', flush=True)

    def sight(msg):
        data = json.loads(msg.data)
        for item in data['detections']:
            label = item['class']
            detections[label] = detections.get(label, 0) + 1
            if label not in captured and label in {'person','chair','bench','couch','bed'}:
                key = round(data['stamp'], 6)
                if frame is not None and key == round(
                        frame.header.stamp.sec + frame.header.stamp.nanosec/1e9, 6):
                    save_detection(frame, label)
                else:
                    frame_requests.setdefault(key, []).append(label)
                    if len(frame_requests) > 30:
                        frame_requests.pop(next(iter(frame_requests)))
                print('SIGHT ' + json.dumps(data), flush=True)

    sticky = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(Image, '/vision/image', image, qos_profile_sensor_data)
    node.create_subscription(Odometry, '/odom', odom, 10)
    node.create_subscription(SpeedLimit, '/speed_limit', limit, 10)
    node.create_subscription(String, '/mission/status', status, 10)
    node.create_subscription(String, '/vision/traffic', state, sticky)
    node.create_subscription(String, '/vision/detections', sight, 10)
    node.create_subscription(String, '/semantic/patrol_report',
                             lambda m: print('PATROL_REPORT '+m.data, flush=True), sticky)
    target = node.create_publisher(String, '/mission/target' if args.single else '/mission/task', 10)
    control = node.create_publisher(String, '/mission/control', 10)
    delete = node.create_client(DeleteEntity, '/delete_entity')
    spawn = node.create_client(SpawnEntity, '/spawn_entity')
    deployed = False
    def deploy():
        sdf = ET.parse(args.deploy_person)
        model = sdf.find('model')
        model.remove(model.find('pose'))
        q = pose.orientation
        yaw = 2*math.atan2(q.z, q.w)
        req = SpawnEntity.Request(
            name='hospital_person', xml=ET.tostring(sdf.getroot(), encoding='unicode'))
        req.initial_pose.position.x = pose.position.x + args.deploy_distance*math.cos(yaw)
        req.initial_pose.position.y = pose.position.y + args.deploy_distance*math.sin(yaw)
        req.initial_pose.orientation.z = math.sin((yaw + math.pi)/2)
        req.initial_pose.orientation.w = math.cos((yaw + math.pi)/2)
        future = spawn.call_async(req)
        future.add_done_callback(lambda f: print('GAZEBO_SPAWN ' + str(f.result()), flush=True))

    removed = None
    paused_at = None
    cancel_sent = False
    requested_at = time.monotonic()
    while not target.get_subscription_count() and time.monotonic()-requested_at < 35:
        rclpy.spin_once(node, timeout_sec=.2)
    for _ in range(12):
        rclpy.spin_once(node, timeout_sec=.2)
    requested_at = time.monotonic()
    if not args.observe_seconds:
        target.publish(String(data=args.task))
    deadline = requested_at + (args.observe_seconds or 260)
    terminal = None
    last_sample = requested_at
    try:
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.1)
            now = time.monotonic()
            if args.deploy_person and not deployed and pose is not None and speed is not None:
                if speed > .18 and 1.0 < now-requested_at < 12 and spawn.service_is_ready():
                    deploy()
                    deployed = True
            if args.record and frame is not None and now-last_record >= .13:
                canvas = np.frombuffer(frame.data, np.uint8).reshape(frame.height, frame.width, 3).copy()
                canvas = cv2.copyMakeBorder(canvas, 0, 68, 0, 0, cv2.BORDER_CONSTANT)
                text = statuses[-1] if statuses else 'Waiting for mission'
                cv2.putText(canvas, text[:71], (9, frame.height+23), cv2.FONT_HERSHEY_SIMPLEX,
                            .53, (255,255,255), 1, cv2.LINE_AA)
                cv2.putText(canvas, f'odom v={speed or 0:.3f} m/s  |  elapsed={now-requested_at:.1f} s',
                            (9, frame.height+51), cv2.FONT_HERSHEY_SIMPLEX, .57, (255,255,255), 1)
                if writer is None:
                    writer = cv2.VideoWriter(str(args.record), cv2.VideoWriter_fourcc(*'MJPG'),
                                             7.5, (canvas.shape[1], canvas.shape[0]))
                writer.write(canvas)
                last_record = now
                if text.startswith(('PAUSED ', 'RESUMING ', 'DELIVERED ', 'ARRIVED ')):
                    name = text.replace(' ', '_').replace('/', '-').replace('=', '-')[:100]
                    if name not in captured:
                        cv2.imwrite(str(output / (name+'.png')), canvas)
                        captured.add(name)
            if now-last_sample >= 1.0:
                print(f'{now-requested_at:.2f}s SPEED odom_v={speed} limit={speed_limit}', flush=True)
                last_sample = now
            if args.release_person and any(s.startswith('PAUSED ') for s in statuses):
                paused_at = paused_at or now
                if removed is None and now-paused_at >= args.release_delay and delete.service_is_ready():
                    removed = delete.call_async(DeleteEntity.Request(name='hospital_person'))
                if removed and removed.done():
                    print('GAZEBO_DELETE ' + str(removed.result()), flush=True)
                    args.release_person = False
            if args.cancel and not cancel_sent and any(s.startswith('ACTIVE ') for s in statuses):
                control.publish(String(data='cancel'))
                cancel_sent = True
            terminal = next((s for s in statuses if s in (
                'SUCCEEDED '+args.task, 'ABORTED '+args.task, 'CANCELED '+args.task,
                'REJECTED_NAV_UNAVAILABLE '+args.task, 'REJECTED_UNKNOWN '+args.task)), None)
            if terminal:
                for _ in range(25):
                    rclpy.spin_once(node, timeout_sec=.05)
                break
        if frame is not None and (args.cancel or 'HOLD' in traffic):
            print('TRAFFIC_SEQUENCE', traffic, flush=True)
        print('RESULT', terminal, 'DETECTION_COUNTS', detections, flush=True)
    finally:
        if writer is not None:
            writer.release()
        node.destroy_node()
        rclpy.try_shutdown()
    return 0 if terminal or detections else 1


if __name__ == '__main__':
    raise SystemExit(main())
