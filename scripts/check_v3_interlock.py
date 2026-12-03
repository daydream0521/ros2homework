#!/usr/bin/env python3
"""Drive the physical door interlock scenario in a running V3 simulation."""
import time

import rclpy
from gazebo_msgs.msg import ModelStates
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from std_msgs.msg import String


def main():
    rclpy.init()
    node = rclpy.create_node('v3_door_interlock_trial')
    node.set_parameters([rclpy.parameter.Parameter('use_sim_time', value=True)])
    clock = node.get_clock()
    door = node.create_publisher(String, '/facility/door/request', 10)
    actor = node.create_publisher(String, '/scenario/control', 10)
    models, state = {}, ''
    step, close_at, minimum_height = 'start', 0., None

    def observe(msg):
        nonlocal models
        models = {name: pose.position for name, pose in zip(msg.name, msg.pose)}

    def status(msg):
        nonlocal state
        state = msg.data
        print(f'{clock.now().nanoseconds/1e9:.2f} DOOR {state}', flush=True)

    def send(publisher, value, now):
        publisher.publish(String(data=value))
        print(f'{now:.2f} INPUT {value}', flush=True)

    node.create_subscription(ModelStates, '/gazebo/model_states', observe, qos_profile_sensor_data)
    node.create_subscription(String, '/facility/door/status', status,
                             QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    deadline = time.monotonic() + 180.
    try:
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.1)
            now = clock.now().nanoseconds / 1e9
            panel = models.get('hospital_sliding_door')
            person = models.get('hospital_pedestrian')
            if now == 0 or panel is None or person is None:
                continue
            if step == 'start' and state == 'CLOSED' and door.get_subscription_count() and actor.get_subscription_count():
                send(door, 'open', now)
                step = 'opening'
            elif step == 'opening' and panel.z > 1.1 and state == 'OPEN':
                send(actor, 'start blocking', now)
                step = 'entering'
            elif step == 'entering' and abs(person.x) < .3 and abs(person.y - 2.75) < .4:
                print(f'{now:.2f} OCCUPIED x={person.x:.3f} y={person.y:.3f} door_z={panel.z:.3f}', flush=True)
                close_at, minimum_height = now, panel.z
                send(door, 'close', now)
                step = 'occupied'
            elif step == 'occupied':
                minimum_height = min(minimum_height, panel.z)
                if now - close_at >= 2.:
                    print(f'{now:.2f} OCCUPIED min_door_z={minimum_height:.3f} status={state}', flush=True)
                    if minimum_height < 1.1 or state != 'CLOSE_DEFERRED':
                        return 1
                    send(actor, 'release', now)
                    step = 'released'
            elif step == 'released' and abs(person.x) < .6 and abs(person.y - 2.75) < .85 and panel.z < 1.1:
                print(f'{now:.2f} CLOSED_TOO_SOON person_x={person.x:.3f} door_z={panel.z:.3f}', flush=True)
                return 1
            elif step == 'released' and state == 'CLOSED' and panel.z < .01:
                print(f'{now:.2f} CLOSED person_x={person.x:.3f} person_y={person.y:.3f} door_z={panel.z:.3f}',
                      flush=True)
                return 0
        print(f'TRIAL_TIMEOUT step={step}', flush=True)
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
