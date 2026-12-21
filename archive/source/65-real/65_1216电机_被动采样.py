"""Subscribe to the four existing diagnostic topics on the verified follower host."""

from datetime import datetime, timezone
import json
import time

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosidl_runtime_py.convert import message_to_ordereddict
from rosidl_runtime_py.utilities import get_message


TOPICS = ('/diagnostics', '/application/status_code', '/application/error_codes', '/robot_state')


def emit(event, **fields):
    print(json.dumps({'event': event, 'received_utc': datetime.now(timezone.utc).isoformat(), **fields}),
          flush=True)


def main():
    rclpy.init()
    node = rclpy.create_node('sol65_passive_diagnostic_capture', enable_rosout=False,
                             start_parameter_services=False)
    try:
        deadline = time.monotonic() + 5
        graph = {}
        while time.monotonic() < deadline:
            graph = dict(node.get_topic_names_and_types())
            if all(topic in graph and node.get_publishers_info_by_topic(topic) for topic in TOPICS):
                break
            rclpy.spin_once(node, timeout_sec=.15)

        counts = dict.fromkeys(TOPICS, 0)
        subscriptions = []

        def callback(topic, msg):
            counts[topic] += 1
            record = message_to_ordereddict(msg)
            emit('sample', topic=topic, sequence=counts[topic], message=record)

        for topic in TOPICS:
            types = graph.get(topic, [])
            endpoints = node.get_publishers_info_by_topic(topic)
            emit('discovery', topic=topic, types=types, publishers=[{
                'node': info.node_name,
                'reliability': info.qos_profile.reliability.name,
                'durability': info.qos_profile.durability.name,
            } for info in endpoints])
            if len(types) != 1:
                continue
            durability = DurabilityPolicy.VOLATILE
            if endpoints and all(info.qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL
                                 for info in endpoints):
                durability = DurabilityPolicy.TRANSIENT_LOCAL
            qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
                             durability=durability)
            subscriptions.append(node.create_subscription(
                get_message(types[0]), topic, lambda msg, name=topic: callback(name, msg), qos,
            ))

        def evidence():
            graph=dict(node.get_topic_names_and_types())
            topics=[k for k in graph if 'motor_status' in k or k in ('/left_arm/joint_states','/right_arm/joint_states','/joint_states')]
            for k in sorted(set(topics+['/left_arm/joint_motor_status','/right_arm/joint_motor_status','/head/joint_motor_status'])):
                emit('source',topic=k,types=graph.get(k,[]),publishers=[x.node_name for x in node.get_publishers_info_by_topic(k)],subscribers=[x.node_name for x in node.get_subscriptions_info_by_topic(k)])
        evidence()
        emit('capture_start', requested_seconds=9)
        deadline = time.monotonic() + 9
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.1)
        evidence()
        emit('capture_end', counts=counts)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
