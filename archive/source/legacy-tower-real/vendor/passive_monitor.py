"""Extended read-only diagnostic subscription used only as a veto monitor."""
from datetime import datetime, timezone
import json
import time

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosidl_runtime_py.convert import message_to_ordereddict
from rosidl_runtime_py.utilities import get_message


TOPICS = (
    "/diagnostics",
    "/application/status_code",
    "/application/error_codes",
    "/robot_state",
)
CAPTURE_SECONDS = 60


def emit(event, **fields):
    print(json.dumps({
        "event": event,
        "received_utc": datetime.now(timezone.utc).isoformat(),
        **fields,
    }), flush=True)


def main():
    rclpy.init()
    node = rclpy.create_node(
        "sol65_init_passive_diagnostic_capture",
        enable_rosout=False,
        start_parameter_services=False,
    )
    try:
        deadline = time.monotonic() + 5
        graph = {}
        while time.monotonic() < deadline:
            graph = dict(node.get_topic_names_and_types())
            if all(
                topic in graph and node.get_publishers_info_by_topic(topic)
                for topic in TOPICS
            ):
                break
            rclpy.spin_once(node, timeout_sec=.15)

        counts = dict.fromkeys(TOPICS, 0)
        subscriptions = []

        def callback(topic, msg):
            counts[topic] += 1
            emit(
                "sample",
                topic=topic,
                sequence=counts[topic],
                message=message_to_ordereddict(msg),
            )

        for topic in TOPICS:
            types = graph.get(topic, [])
            endpoints = node.get_publishers_info_by_topic(topic)
            emit(
                "discovery",
                topic=topic,
                types=types,
                publishers=[{
                    "node": info.node_name,
                    "reliability": info.qos_profile.reliability.name,
                    "durability": info.qos_profile.durability.name,
                } for info in endpoints],
            )
            if len(types) != 1:
                continue
            durability = DurabilityPolicy.VOLATILE
            if endpoints and all(
                info.qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL
                for info in endpoints
            ):
                durability = DurabilityPolicy.TRANSIENT_LOCAL
            qos = QoSProfile(
                depth=10,
                reliability=ReliabilityPolicy.BEST_EFFORT,
                durability=durability,
            )
            subscriptions.append(node.create_subscription(
                get_message(types[0]),
                topic,
                lambda msg, name=topic: callback(name, msg),
                qos,
            ))

        emit("capture_start", requested_seconds=CAPTURE_SECONDS)
        deadline = time.monotonic() + CAPTURE_SECONDS
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.1)
        emit("capture_end", counts=counts)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
