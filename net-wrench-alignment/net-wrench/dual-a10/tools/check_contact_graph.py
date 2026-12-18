"""Read-only discovery of Motion and every contact subscriber, including idle ones."""

import argparse
import time
from collections import Counter

import rclpy
from rcl_interfaces.msg import ParameterType
from rcl_interfaces.srv import GetParameters
from rclpy.qos import DurabilityPolicy, ReliabilityPolicy

MOTION = "/alfa_curobo_motion"
RUNNING = "end_Cartesian_motion_is_running"
STATUS = "/motion/contact/status"
TYPE = "la77_wrench_interfaces/msg/ContactStatus"
SERVICE = MOTION + "/get_parameters"


def name(endpoint):
    return endpoint.node_namespace.rstrip("/") + "/" + endpoint.node_name


def read_gate(node, client):
    if not client.wait_for_service(timeout_sec=0.5):
        return "service unavailable"
    future = client.call_async(GetParameters.Request(names=[RUNNING]))
    rclpy.spin_until_future_complete(node, future, timeout_sec=1.0)
    if not future.done():
        client.remove_pending_request(future)
        return "timeout"
    if future.exception():
        return "service error"
    values = future.result().values
    if len(values) != 1 or values[0].type != ParameterType.PARAMETER_BOOL:
        return "missing or non-bool"
    return str(values[0].bool_value)


def snapshot(node, client):
    names = Counter(ns.rstrip("/") + "/" + n for n, ns in node.get_node_names_and_namespaces())
    print(f"domain={node.context.get_domain_id()} Motion instances={names[MOTION]}")
    print(RUNNING, read_gate(node, client) if names[MOTION] == 1 else "owner missing/ambiguous")
    for n, count in sorted(names.items()):
        if any(key in n.lower() for key in ("motion", "contact", "wrench", "curobo")):
            print("node", n, "instances", count)
    topics = {STATUS}
    for topic, types in node.get_topic_names_and_types():
        if (
            "contact" in topic.lower()
            or "seated" in topic.lower()
            or "/motion/force/" in topic
            or any("contact" in t.lower() for t in types)
        ):
            topics.add(topic)
    for topic in sorted(topics):
        pub = node.get_publishers_info_by_topic(topic)
        sub = node.get_subscriptions_info_by_topic(topic)
        print(topic, "publishers", len(pub), "subscribers", len(sub))
        for kind, endpoints in [("pub", pub), ("sub", sub)]:
            for ep in endpoints:
                qos = ep.qos_profile
                print(
                    " ",
                    kind,
                    name(ep),
                    ep.topic_type,
                    ReliabilityPolicy(qos.reliability).name,
                    DurabilityPolicy(qos.durability).name,
                )
                if topic == STATUS and ep.topic_type != TYPE:
                    print("  unexpected message type, expected", TYPE)
    # Independent traversal catches subscriptions with nonstandard remaps as well.
    for full in sorted(names):
        if "motion" not in full.lower() and "curobo" not in full.lower():
            continue
        ns, _, short = full.rpartition("/")
        try:
            subscriptions = node.get_subscriber_names_and_types_by_node(short, ns or "/")
        except rclpy.node.NodeNameNonExistentError:
            print(full, "left graph")
            continue
        print(full, "subscriptions", len(subscriptions))
        for topic, types in subscriptions:
            if "parameter_events" not in topic and "rosout" not in topic:
                print(" ", topic, ",".join(types))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--samples", type=int, choices=range(1, 11), default=2)
    args = parser.parse_args()
    rclpy.init(args=[])
    node = rclpy.create_node(
        "la77_contact_graph_check",
        use_global_arguments=False,
        start_parameter_services=False,
        enable_rosout=False,
    )
    try:
        client = node.create_client(GetParameters, SERVICE)
        for index in range(args.samples):
            end = time.monotonic() + 2.0
            while time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=0.1)
            print("--- graph snapshot", index + 1, "---")
            snapshot(node, client)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
