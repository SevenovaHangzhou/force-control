"""Bounded Runtime-LOG reader: selected fields, reusable ROS message, optional motion state."""

import argparse
import math
import json
import struct
import os
from pathlib import Path
import sys
import time

import rclpy
from control_msgs.msg import DynamicJointState, InterfaceValue
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

TOPIC = "/la77/left/rt_feedback_1khz"
DUAL_TOPIC = "/la77_dual/retest/rt_feedback_1khz"
RINGS = {"left": 18, "right": 26}


def schema_for(sides, dynamic_configs=None, include_velocity=False):
    fields = [
        ("ethercat_domain", ("process_data_age_ms",)),
        ("ethercat_master", ("link_up",)),
    ]
    for side in sides:
        joint_keys = ("position", "velocity") if include_velocity else ("position",)
        fields.extend((f"{side}_joint{axis}", joint_keys) for axis in range(1, 8))
        fields.append((f"ethercat_slave_{RINGS[side]}", ("al_state",)))
        fields.append((f"{side}_wrist_force_sensor", (
        *(f"channel_{i}_raw" for i in range(1, 7)),
        "status_code_raw", "sample_counter_raw")))
    rows = {name: list(keys) for name, keys in fields}
    for side, filename in (dynamic_configs or {}).items():
        if not filename:
            continue
        if side not in sides:
            raise ValueError('dynamic side is not enabled')
        cfg = json.loads(Path(filename).read_text())
        names = cfg['joint_names']
        if (not isinstance(names, list) or not 1 <= len(names) <= 64
                or any(not isinstance(n, str) or not n for n in names)
                or len(set(names)) != len(names)):
            raise ValueError('dynamic joint_names must be explicit and unique')
        source = cfg['acceleration_source']
        if source not in ('feedback', 'velocity_backward_3point'):
            raise ValueError('unsupported acceleration_source')
        interfaces = ['position', 'velocity'] + (['acceleration'] if source == 'feedback' else [])
        for name in names:
            target = rows.setdefault(name, [])
            for key in interfaces:
                if key not in target:
                    target.append(key)
    return tuple((name, tuple(keys)) for name, keys in rows.items())


SCHEMA = schema_for(("left",))
FIELDS = tuple(f"{joint}/{key}" for joint, keys in SCHEMA for key in keys)
MAX_BATCH = 32
MAX_AGE_NS = 6_000_000


class SelectedDecoder:
    """Decode only selected float64 fields; layout is validated by ShmReader v1."""
    def __init__(self, indices):
        ordered = sorted(set(indices))
        pieces = ['<24x']
        cursor = 0
        for index in ordered:
            if index < 0:
                raise ValueError('negative field index')
            gap = index - cursor
            if gap:
                pieces.append(str(8 * gap) + 'x')
            pieces.append('d')
            cursor = index + 1
        self.values = struct.Struct(''.join(pieces))
        lookup = {value: index for index, value in enumerate(ordered)}
        self.order = tuple(lookup[i] for i in indices)
        self.stamp = struct.Struct('<q')

    def decode(self, slot):
        values = self.values.unpack_from(slot)
        return self.stamp.unpack_from(slot, 8)[0], tuple(values[i] for i in self.order)


class OneKhzBridge(Node):
    def __init__(self, reader_type, find_segments, dual=False, dynamic_configs=None, include_velocity=False):
        super().__init__("la77_dual_recorder_1khz" if dual else "la77_left_recorder_1khz")
        self.sides = ("left", "right") if dual else ("left",)
        self.schema = schema_for(self.sides, dynamic_configs, include_velocity)
        self.fields = tuple(f"{name}/{key}" for name, keys in self.schema for key in keys)
        self.counter_fields = {
            side: self.fields.index(f"{side}_wrist_force_sensor/sample_counter_raw")
            for side in self.sides}
        self.reader_type, self.find_segments = reader_type, find_segments
        self.domain_id = int(os.environ.get("ROS_DOMAIN_ID", "0"))
        self.reader = None
        self.indices = ()
        self.decoder = None
        self.message = DynamicJointState()
        self.message.joint_names = [name for name, _ in self.schema]
        self.message.interface_values = [InterfaceValue(
            interface_names=list(keys), values=[0.0] * len(keys)) for _, keys in self.schema]
        self.next_discovery = 0.0
        self.last_stamp = None
        self.last_counters = {}
        self.updates_by_side = dict.fromkeys(self.sides, 0)
        self.cycles_read = self.cycles_published = self.sensor_updates = 0
        self.repeated_counters = self.ring_gaps = self.late_cycles = self.invalid_counters = 0
        qos = QoSProfile(depth=32, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.publisher = self.create_publisher(DynamicJointState, DUAL_TOPIC if dual else TOPIC, qos)
        self.diagnostics = self.create_publisher(DiagnosticArray, "~/diagnostics", 10)
        self.create_timer(0.001, self.poll)
        self.create_timer(0.25, self.report)

    def connect(self):
        now = time.monotonic()
        if now < self.next_discovery:
            return
        self.next_discovery = now + 1.0
        found = []
        domain_tag = f"ROS_DOMAIN_ID={self.domain_id}"
        for path in self.find_segments():
            if not path.name.endswith(".runtime_log_recorder"):
                continue
            try:
                reader = self.reader_type(path)
            except (OSError, ValueError, RuntimeError):
                continue
            if (reader.writer_alive() and reader.writer_state == "active"
                    and domain_tag in reader.info.split()
                    and all(reader.fields.count(field) == 1 for field in self.fields)):
                found.append(reader)
            else:
                reader.close()
        if len(found) != 1:
            for reader in found:
                reader.close()
            return
        self.reader, = found
        self.indices = tuple(self.reader.fields.index(field) for field in self.fields)
        self.decoder = SelectedDecoder(self.indices)
        self.reader.next = self.reader.head() + 1
        self.last_stamp = None
        self.last_counters.clear()
        self.get_logger().info(f"Reading committed snapshots from {self.reader.path.name}")

    def disconnect(self):
        if self.reader is not None:
            self.reader.close()
        self.reader = None

    def poll(self):
        try:
            if self.reader is None:
                self.connect()
                return
            if self.reader.writer_state != "active":
                self.disconnect()
                return
            batch = self.reader.read_raw(max_cycles=MAX_BATCH)
            self.ring_gaps += batch.gaps
            for _, slot in batch.slots:
                stamp, fields = self.decoder.decode(slot)
                self.cycles_read += 1
                if not 0 <= self.get_clock().now().nanoseconds - stamp <= MAX_AGE_NS:
                    self.late_cycles += 1
                    continue
                if self.last_stamp is not None and stamp <= self.last_stamp:
                    self.disconnect()
                    return
                self.last_stamp = stamp
                for side, index in self.counter_fields.items():
                    raw_counter = fields[index]
                    if not (math.isfinite(raw_counter) and 0 <= raw_counter <= 0xFFFFFFFF
                            and int(raw_counter) == raw_counter):
                        self.invalid_counters += 1
                    elif raw_counter == self.last_counters.get(side):
                        self.repeated_counters += 1
                    else:
                        self.sensor_updates += 1
                        self.updates_by_side[side] += 1
                        self.last_counters[side] = raw_counter
                # rclpy serializes this message during publish. Reuse its schema
                # and numeric buffers after publish returns, never its source stamp.
                msg = self.message
                msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, 10**9)
                cursor = 0
                for row in msg.interface_values:
                    for i in range(len(row.values)):
                        row.values[i] = fields[cursor]
                        cursor += 1
                self.publisher.publish(msg)
                self.cycles_published += 1
        except (OSError, ValueError, RuntimeError) as exc:
            self.get_logger().warning(f"Runtime-LOG input paused: {exc}")
            self.disconnect()

    def report(self):
        if self.reader is not None and not self.reader.writer_alive():
            self.disconnect()
        stamp = self.get_clock().now()
        available = (self.reader is not None and self.last_stamp is not None
                     and 0 <= stamp.nanoseconds - self.last_stamp <= 100_000_000)
        status = DiagnosticStatus(
            name=f"LA77 {'/'.join(self.sides)} recorder feedback",
            hardware_id="2640142/2640145" if len(self.sides) == 2 else "2640142",
            level=DiagnosticStatus.OK if available else DiagnosticStatus.WARN,
            message="RECORDER_ACTIVE" if available else "NO_FRESH_RECORDER_DATA",
        )
        status.values = [
            KeyValue(key=key, value=str(value)) for key, value in {
                "segment": self.reader.path.name if self.reader else "",
                "cycles_read": self.cycles_read,
                "cycles_published": self.cycles_published,
                "new_sensor_counters": self.sensor_updates,
                "repeated_sensor_counters": self.repeated_counters,
                "ring_gaps": self.ring_gaps,
                "late_cycles": self.late_cycles,
                "invalid_counters": self.invalid_counters,
                **{f"{side}_independent_updates": count for side, count in self.updates_by_side.items()},
            }.items()]
        msg = DiagnosticArray(status=[status])
        msg.header.stamp = stamp.to_msg()
        self.diagnostics.publish(msg)

    def destroy_node(self):
        self.disconnect()
        return super().destroy_node()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--runtime-log", type=Path, default=Path.home() / "Runtime-LOG")
    parser.add_argument("--dual", action="store_true")
    parser.add_argument("--include-velocity", choices=("true", "false"), default="false")
    parser.add_argument('--left-dynamics', default='')
    parser.add_argument('--right-dynamics', default='')
    args = parser.parse_args()
    sys.path.insert(0, str(args.runtime_log))
    from runtime_log.shm import ShmReader, segments

    import signal
    import threading
    from rclpy.executors import SingleThreadedExecutor, ExternalShutdownException
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    stopping = threading.Event()
    for signum in (signal.SIGINT, signal.SIGTERM):
        signal.signal(signum, lambda *_: stopping.set())
    bridge = None
    executor = SingleThreadedExecutor()
    try:
        bridge = OneKhzBridge(ShmReader, segments, dual=args.dual,
            dynamic_configs={'left': args.left_dynamics, 'right': args.right_dynamics},
            include_velocity=args.include_velocity == 'true')
        executor.add_node(bridge)
        while not stopping.is_set():
            executor.spin_once(timeout_sec=.05)
    except ExternalShutdownException:
        pass
    finally:
        executor.shutdown()
        if bridge is not None:
            bridge.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
