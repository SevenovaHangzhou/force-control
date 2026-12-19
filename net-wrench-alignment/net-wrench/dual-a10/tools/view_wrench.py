"""Terminal monitor for dual LA77 wrists. No robot commands or calibration writes."""

import argparse
import hashlib
import json
import math
import os
import signal
import subprocess
import sys
import tempfile
import time
import uuid
from collections import deque
from pathlib import Path

import numpy as np
import rclpy
from cartesian_raw import FIELDS, SCALE, SIDES, open_source
from geometry_msgs.msg import WrenchStamped
from la77_net_wrench.client import call
from la77_wrench_interfaces.srv import AcquireStream, StreamLease
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Bool

ROOT = Path(__file__).resolve().parents[1]
AGE_NS = 200_000_000
SESSION_NS = 90 * 60 * 10**9


def check(ok, message):
    if not ok:
        raise RuntimeError(message)


def session(folder, source):
    rec = json.loads((folder / "review.json").read_text())
    check(rec["review_only"] and rec["ring_gaps"] == 0, "零偏复核记录无效")
    check(
        rec["boot_id"] == Path("/proc/sys/kernel/random/boot_id").read_text().strip(),
        "工控机已重启，零偏不匹配",
    )
    check(rec["source"] == source.path.name and rec["domain"] == 77, "Runtime-LOG 已更换，零偏不匹配")
    check(
        source.created_realtime_ns <= rec["first_ns"] < rec["last_ns"], "共享内存创建时间与零偏不匹配"
    )
    check(0 <= time.time_ns() - rec["first_ns"] < SESSION_NS, "本轮零偏已过期")
    return rec


def start_preview(args, folder, source, root):
    """Temporary installed C++ service on a private localhost namespace."""
    check(
        os.environ.get("ROS_LOCALHOST_ONLY") == "1" and os.environ.get("ROS_DOMAIN_ID") == "199",
        "预览只可使用本机隔离域",
    )
    rec = session(args.review, source)
    profile = args.profile
    xml = profile / "model.urdf"
    original = (profile / "compensation.json").read_bytes()
    spec = json.loads(original)
    coverage = json.loads((profile / "coverage.json").read_text())
    check(hashlib.sha256(original).hexdigest() == coverage["bundle_sha256"], "标定和覆盖文件不匹配")
    check(
        rec["model_sha256"]
        == spec["model_sha256"]
        == hashlib.sha256(args.runtime.read_bytes()).hexdigest(),
        "运行模型和复核模型不一致",
    )
    for side in SIDES:
        params = spec["sides"][side]["model"]
        bias = rec["sides"][side]["candidate_bias_N_Nm"]
        check(
            params["kind"] == "physical" and len(bias) == 6 and all(map(math.isfinite, bias)),
            "零偏格式无效",
        )
        params["physical"]["bias"] = bias
    spec["assembly_id"] = "preview-only"
    spec.pop("session_zero", None)
    bundle = folder / "preview.json"
    bundle.write_text(json.dumps(spec, allow_nan=False))
    coverage["bundle_sha256"] = hashlib.sha256(bundle.read_bytes()).hexdigest()
    support = folder / "coverage.json"
    support.write_text(json.dumps(coverage, allow_nan=False))
    config = folder / "stream.json"
    config.write_text('{"strategy":"profile"}')
    binary = ROOT / ".work/install/la77_net_wrench/lib/la77_net_wrench/net_wrench"
    command = [str(binary), "--ros-args", "-r", "__node:=" + root.lstrip("/"), "--log-level", "warn"]
    params = {
        "source_domain": 77,
        "shm_segment": str(source.path),
        "bundle_path": bundle,
        "coverage_path": support,
        "model_path": xml,
        "runtime_urdf_path": args.runtime,
        "stream_config": config,
        "publish_auxiliary": "true",
        "publish_rate_hz": 50.0,
        "poll_period_s": 0.002,
    }
    for key, value in params.items():
        command.extend(["-p", key + ":=" + str(value)])
    return subprocess.Popen(command), rec["first_ns"]


def packet(msg):
    stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
    f, m = msg.wrench.force, msg.wrench.torque
    return stamp, (f.x, f.y, f.z, m.x, m.y, m.z)


class Wrist:
    def __init__(self, side):
        self.side = side
        self.raw = deque(maxlen=256)
        self.net = deque(maxlen=32)
        self.valid = 0.0
        self.coverage = None

    def sample(self, msg, output):
        stamp, values = packet(msg)
        if msg.header.frame_id == self.side + "_ft_sensor_link" and all(map(math.isfinite, values)):
            output.append((stamp, values))
        else:
            output.clear()

    def validity(self, msg):
        self.valid = time.monotonic() if msg.data else 0.0
        if not msg.data:
            self.net.clear()

    def attach(self, node, root, preview):
        prefix = root + "/" + self.side + "/"
        node.create_subscription(
            WrenchStamped,
            prefix + "external_wrench",
            lambda m: self.sample(m, self.net),
            qos_profile_sensor_data,
        )
        if preview:
            node.create_subscription(
                WrenchStamped,
                prefix + "raw_wrench",
                lambda m: self.sample(m, self.raw),
                qos_profile_sensor_data,
            )
        node.create_subscription(Bool, prefix + "source_valid", self.validity, 1)
        node.create_subscription(
            Bool, prefix + "coverage_supported", lambda m: setattr(self, "coverage", m.data), 1
        )

    def pair(self, now):
        fresh = {t: v for t, v in self.raw if 0 <= now - t <= AGE_NS}
        if time.monotonic() - self.valid < 0.35:
            for t, v in reversed(self.net):
                if t in fresh:
                    return t, fresh[t], v
        if fresh:
            t = max(fresh)
            return t, fresh[t], None
        return 0, None, None


def read_raw(source, columns, wrists):
    batch = source.read(max_cycles=source.slot_count, columns=columns)
    for t, row in zip(batch.times_ns, batch.values):
        for offset, w in zip((0, 8), wrists):
            v = row[offset + 2 : offset + 8]
            if row[offset + 1] == 0 and np.isfinite(v).all():
                w.raw.append((t, v / SCALE))
            else:
                w.raw.clear()


def display(wrists, mode, tty):
    now = time.time_ns()
    lines = [
        time.strftime("%H:%M:%S") + "  " + mode + "   |   Ctrl+C 退出",
        "腕部传感器坐标系   力 N   力矩 N·m   |F| 为三轴合力",
        "       " + "".join(f"{key:>9}" for key in ("Fx", "Fy", "Fz", "Tx", "Ty", "Tz", "|F|")),
    ]
    ok = True
    for label, w in zip(("左腕", "右腕"), wrists):
        stamp, raw, net = w.pair(now)
        ok &= net is not None
        status = "无新鲜数据" if not stamp else f"帧龄 {(now - stamp) / 1e6:.1f} ms"
        if net is None:
            status += "   净力无效或等待同步"
        elif w.coverage is False:
            status += "   当前姿态在标定覆盖范围外"
        lines.append(label + "   " + status)
        for key, row in [("原始", raw), ("净力", net)]:
            text = (
                "".join(f"{v:9.3f}" for v in (*row, math.hypot(*row[:3])))
                if row is not None
                else "       --" * 7
            )
            line = "  " + key + " " + text
            if tty and key == "净力" and row is not None:
                line = "\033[1;36m" + line + "\033[0m"
            lines.append(line)
    print(
        ("\033[H" if tty else "")
        + ("\033[K\n" if tty else "\n").join(lines)
        + ("\033[K\033[J" if tty else ""),
        flush=True,
    )
    return ok


def monitor(args, node, source, root, child, zero_ns):
    wrists = [Wrist(s) for s in SIDES]
    columns = np.array([source.fields.index(f) for f in FIELDS], dtype=np.intp)
    for wrist in wrists:
        wrist.attach(node, root, not args.node)
    acquire = node.create_client(AcquireStream, root + "/acquire")
    renew = node.create_client(StreamLease, root + "/renew")
    release = node.create_client(StreamLease, root + "/release")
    req = AcquireStream.Request(client_id=uuid.uuid4().hex, side="both")
    result = call(node, acquire, req, timeout=4.0)
    token = StreamLease.Request(lease_id=result.lease_id)
    tty = sys.stdout.isatty() and not args.once
    try:
        source.next = source.head() + 1
        mode = ("生产净力节点" if args.node else "隔离预览 · 本轮零偏") + " / " + result.strategy
        if tty:
            print("\033[2J\033[?25l", end="")
        started = time.monotonic()
        refresh = started + 0.25
        interval = result.ttl_ms / 3000
        due = started + interval
        last_raw = started
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.01)
            now = time.monotonic()
            if args.node and now - last_raw >= 0.01:
                read_raw(source, columns, wrists)
                last_raw = now
            if now >= due:
                call(node, renew, token, timeout=min(interval, 2.0))
                due = time.monotonic() + interval
            if now < refresh:
                continue
            check(source.writer_state == "active" and source.writer_alive(), "Runtime-LOG 已停止")
            check(child is None or child.poll() is None, "预览实例已退出")
            check(zero_ns is None or 0 <= time.time_ns() - zero_ns < SESSION_NS, "本轮预览零偏已过期")
            check(
                all(node.count_publishers(root + "/" + s + "/external_wrench") <= 1 for s in SIDES),
                "存在多个净力发布者，已停止显示",
            )
            if (
                args.once
                and now - started < 3
                and not all(w.pair(time.time_ns())[2] is not None for w in wrists)
            ):
                continue
            ok = display(wrists, mode, tty)
            refresh = now + 1 / args.hz
            if args.once or (args.seconds and now - started >= args.seconds):
                return 0 if ok else 2
    finally:
        if tty:
            print("\033[?25h\033[0m", end="", flush=True)
        if rclpy.ok() and release.service_is_ready():
            call(node, release, token, timeout=0.6)


def main():
    site = ROOT / "recordings/view-settings.json"
    defaults = json.loads(site.read_text()) if site.is_file() else {}
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--node", action="store_true", help="Read the active production service, no preview"
    )
    parser.add_argument("--hz", type=int, default=10, choices=range(1, 31))
    parser.add_argument("--once", action="store_true")
    parser.add_argument("--seconds", type=float, default=0.0)
    parser.add_argument("--profile", type=Path, default=Path(defaults.get("profile", ROOT / "a10")))
    parser.add_argument("--review", type=Path, default=Path(defaults.get("review", ROOT / "review")))
    parser.add_argument(
        "--runtime", type=Path, default=Path(defaults.get("runtime", ROOT / "runtime.urdf"))
    )
    args = parser.parse_args()
    check(args.seconds >= 0 and math.isfinite(args.seconds), "Invalid duration")
    if args.node:
        check(os.environ.get("ROS_DOMAIN_ID") == "77", "生产观察域应为 77")

    def stop(*_):
        raise KeyboardInterrupt

    signal.signal(signal.SIGHUP, stop)
    signal.signal(signal.SIGTERM, stop)
    source = open_source(Path("/dev/shm"), 77)
    child = None
    zero = None
    root = "/la77_net_wrench" if args.node else "/la77_preview_" + uuid.uuid4().hex[:10]
    with tempfile.TemporaryDirectory() as tmp:
        os.environ["ROS_LOG_DIR"] = tmp
        try:
            if not args.node:
                child, zero = start_preview(args, Path(tmp), source, root)
            rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
            node = rclpy.create_node(
                "wrist_view_" + uuid.uuid4().hex[:8],
                start_parameter_services=False,
                enable_rosout=False,
            )
            try:
                return monitor(args, node, source, root, child, zero)
            finally:
                node.destroy_node()
                rclpy.try_shutdown()
        finally:
            source.close()
            if child is not None and child.poll() is None:
                child.terminate()
                try:
                    child.wait(timeout=2.0)
                except subprocess.TimeoutExpired:
                    child.kill()
                    child.wait()


if __name__ == "__main__":
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        pass
    except (ValueError, RuntimeError, OSError, KeyError) as exc:
        sys.exit("查看器停止: " + str(exc))
