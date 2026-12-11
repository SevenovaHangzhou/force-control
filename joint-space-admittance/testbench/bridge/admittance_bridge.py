#!/usr/bin/env python3
"""关节导纳测试台 · 只读桥接 v0.5.0

把工控机上的关节反馈和腕部 LA77 六维力原始数据转成测试台页面的 WebSocket 协议（版本 1），并用 HTTP 提供页面文件。
只读：不发布任何 ROS 话题、不调用任何服务、不使能、不复位，收到的运动类命令一律拒绝。

两种数据源：
  真机    python3 admittance_bridge.py
          订阅 /rt_internal_state_broadcaster/dynamic_joint_states（control_msgs/DynamicJointState）
          关节和 LA77 都从这一个话题里取，没有新增订阅
  回放    python3 admittance_bridge.py --replay 三代机_关节状态实机只读样本_20261210.csv
          不需要 ROS，用来在任何电脑上验证页面和桥接

依赖：Python 3.10+、aiohttp（工控机上已有 3.8.1）；真机模式另需 rclpy 和 control_msgs。
已在工控机验证：Python 3.10.12、aiohttp 3.8.1、ROS 2 Humble。

退出码：0 正常停止；3 真机数据源起不来，或只读自检没通过。
"""
import argparse
import asyncio
import csv
import json
import math
import signal
import sys
import threading
import time
from pathlib import Path

from aiohttp import WSMsgType, web

PROTOCOL = 1
ARMS = {side: [f"{side}_joint{i}" for i in range(1, 8)] for side in ("left", "right")}
# 关节限位（rad），取自 robot_alfav3_mobile.urdf。只用于页面显示和提示，不参与任何控制。
LIMITS = {
    "left": {"lower": [-2.967, -1.606, -2.967, -2.531, -2.967, -1.920, -2.967], "upper": [2.967, 2.129, 2.967, 2.531, 2.967, 1.920, 2.967]},
    "right": {"lower": [-2.967, -2.129, -2.967, -2.531, -2.967, -1.920, -2.967], "upper": [2.967, 1.606, 2.967, 2.531, 2.967, 1.920, 2.967]},
}
OTHER_JOINTS = ("updown", "H1_joint", "H2_joint")  # 升降（m）和头部（rad），只给三维视图用
# DynamicJointState 里的接口名（与 hw_ethercat profile 的 state_interface 一致）
IFACE = {"position": "position", "velocity": "velocity", "permille": "torque_permille",
         "sensor_mnm": "sensor_torque_mnm", "status": "status_word", "error": "error_code"}
# 腕部六维力（LA77）：同一个话题里的传感器条目。六个通道是原始计数，× FT_SCALE 得 N、N·m（与现有净力采集器的 /10000 一致）
FT_SENSORS = {side: f"{side}_wrist_force_sensor" for side in ARMS}
FT_CHANNELS = [f"channel_{i}_raw" for i in range(1, 7)]
FT_EXTRA = {"counter": "sample_counter_raw", "status": "status_code_raw", "temp_raw": "temperature_raw"}
FT_SCALE = 1e-4
STATIC_SUFFIXES = {".html": "text/html", ".js": "application/javascript", ".csv": "text/csv"}


def finite(x):
    """有限数原样返回，其余（None、NaN、inf、非数字）一律 None。JSON 里不允许出现 NaN。"""
    try:
        x = float(x)
    except (TypeError, ValueError):
        return None
    return x if math.isfinite(x) else None


def rnd(x, n=6):
    return None if x is None else round(x, n)


class Mapper:
    """把「关节名 → {接口名: 值}」整理成页面协议里的一条 state。纯函数，不依赖 ROS。

    约定：
    - 一律按关节名取值，不假设任何数组顺序（Rolling 是右臂在前，页面是左臂在前）。
    - cur_permille：0x6077 额定电流千分比，原值，不换算。
    - tau_cur：只有给了该关节的 nm_per_permille 系数才输出，否则 null。系数目前现场未确认，默认全空。
    - tau_sensor：0x3B69 原值 mN·m ÷ 1000，保留设备符号和零点。接口不存在填 null；读到 0 就填 0，由页面判断是否恒零。
    - tau_model、tau_ext：现场没有，不输出（页面按缺失处理）。
    - ft：该臂腕部 LA77 的一帧。raw 是六个通道的原始计数，wrench = raw × 1e-4（Fx Fy Fz N，Tx Ty Tz N·m，传感器坐标系，
      未扣重力、未扣零偏）；counter 是传感器采样计数，status 是状态码（0 正常），都原样转发。
      六个通道缺任何一个就整体填 null，不拿 0 顶替。重力补偿和零偏在页面里算，桥接不做。
    """

    def __init__(self, nm_per_permille=None, ft_scale=FT_SCALE):
        self.nm_per_permille = dict(nm_per_permille or {})
        self.ft_scale = ft_scale

    def ft(self, joints, side):
        v = joints.get(FT_SENSORS[side])
        if not v:
            return None
        raw = [finite(v.get(c)) for c in FT_CHANNELS]
        if any(x is None for x in raw):
            return None
        whole = lambda x: int(x) if float(x).is_integer() else x
        out = {"raw": [whole(x) for x in raw], "wrench": [rnd(x * self.ft_scale, 4) for x in raw]}
        for key, iface in FT_EXTRA.items():
            x = finite(v.get(iface))
            out[key] = None if x is None else whole(x)
        return out

    def state(self, joints, t):
        arms, enabled, unknown, faults = {}, [], 0, []
        for side, names in ARMS.items():
            if not any(n in joints for n in names):
                continue
            q, dq, pm, tc, ts = [], [], [], [], []
            for n in names:
                v = joints.get(n, {})
                q.append(rnd(finite(v.get(IFACE["position"]))))
                dq.append(rnd(finite(v.get(IFACE["velocity"]))))
                p = finite(v.get(IFACE["permille"]))
                pm.append(rnd(p, 3))
                k = self.nm_per_permille.get(n)
                tc.append(rnd(p * k, 4) if p is not None and k is not None else None)
                s = finite(v.get(IFACE["sensor_mnm"]))
                ts.append(rnd(s / 1000.0, 4) if s is not None else None)
                sw = finite(v.get(IFACE["status"]))
                if sw is None:
                    unknown += 1
                else:
                    enabled.append((int(sw) & 0x6F) == 0x27)  # CiA402 Operation enabled
                ec = finite(v.get(IFACE["error"]))
                if ec:
                    faults.append({"joint": n, "code": int(ec)})
            arms[side] = {"q": q, "dq": dq, "cur_permille": pm,
                          "tau_cur": tc if any(x is not None for x in tc) else None,
                          "tau_model": None,
                          "tau_sensor": ts if any(x is not None for x in ts) else None,
                          "ft": self.ft(joints, side),
                          "admittance": False}
        msg = {"type": "state", "t": round(t, 4), "arms": arms}
        # 只要有一轴确认未使能就是 false；要报 true 必须每一轴的状态字都拿到了。其余情况不下结论。
        if enabled and not all(enabled):
            msg["enabled"] = False
        elif enabled and unknown == 0:
            msg["enabled"] = True
        if faults:
            msg["faults"] = faults
        other = {n: rnd(finite(joints[n].get(IFACE["position"]))) for n in OTHER_JOINTS if n in joints}
        other = {k: v for k, v in other.items() if v is not None}
        if other:
            msg["other"] = other
        return msg


class Latest:
    """数据源线程和 asyncio 之间的交接点：只保留最新一帧。"""

    def __init__(self):
        self._lock = threading.Lock()
        self._seq, self._joints, self._stamp, self._recv = 0, None, 0.0, 0.0

    def put(self, joints, stamp_s):
        with self._lock:
            self._seq += 1
            self._joints, self._stamp, self._recv = joints, stamp_s, time.monotonic()

    def get(self):
        with self._lock:
            return self._seq, self._joints, self._stamp, self._recv


class Clock:
    """把源时间戳变成从 0 开始、单调递增的秒。源时间无效或倒退（重启、回放循环）时接着上一个值往下走。"""

    def __init__(self):
        self._base, self._last_src, self._t = None, None, 0.0

    def t(self, stamp_s):
        if self._last_src is None:
            self._base = stamp_s
        elif stamp_s <= self._last_src or stamp_s - self._last_src > 5.0:
            self._base = stamp_s - self._t - 0.02
        self._last_src = stamp_s
        self._t = max(self._t, stamp_s - self._base)
        return self._t


class StaleWatch:
    """反馈过期判断：超过 limit 秒没有新帧就报一次中断，恢复时报一次恢复。"""

    def __init__(self, limit_s=0.5):
        self.limit, self.stale = limit_s, False

    def update(self, age_s):
        if not self.stale and age_s > self.limit:
            self.stale = True
            return {"type": "event", "level": "error", "msg": f"关节反馈中断：已 {age_s:.1f} 秒没有新数据"}
        if self.stale and age_s <= self.limit:
            self.stale = False
            return {"type": "event", "level": "info", "msg": "关节反馈恢复"}
        return None


# ---------------------------------------------------------------- 数据源

def load_csv(path):
    """读实机只读样本。返回 [(elapsed_s, {条目名: {接口: 值}})]。空单元格 = 该接口不存在。
    认两类列：<关节名>_<字段>（Codex 导出的关节样本），以及 <side>_wrist_<接口名>、updown_position_m（带六维力的样本）。"""
    cols = {"position_rad": IFACE["position"], "velocity_rad_s": IFACE["velocity"],
            "current_permille_reported": IFACE["permille"], "torque_0x3B69_mnm": IFACE["sensor_mnm"]}
    frames = []
    with open(path, newline="", encoding="utf-8-sig") as f:
        rd = csv.DictReader(f)
        first_ns = None
        for row in rd:
            if row.get("elapsed_s", "") != "":
                t = float(row["elapsed_s"])
            else:
                ns = int(row["source_stamp_ns"])
                first_ns = ns if first_ns is None else first_ns
                t = (ns - first_ns) / 1e9
            joints = {}
            for key, val in row.items():
                if not key or val is None or val.strip() == "":
                    continue
                side, _, rest = key.partition("_wrist_")          # 腕部六维力：<side>_wrist_<接口名>
                if side in FT_SENSORS and (rest in FT_CHANNELS or rest in FT_EXTRA.values()):
                    joints.setdefault(FT_SENSORS[side], {})[rest] = float(val)
                    continue
                if key in ("updown_position_m", "H1_joint_position_rad", "H2_joint_position_rad"):
                    joints.setdefault(key.rsplit("_position_", 1)[0], {})[IFACE["position"]] = float(val)
                    continue
                for suffix, iface in cols.items():
                    if key.endswith("_" + suffix):
                        joints.setdefault(key[: -len(suffix) - 1], {})[iface] = float(val)
            frames.append((t, joints))
    if len(frames) < 2:
        raise ValueError("CSV 里少于 2 帧")
    frames.sort(key=lambda fr: fr[0])
    return frames


def run_replay(frames, latest, stop):
    """按原始节奏循环播放。"""
    dur = frames[-1][0] - frames[0][0]
    step = dur / (len(frames) - 1)
    start, lap = time.monotonic(), 0
    while not stop.is_set():
        for t, joints in frames:
            due = start + lap * (dur + step) + (t - frames[0][0])
            delay = due - time.monotonic()
            if delay > 0 and stop.wait(delay):
                return
            latest.put(joints, lap * (dur + step) + (t - frames[0][0]))
        lap += 1


class RosSource:
    """订阅内部状态广播器。整个进程在 ROS 图上只应该有一个订阅，别的什么都没有。

    rclpy 的节点默认会带出两个发布者（/rosout、/parameter_events）和六个参数服务（含两个可写参数的服务）。
    这里把它们全部关掉，并在启动后对照 ROS 图自检；发现任何发布者、服务或客户端就拒绝运行。
    """

    def __init__(self, topic, latest, graph_check_s=1.0, graph_give_up_s=6.0):
        self.topic, self.latest = topic, latest
        self.graph_check_s, self.graph_give_up_s = graph_check_s, graph_give_up_s
        self.node, self.fatal, self.graph_ok, self._rclpy, self._ext, self._logged = None, None, None, None, (), False

    def start(self):
        """创建节点和订阅，并检查本进程通过 rclpy 创建的端点。失败抛 RuntimeError。"""
        import rclpy
        from control_msgs.msg import DynamicJointState
        from rclpy.node import Node
        from rclpy.qos import QoSProfile, ReliabilityPolicy

        self._rclpy = rclpy
        try:
            from rclpy.executors import ExternalShutdownException
            self._ext = (ExternalShutdownException,)
        except ImportError:
            pass

        class _NullPublisher:
            """占位：节点初始化时会无条件创建 /parameter_events 发布者，这里让它什么都不建。"""

            def publish(self, *_a, **_k):
                pass

            def destroy(self):
                pass

        class ReadOnlyNode(Node):
            def create_publisher(self, *_a, **_k):
                return _NullPublisher()

            def create_service(self, *_a, **_k):
                raise RuntimeError("只读桥接不允许创建服务")

            def create_client(self, *_a, **_k):
                raise RuntimeError("只读桥接不允许创建服务客户端")

        # 不让 rclpy 接管 SIGINT/SIGTERM：停止由主线程统一处理，避免 context 被关两次
        try:
            from rclpy.signals import SignalHandlerOptions
            rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        except ImportError:
            rclpy.init()
        try:
            self.node = ReadOnlyNode("admittance_bench_readonly_bridge", enable_rosout=False, start_parameter_services=False)
            self.node.create_subscription(DynamicJointState, self.topic, self._on_msg, QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE))
            counts = {k: len(list(getattr(self.node, k))) for k in ("publishers", "subscriptions", "services", "clients")}
            if counts != {"publishers": 0, "subscriptions": 1, "services": 0, "clients": 0}:
                raise RuntimeError(f"只读自检失败：本节点创建的端点 = {counts}，应当只有 1 个订阅")
        except Exception:
            self.close()
            raise
        return self

    def _on_msg(self, msg):
        joints = {}
        for name, iv in zip(msg.joint_names, msg.interface_values):
            joints[name] = dict(zip(iv.interface_names, iv.values))
        if not self._logged:
            self._logged = True
            sample = next((n for n in ARMS["left"] + ARMS["right"] if n in joints), None)
            self.node.get_logger().info(f"首帧：消息里 {len(joints)} 个条目（含传感器和诊断）；{sample} 的接口 = {sorted(joints.get(sample, {}))}")
        st = msg.header.stamp
        self.latest.put(joints, st.sec + st.nanosec * 1e-9)

    def check_graph(self):
        """对照 ROS 图再查一遍（能看到 rcl 层自动创建的端点）。返回 None=图里还没发现本节点，True/False=结果。"""
        n, ns = self.node.get_name(), self.node.get_namespace()
        try:
            got = {"publishers": self.node.get_publisher_names_and_types_by_node(n, ns),
                   "subscriptions": self.node.get_subscriber_names_and_types_by_node(n, ns),
                   "service_servers": self.node.get_service_names_and_types_by_node(n, ns),
                   "service_clients": self.node.get_client_names_and_types_by_node(n, ns)}
        except Exception:  # 节点还没出现在图里
            return None
        for k, v in got.items():
            self.node.get_logger().info(f"ROS 图自检 {k} {[(a, list(b)) for a, b in v]}")
        ok = not got["publishers"] and not got["service_servers"] and not got["service_clients"] and [a for a, _ in got["subscriptions"]] == [self.topic]
        if not ok:
            self.fatal = "只读自检失败：ROS 图里本节点不止一个订阅，已拒绝运行"
            self.node.get_logger().error(self.fatal)
        return ok

    def run(self, stop, on_fatal=None):
        """在工作线程里转。stop 置位、ROS 被外部关闭或自检失败时返回，并且只关一次。"""
        t0 = time.monotonic()
        try:
            while not stop.is_set() and self._rclpy.ok():
                self._rclpy.spin_once(self.node, timeout_sec=0.2)
                age = time.monotonic() - t0
                if self.graph_ok is None and age >= self.graph_check_s:
                    self.graph_ok = self.check_graph()
                    if self.graph_ok is None and age >= self.graph_give_up_s:
                        self.graph_ok = False
                        self.fatal = "只读自检失败：在 ROS 图里找不到本节点，无法确认端点，已拒绝运行"
                        self.node.get_logger().error(self.fatal)
                    if self.graph_ok is False:
                        break
        except self._ext:      # 别的地方把 ROS context 关了：正常收尾，不当作异常
            pass
        finally:
            self.close()
            if self.fatal and on_fatal:
                on_fatal()

    def close(self):
        rclpy, node, self.node = self._rclpy, self.node, None
        if rclpy is None:
            return
        self._rclpy = None
        try:
            if node is not None:
                node.destroy_node()
        except Exception:
            pass
        try:
            if rclpy.ok():     # 已经被关过就不再关，避免 "rcl_shutdown already called"
                rclpy.shutdown()
        except Exception:
            pass


# ---------------------------------------------------------------- 网页与 WebSocket

READONLY_REPLY = {
    "set_bias": "只读桥接：不接收零偏，页面会自己保存",
    "set_params": "只读桥接：不接收导纳参数，页面会自己保存",
    "admittance": "只读桥接：没有开放导纳",
    "sweep": "只读桥接：没有开放运动",
}


def handle_command(msg):
    """页面发来的命令 → ack。只读桥接里没有任何一条命令会碰到机器人。"""
    kind = msg.get("type")
    ack = {"type": "ack", "id": msg.get("id"), "ok": False, "msg": ""}
    if kind == "stop":
        ack.update(ok=True, msg="只读桥接没有在控制机器人，无需停止。有危险请按硬件急停")
    elif kind == "ping":
        ack.update(ok=True)
    else:
        ack["msg"] = READONLY_REPLY.get(kind, f"不认识的命令：{kind}")
    return ack


def make_app(latest, web_dir, label, source, mapper=None, rate_hz=50, stale_s=0.5):
    app = web.Application()
    clients = set()
    mapper = mapper or Mapper()
    hello = {"type": "hello", "protocol": PROTOCOL, "rate_hz": rate_hz, "label": label, "source": source,
             "arms": {side: {"joints": ARMS[side], **LIMITS[side]} for side in ARMS},
             "capabilities": {"sensor_torque": True, "wrist_ft": True, "motion": False, "admittance": False, "write": False, "tau_ext_zeroed": False},
             "ft": {"scale": mapper.ft_scale, "sensors": FT_SENSORS, "frame": {side: f"{side}_ft_sensor_link" for side in ARMS}}}
    rate = {"n": 0, "t": time.monotonic()}

    async def send_all(msg):
        data = json.dumps(msg, ensure_ascii=False, allow_nan=False, separators=(",", ":"))
        for ws in list(clients):
            try:
                await ws.send_str(data)
            except Exception:  # 客户端断线：丢掉它，不影响其他人
                clients.discard(ws)

    async def pump():
        clock, watch, last_seq, faults = Clock(), StaleWatch(stale_s), 0, None
        while True:
            await asyncio.sleep(0.005)
            seq, joints, stamp, recv = latest.get()
            if joints is None:
                continue
            ev = watch.update(time.monotonic() - recv)
            if ev:
                await send_all(ev)
            if seq == last_seq or watch.stale:
                continue
            last_seq = seq
            rate["n"] += 1
            now = time.monotonic()
            if now - rate["t"] >= 1.0:   # 实际转发速率：每来一帧新反馈发一条；来得比 200 Hz 还快时只发最新的
                hello["rate_hz"] = round(rate["n"] / (now - rate["t"]), 1)
                rate["n"], rate["t"] = 0, now
            msg = mapper.state(joints, clock.t(stamp))
            f = json.dumps(msg.get("faults", []))
            if f != faults:
                if faults is not None or msg.get("faults"):
                    text = "；".join(f"{x['joint']} 故障码 0x{x['code']:04X}" for x in msg.get("faults", [])) or "驱动故障已清除"
                    await send_all({"type": "event", "level": "error" if msg.get("faults") else "info", "msg": text})
                faults = f
            await send_all(msg)

    async def ws_handler(request):
        ws = web.WebSocketResponse(heartbeat=20)
        await ws.prepare(request)
        await ws.send_str(json.dumps(hello, ensure_ascii=False))
        clients.add(ws)
        try:
            async for m in ws:
                if m.type != WSMsgType.TEXT:
                    continue
                try:
                    cmd = json.loads(m.data)
                except ValueError:
                    continue
                if isinstance(cmd, dict):
                    await ws.send_str(json.dumps(handle_command(cmd), ensure_ascii=False))
        finally:
            clients.discard(ws)
        return ws

    async def static(request):
        name = request.match_info.get("name") or "index.html"
        if name == "favicon.ico":      # 浏览器会自己来要图标：没有，但也不算错
            return web.Response(status=204)
        path = Path(web_dir) / name
        if Path(name).name != name or path.suffix not in STATIC_SUFFIXES or not path.is_file():
            raise web.HTTPNotFound()
        return web.FileResponse(path, headers={"Cache-Control": "no-store", "Content-Type": STATIC_SUFFIXES[path.suffix] + "; charset=utf-8"})

    tasks = []

    async def on_startup(_app):
        tasks.append(asyncio.get_event_loop().create_task(pump()))

    async def on_cleanup(_app):
        for t in tasks:
            t.cancel()

    app.on_startup.append(on_startup)
    app.on_cleanup.append(on_cleanup)
    app.router.add_get("/ws", ws_handler)
    app.router.add_get("/", static)
    app.router.add_get("/{name}", static)
    return app


def main():
    here = Path(__file__).resolve().parent
    ap = argparse.ArgumentParser(description="关节导纳测试台只读桥接")
    ap.add_argument("--host", default="127.0.0.1", help="监听地址。默认只允许本机访问；要让局域网里的电脑打开页面，改成 0.0.0.0（页面没有登录，先确认网络边界）")
    ap.add_argument("--port", type=int, default=18150)
    ap.add_argument("--web", default=str(here.parent), help="index.html 所在目录")
    ap.add_argument("--topic", default="/rt_internal_state_broadcaster/dynamic_joint_states")
    ap.add_argument("--replay", help="用这个 CSV 当数据源（不连 ROS）")
    ap.add_argument("--torque-table", help="可选：JSON 文件 {关节名: 每 1‰ 对应的输出侧 N·m（带符号）}。逐轴标定完成前不要给")
    args = ap.parse_args()

    table = json.loads(Path(args.torque_table).read_text(encoding="utf-8")) if args.torque_table else None
    latest, stop, ros = Latest(), threading.Event(), None
    if args.replay:
        frames = load_csv(args.replay)
        worker = threading.Thread(target=run_replay, args=(frames, latest, stop), name="replay")
        label, source = f"桥接回放 {Path(args.replay).stem}", "replay"
    else:
        try:
            ros = RosSource(args.topic, latest).start()
        except Exception as e:  # 没有 ROS 环境、或只读自检没过：不启动网页
            print(f"无法启动真机数据源：{e}", file=sys.stderr)
            return 3
        # 自检失败时让主线程按正常的 SIGTERM 流程退出
        worker = threading.Thread(target=ros.run, args=(stop, lambda: signal.raise_signal(signal.SIGTERM)), name="ros")
        label, source = "真机只读", "robot"
    worker.start()
    try:
        web.run_app(make_app(latest, args.web, label, source, Mapper(table)), host=args.host, port=args.port)
    finally:
        stop.set()
        worker.join(timeout=5)   # 等数据源线程把节点销毁、ROS 关掉再退出
        if worker.is_alive():
            print("数据源线程 5 秒内没有退出", file=sys.stderr)
    return 3 if ros is not None and ros.fatal else 0


if __name__ == "__main__":
    sys.exit(main())
