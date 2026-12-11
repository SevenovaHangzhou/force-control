#!/usr/bin/env python3
"""关节导纳测试台 · 只读桥接

把工控机上的关节反馈转成测试台页面的 WebSocket 协议（版本 1），并用 HTTP 提供页面文件。
只读：不发布任何 ROS 话题、不调用任何服务、不使能、不复位，收到的运动类命令一律拒绝。

两种数据源：
  真机    python3 admittance_bridge.py
          订阅 /rt_internal_state_broadcaster/dynamic_joint_states（control_msgs/DynamicJointState）
  回放    python3 admittance_bridge.py --replay 三代机_关节状态实机只读样本_20261210.csv
          不需要 ROS，用来在任何电脑上验证页面和桥接

依赖：Python 3.10+、aiohttp（工控机上已有 3.8.1）；真机模式另需 rclpy 和 control_msgs。
"""
import argparse
import asyncio
import csv
import json
import math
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
    """

    def __init__(self, nm_per_permille=None):
        self.nm_per_permille = dict(nm_per_permille or {})

    def state(self, joints, t):
        arms, enabled, faults = {}, [], []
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
                if sw is not None:
                    enabled.append((int(sw) & 0x6F) == 0x27)  # CiA402 Operation enabled
                ec = finite(v.get(IFACE["error"]))
                if ec:
                    faults.append({"joint": n, "code": int(ec)})
            arms[side] = {"q": q, "dq": dq, "cur_permille": pm,
                          "tau_cur": tc if any(x is not None for x in tc) else None,
                          "tau_model": None,
                          "tau_sensor": ts if any(x is not None for x in ts) else None,
                          "admittance": False}
        msg = {"type": "state", "t": round(t, 4), "arms": arms}
        if enabled:
            msg["enabled"] = all(enabled)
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
    """读 Codex 导出的实机只读样本。返回 [(elapsed_s, {关节名: {接口: 值}})]。空单元格 = 该接口不存在。"""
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


def run_ros(topic, latest, stop):
    """订阅内部状态广播器。只创建订阅，不创建任何发布者、服务或动作客户端。"""
    import rclpy
    from control_msgs.msg import DynamicJointState
    from rclpy.qos import QoSProfile, ReliabilityPolicy

    rclpy.init()
    node = rclpy.create_node("admittance_bench_readonly_bridge")
    seen = {"logged": False}

    def cb(msg):
        joints = {}
        for name, iv in zip(msg.joint_names, msg.interface_values):
            joints[name] = dict(zip(iv.interface_names, iv.values))
        if not seen["logged"]:
            seen["logged"] = True
            sample = next((n for n in ARMS["left"] + ARMS["right"] if n in joints), None)
            node.get_logger().info(f"首帧：{len(joints)} 个关节；{sample} 的接口 = {sorted(joints.get(sample, {}))}")
        st = msg.header.stamp
        latest.put(joints, st.sec + st.nanosec * 1e-9)

    node.create_subscription(DynamicJointState, topic, cb, QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE))
    try:
        while rclpy.ok() and not stop.is_set():
            rclpy.spin_once(node, timeout_sec=0.2)
    finally:
        node.destroy_node()
        rclpy.shutdown()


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
             "capabilities": {"sensor_torque": True, "motion": False, "admittance": False, "write": False}}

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
    latest, stop = Latest(), threading.Event()
    if args.replay:
        frames = load_csv(args.replay)
        worker = threading.Thread(target=run_replay, args=(frames, latest, stop), daemon=True)
        label, source = f"桥接回放 {Path(args.replay).stem}", "replay"
    else:
        worker = threading.Thread(target=run_ros, args=(args.topic, latest, stop), daemon=True)
        label, source = "真机只读", "robot"
    worker.start()
    try:
        web.run_app(make_app(latest, args.web, label, source, Mapper(table)), host=args.host, port=args.port)
    finally:
        stop.set()


if __name__ == "__main__":
    main()
