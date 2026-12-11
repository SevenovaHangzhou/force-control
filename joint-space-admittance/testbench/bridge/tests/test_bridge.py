"""只读桥接的回放测试。不需要 ROS：python3 -m unittest discover -s bridge/tests -v"""
import asyncio
import json
import math
import sys
import time
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
import admittance_bridge as br  # noqa: E402
from aiohttp.test_utils import TestClient, TestServer  # noqa: E402

WEB = HERE.parent.parent
SAMPLE = WEB / "sample_20261210.csv"


def joints_rolling_order():
    """按 Rolling 的顺序（右臂在前）造一帧，值里带上关节号，方便检查有没有排错。"""
    out = {}
    for side, base in (("right", 200), ("left", 100)):
        for i in range(1, 8):
            v = {"position": (base + i) / 1000, "velocity": (base + i) / 10000, "torque_permille": float(base + i), "status_word": float(0x1250), "error_code": 0.0}
            if 3 <= i <= 6:
                v["sensor_torque_mnm"] = float((base + i) * 10)
            out[f"{side}_joint{i}"] = v
    out["updown"] = {"position": -0.25}
    out["H1_joint"] = {"position": 0.1}
    return out


class MapperTest(unittest.TestCase):
    def setUp(self):
        self.msg = br.Mapper().state(joints_rolling_order(), 1.0)

    def test_reorder_by_name(self):
        self.assertEqual(self.msg["arms"]["left"]["q"], [round((100 + i) / 1000, 6) for i in range(1, 8)])
        self.assertEqual(self.msg["arms"]["right"]["cur_permille"], [200.0 + i for i in range(1, 8)])

    def test_units(self):
        left = self.msg["arms"]["left"]
        self.assertEqual(left["tau_sensor"][2], 1.03)            # 1030 mN·m → 1.03 N·m
        self.assertEqual(left["cur_permille"][0], 101.0)         # 千分比原值，不换算
        self.assertIsNone(left["tau_cur"])                       # 没给系数就不输出 N·m
        self.assertIsNone(left["tau_model"])
        self.assertNotIn("tau_ext", left)

    def test_torque_table_is_opt_in(self):
        m = br.Mapper({"left_joint1": -0.5}).state(joints_rolling_order(), 0)
        self.assertEqual(m["arms"]["left"]["tau_cur"], [-50.5, None, None, None, None, None, None])

    def test_missing_channels(self):
        left = self.msg["arms"]["left"]
        self.assertEqual([x is None for x in left["tau_sensor"]], [True, True, False, False, False, False, True])
        j = joints_rolling_order()
        j["left_joint4"]["sensor_torque_mnm"] = float("nan")
        del j["left_joint2"]["velocity"]
        m = br.Mapper().state(j, 0)["arms"]["left"]
        self.assertIsNone(m["tau_sensor"][3])
        self.assertIsNone(m["dq"][1])
        json.dumps(m, allow_nan=False)                           # 输出里不能有 NaN

    def test_constant_zero_sensor_is_kept(self):
        j = joints_rolling_order()
        j["right_joint3"]["sensor_torque_mnm"] = 0.0
        self.assertEqual(br.Mapper().state(j, 0)["arms"]["right"]["tau_sensor"][2], 0.0)   # 原始零保留，由页面判无效

    def test_enabled_from_status_word(self):
        self.assertIs(self.msg["enabled"], False)                # 0x1250：未使能
        j = joints_rolling_order()
        for v in j.values():
            if "status_word" in v:
                v["status_word"] = float(0x1237)
        self.assertIs(br.Mapper().state(j, 0)["enabled"], True)
        for v in j.values():
            v.pop("status_word", None)
        self.assertNotIn("enabled", br.Mapper().state(j, 0))     # 没有状态字就不下结论

    def test_faults_and_other(self):
        j = joints_rolling_order()
        j["left_joint5"]["error_code"] = float(0x7500)
        m = br.Mapper().state(j, 0)
        self.assertEqual(m["faults"], [{"joint": "left_joint5", "code": 0x7500}])
        self.assertEqual(m["other"], {"updown": -0.25, "H1_joint": 0.1})

    def test_one_arm_only(self):
        j = {k: v for k, v in joints_rolling_order().items() if k.startswith("left")}
        self.assertEqual(list(br.Mapper().state(j, 0)["arms"]), ["left"])


class PiecesTest(unittest.TestCase):
    def test_clock_monotonic_across_restart(self):
        c = br.Clock()
        ts = [c.t(s) for s in (1000.0, 1000.02, 1000.04, 5.0, 5.02, 9999.0, 9999.02)]
        self.assertEqual(ts[0], 0.0)
        self.assertTrue(all(b > a for a, b in zip(ts, ts[1:])), ts)
        self.assertLess(ts[-1], 1.0)                             # 时间戳跳变不会让曲线时间轴跳走

    def test_stale_watch(self):
        w = br.StaleWatch(0.5)
        self.assertIsNone(w.update(0.1))
        self.assertEqual(w.update(0.8)["level"], "error")
        self.assertIsNone(w.update(1.5))                         # 只报一次
        self.assertEqual(w.update(0.01)["level"], "info")

    def test_commands_are_refused(self):
        for kind in ("set_bias", "set_params", "admittance", "sweep", "whatever"):
            a = br.handle_command({"type": kind, "id": 7})
            self.assertEqual((a["id"], a["ok"]), (7, False), kind)
            self.assertTrue(a["msg"])
        self.assertTrue(br.handle_command({"type": "stop", "id": 8})["ok"])

    @unittest.skipUnless(SAMPLE.is_file(), "样本 CSV 不在")
    def test_sample_csv(self):
        fr = br.load_csv(SAMPLE)
        self.assertEqual(len(fr), 551)
        t0, j0 = fr[0]
        self.assertEqual(t0, 0.0)
        self.assertAlmostEqual(fr[-1][0], 11.0, places=3)
        self.assertEqual(len([n for n in j0 if "joint" in n]), 14)
        self.assertNotIn("sensor_torque_mnm", j0["left_joint1"])           # 未映射的通道是缺失，不是 0
        self.assertTrue(all(j["right_joint3"]["sensor_torque_mnm"] == 0.0 for _, j in fr))   # 右 J3 整段恒零
        m = br.Mapper().state(j0, 0)
        self.assertIsNone(m["arms"]["right"]["tau_cur"])
        self.assertAlmostEqual(m["arms"]["left"]["tau_sensor"][2], j0["left_joint3"]["sensor_torque_mnm"] / 1000, places=3)
        self.assertNotIn("enabled", m)                                     # 样本里没有状态字


class ServerTest(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.latest = br.Latest()
        app = br.make_app(self.latest, WEB, "测试", "replay", stale_s=0.3)
        self.client = TestClient(TestServer(app))
        await self.client.start_server()

    async def asyncTearDown(self):
        await self.client.close()

    async def recv(self, ws, kind, timeout=2.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            m = json.loads((await ws.receive(timeout=timeout)).data)
            if m["type"] == kind:
                return m
        self.fail(f"没等到 {kind}")

    async def test_hello_state_ack(self):
        ws = await self.client.ws_connect("/ws")
        hello = json.loads((await ws.receive(timeout=2)).data)
        self.assertEqual((hello["type"], hello["protocol"]), ("hello", 1))
        self.assertEqual(hello["capabilities"], {"sensor_torque": True, "motion": False, "admittance": False, "write": False, "tau_ext_zeroed": False})
        self.assertEqual(hello["arms"]["right"]["joints"][0], "right_joint1")
        self.latest.put(joints_rolling_order(), 10.0)
        st = await self.recv(ws, "state")
        self.assertEqual(len(st["arms"]["left"]["q"]), 7)
        await ws.send_str(json.dumps({"type": "set_params", "id": 3, "arm": "left", "joints": []}))
        self.assertFalse((await self.recv(ws, "ack"))["ok"])
        await ws.send_str("不是 JSON")                                      # 坏消息不能让连接断掉
        await ws.send_str(json.dumps({"type": "stop", "id": 4}))
        self.assertTrue((await self.recv(ws, "ack"))["ok"])
        await ws.close()

    async def test_stale_then_resume_and_client_drop(self):
        ws1 = await self.client.ws_connect("/ws")
        ws2 = await self.client.ws_connect("/ws")
        self.latest.put(joints_rolling_order(), 1.0)
        await self.recv(ws1, "state")
        await ws2.close()                                                   # 一个客户端断线
        ev = await self.recv(ws1, "event", timeout=3)                       # 不再喂数据 → 报中断
        self.assertIn("中断", ev["msg"])
        self.latest.put(joints_rolling_order(), 1.02)
        self.assertIn("恢复", (await self.recv(ws1, "event"))["msg"])
        await self.recv(ws1, "state")                                       # 其他客户端照常收到数据
        await ws1.close()

    async def test_static_files(self):
        r = await self.client.get("/")
        self.assertEqual(r.status, 200)
        self.assertIn("关节导纳测试台", await r.text())
        self.assertEqual((await self.client.get("/model.js")).status, 200)
        for bad in ("/bridge/admittance_bridge.py", "/..%2Fsecret.html", "/tools", "/nope.js"):
            self.assertEqual((await self.client.get(bad)).status, 404, bad)


if __name__ == "__main__":
    unittest.main()
