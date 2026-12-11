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
SAMPLE_FT = WEB / "sample_20261211_la77.csv"


def with_wrist(joints, left=(193916.0, 221541.0, 238086.0, -4458.0, 7825.0, 10813.0)):
    """加上腕部 LA77 的条目（数值取自 12-11 实测的一帧）。"""
    joints = dict(joints)
    joints["left_wrist_force_sensor"] = {**{f"channel_{i + 1}_raw": v for i, v in enumerate(left)},
                                         "status_code_raw": 0.0, "sample_counter_raw": 8594513.0, "temperature_raw": 312.0}
    joints["right_wrist_force_sensor"] = {**{f"channel_{i + 1}_raw": float(i) for i in range(6)}, "status_code_raw": 0.0, "sample_counter_raw": 77.0}
    return joints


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

    def test_wrist_ft_raw_and_scaled(self):
        self.assertIsNone(self.msg["arms"]["left"]["ft"])                 # 话题里没有传感器条目：null，不是 0
        ft = br.Mapper().state(with_wrist(joints_rolling_order()), 0)["arms"]["left"]["ft"]
        self.assertEqual(ft["raw"], [193916, 221541, 238086, -4458, 7825, 10813])          # 原始计数原样
        self.assertEqual(ft["wrench"], [19.3916, 22.1541, 23.8086, -0.4458, 0.7825, 1.0813])  # ÷10000 → N、N·m
        self.assertEqual((ft["counter"], ft["status"], ft["temp_raw"]), (8594513, 0, 312))
        right = br.Mapper().state(with_wrist(joints_rolling_order()), 0)["arms"]["right"]["ft"]
        self.assertEqual(right["wrench"][5], 0.0005)
        self.assertIsNone(right["temp_raw"])                              # 没有的接口是 null

    def test_wrist_ft_incomplete_is_null(self):
        for bad in (float("nan"), None):
            j = with_wrist(joints_rolling_order())
            j["left_wrist_force_sensor"] = dict(j["left_wrist_force_sensor"], channel_3_raw=bad)
            m = br.Mapper().state(j, 0)
            self.assertIsNone(m["arms"]["left"]["ft"])                    # 缺一个通道就整体不给，不拿 0 顶替
            self.assertIsNotNone(m["arms"]["right"]["ft"])
            json.dumps(m, allow_nan=False)
        j = with_wrist(joints_rolling_order())
        del j["left_wrist_force_sensor"]["channel_6_raw"]
        self.assertIsNone(br.Mapper().state(j, 0)["arms"]["left"]["ft"])

    def test_wrist_ft_does_not_disturb_joints(self):
        a, b = self.msg, br.Mapper().state(with_wrist(joints_rolling_order()), 1.0)
        for side in ("left", "right"):
            self.assertEqual({k: v for k, v in a["arms"][side].items() if k != "ft"}, {k: v for k, v in b["arms"][side].items() if k != "ft"})
        self.assertEqual(a.get("enabled"), b.get("enabled"))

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


    @unittest.skipUnless(SAMPLE_FT.is_file(), "六维力样本 CSV 不在")
    def test_la77_sample_csv(self):
        fr = br.load_csv(SAMPLE_FT)
        self.assertEqual(len(fr), 3164)
        _, j0 = fr[0]
        self.assertEqual(j0["left_wrist_force_sensor"]["channel_1_raw"], 193916.0)
        self.assertAlmostEqual(j0["updown"]["position"], -0.085135, places=6)
        self.assertNotIn("torque_permille", j0["left_joint1"])             # 这批录包里没有电流
        m = br.Mapper().state(j0, 0)
        self.assertEqual(m["arms"]["left"]["ft"]["wrench"][:3], [19.3916, 22.1541, 23.8086])
        self.assertEqual(m["arms"]["left"]["ft"]["status"], 0)
        self.assertEqual(m["arms"]["left"]["cur_permille"], [None] * 7)
        self.assertAlmostEqual(m["other"]["updown"], -0.085135, places=6)
        self.assertTrue(all(br.Mapper().state(j, 0)["arms"]["right"]["ft"] is not None for _, j in fr[::200]))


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
        self.assertEqual(hello["capabilities"], {"sensor_torque": True, "wrist_ft": True, "motion": False, "admittance": False, "write": False, "tau_ext_zeroed": False})
        self.assertEqual(hello["ft"], {"scale": 1e-4, "sensors": {"left": "left_wrist_force_sensor", "right": "right_wrist_force_sensor"},
                                       "frame": {"left": "left_ft_sensor_link", "right": "right_ft_sensor_link"}})
        self.assertEqual(hello["arms"]["right"]["joints"][0], "right_joint1")
        self.latest.put(joints_rolling_order(), 10.0)
        st = await self.recv(ws, "state")
        self.assertEqual(len(st["arms"]["left"]["q"]), 7)
        self.assertIsNone(st["arms"]["left"]["ft"])
        self.latest.put(with_wrist(joints_rolling_order()), 10.02)
        st = await self.recv(ws, "state")
        self.assertEqual(st["arms"]["left"]["ft"]["wrench"][2], 23.8086)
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
        self.assertEqual((await self.client.get("/dyn.js")).status, 200)
        self.assertEqual((await self.client.get("/favicon.ico")).status, 204)
        for bad in ("/bridge/admittance_bridge.py", "/..%2Fsecret.html", "/tools", "/nope.js"):
            self.assertEqual((await self.client.get(bad)).status, 404, bad)


if __name__ == "__main__":
    unittest.main()
