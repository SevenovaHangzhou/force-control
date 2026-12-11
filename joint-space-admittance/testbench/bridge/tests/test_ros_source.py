"""接 ROS 那一段的测试，用 fake_ros 里的假 rclpy（照 Humble 的行为写的）。
覆盖工控机验证里查出的两个问题：节点默认带出发布者和参数服务；停止时 ROS context 被关两次。
python3 -m unittest discover -s bridge/tests -v"""
import json
import os
import signal
import socket
import subprocess
import sys
import threading
import time
import unittest
import urllib.request
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE / "fake_ros"))
import admittance_bridge as br  # noqa: E402
import rclpy  # noqa: E402  （假的）
from control_msgs.msg import make_msg  # noqa: E402
from rclpy.signals import SignalHandlerOptions  # noqa: E402

TOPIC = "/rt_internal_state_broadcaster/dynamic_joint_states"


class RosSourceTest(unittest.TestCase):
    def setUp(self):
        rclpy.reset()
        self.errors = []
        self._hook = threading.excepthook
        threading.excepthook = lambda a: self.errors.append(a)
        self.latest, self.stop = br.Latest(), threading.Event()

    def tearDown(self):
        self.stop.set()
        threading.excepthook = self._hook

    def start(self, **kw):
        self.src = br.RosSource(TOPIC, self.latest, graph_check_s=0.0, **kw).start()
        self.node = rclpy.STATE.nodes[0]
        return self.src

    def run_thread(self, on_fatal=None):
        t = threading.Thread(target=self.src.run, args=(self.stop, on_fatal))
        t.start()
        return t

    def test_only_one_subscription_and_nothing_else(self):
        self.start()
        self.assertEqual(self.node.init_kwargs, {"enable_rosout": False, "start_parameter_services": False})
        self.assertEqual(rclpy.STATE.init_kwargs, {"signal_handler_options": SignalHandlerOptions.NO})
        self.assertEqual([s.topic for s in self.node.subscriptions], [TOPIC])
        self.assertEqual((list(self.node.publishers), list(self.node.services), list(self.node.clients), self.node.rcl_publishers), ([], [], [], []))

    def test_node_cannot_create_writers(self):
        self.start()
        self.node.create_publisher(object, "/rt/arms/rolling/target_batch", 10).publish(object())   # 得到的是空壳
        self.assertEqual(list(self.node.publishers), [])
        with self.assertRaises(RuntimeError):
            self.node.create_service(object, "/x", None)
        with self.assertRaises(RuntimeError):
            self.node.create_client(object, "/rt/set_joint_control_mode")

    def test_callback_maps_by_name(self):
        self.start()
        rclpy.STATE.queue.append(make_msg(100.25))
        t = self.run_thread()
        time.sleep(0.1)
        self.stop.set()
        t.join(2)
        seq, joints, stamp, _ = self.latest.get()
        self.assertEqual(seq, 1)
        self.assertAlmostEqual(stamp, 100.25, places=6)
        self.assertEqual(joints["left_joint3"]["sensor_torque_mnm"], 3000.0)
        self.assertNotIn("sensor_torque_mnm", joints["left_joint1"])
        st = br.Mapper().state(joints, 0.0)
        self.assertEqual(st["arms"]["left"]["cur_permille"], [1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0])
        self.assertIs(st["enabled"], False)
        self.assertEqual(st["other"], {"updown": -0.2})
        self.assertIn("首帧", self.node.get_logger().lines[0][1])
        # 腕部 LA77 从同一条消息里按名字取；名字不对的条目（left_wrist_ft）不会被当成六维力
        ft = st["arms"]["left"]["ft"]
        self.assertEqual(ft["raw"], [100000, 101000, 102000, 103000, 104000, 105000])
        self.assertEqual(ft["wrench"], [10.0, 10.1, 10.2, 10.3, 10.4, 10.5])
        self.assertEqual((ft["counter"], ft["status"], ft["temp_raw"]), (4242, 0, 300))
        self.assertEqual(st["arms"]["right"]["ft"]["wrench"][0], -20.0)

    def test_stop_closes_ros_exactly_once(self):
        self.start()
        t = self.run_thread()
        time.sleep(0.05)
        self.stop.set()
        t.join(2)
        self.assertFalse(t.is_alive())
        self.assertEqual((rclpy.STATE.shutdowns, self.node.destroyed, self.errors), (1, 1, []))
        self.src.close()                                                   # 再关一次也不出错
        self.assertEqual(rclpy.STATE.shutdowns, 1)

    def test_external_shutdown_is_not_an_error(self):
        """工控机上复现的情况：别处先把 context 关了，spin_once 抛 ExternalShutdownException，随后不能再 shutdown。"""
        self.start()
        t = self.run_thread()
        time.sleep(0.05)
        rclpy.STATE.ok = False
        t.join(2)
        self.assertFalse(t.is_alive())
        self.assertEqual((rclpy.STATE.shutdowns, self.node.destroyed, self.errors), (0, 1, []))

    def test_graph_selfcheck_passes(self):
        self.start()
        t = self.run_thread()
        time.sleep(0.1)
        self.assertIs(self.src.graph_ok, True)
        self.assertIsNone(self.src.fatal)
        self.stop.set()
        t.join(2)
        logged = [m for _, m in self.node.get_logger().lines if "ROS 图自检" in m]
        self.assertEqual(len(logged), 4)

    def test_graph_selfcheck_refuses_extra_endpoint(self):
        self.start()
        rclpy.STATE.extra_publisher = True
        called = []
        t = self.run_thread(lambda: called.append(1))
        t.join(2)
        self.assertFalse(t.is_alive())                                     # 自己停下来
        self.assertIn("自检失败", self.src.fatal)
        self.assertEqual((called, rclpy.STATE.shutdowns, self.errors), ([1], 1, []))

    def test_graph_selfcheck_gives_up_when_node_never_appears(self):
        rclpy.reset()
        rclpy.STATE.discovered = False
        self.start(graph_give_up_s=0.3)
        called = []
        t = self.run_thread(lambda: called.append(1))
        t.join(3)
        self.assertFalse(t.is_alive())
        self.assertIn("找不到本节点", self.src.fatal)
        self.assertEqual(called, [1])


class EnabledTest(unittest.TestCase):
    def joints(self, words):
        return {f"left_joint{i}": {"position": 0.0, "velocity": 0.0, **({"status_word": float(w)} if w is not None else {})} for i, w in enumerate(words, 1)}

    def test_partial_status_words_never_report_true(self):
        m = br.Mapper()
        self.assertIs(m.state(self.joints([0x1237] * 7), 0)["enabled"], True)
        self.assertNotIn("enabled", m.state(self.joints([0x1237] * 6 + [None]), 0))      # 缺一轴：不下结论
        self.assertIs(m.state(self.joints([0x1237] * 5 + [None, 0x1250]), 0)["enabled"], False)   # 有一轴确认未使能
        self.assertNotIn("enabled", m.state(self.joints([None] * 7), 0))


def free_port():
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


class ProcessTest(unittest.TestCase):
    """用真实入口起进程（假 rclpy 通过 PYTHONPATH 注入），检查信号退出和自检失败的退出码。"""

    def launch(self, **env):
        port = free_port()
        e = dict(os.environ, PYTHONPATH=str(HERE / "fake_ros"), FAKE_ROS_AUTO_FRAMES="1", PYTHONUNBUFFERED="1", **env)
        p = subprocess.Popen([sys.executable, str(HERE.parent / "admittance_bridge.py"), "--port", str(port)], env=e, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
        return p, port

    def wait_http(self, port, p, timeout=8):
        end = time.monotonic() + timeout
        while time.monotonic() < end and p.poll() is None:
            try:
                return urllib.request.urlopen(f"http://127.0.0.1:{port}/", timeout=1).status
            except OSError:
                time.sleep(0.1)
        return None

    def check_signal(self, sig):
        p, port = self.launch()
        try:
            self.assertEqual(self.wait_http(port, p), 200)
            time.sleep(1.5)                                                 # 让图自检跑完
            p.send_signal(sig)
            out, err = p.communicate(timeout=10)
        finally:
            p.kill()
        self.assertEqual(p.returncode, 0, err)
        self.assertNotIn("Traceback", err)
        self.assertNotIn("Exception in thread", err)
        with socket.socket() as s:                                          # 端口已释放
            self.assertNotEqual(s.connect_ex(("127.0.0.1", port)), 0)

    def test_sigterm_exits_cleanly(self):
        self.check_signal(signal.SIGTERM)

    def test_sigint_exits_cleanly(self):
        self.check_signal(signal.SIGINT)

    def test_extra_endpoint_makes_process_exit_3(self):
        p, port = self.launch(FAKE_ROS_EXTRA_PUBLISHER="1")
        try:
            out, err = p.communicate(timeout=15)
        finally:
            p.kill()
        self.assertEqual(p.returncode, 3, err)
        self.assertNotIn("Traceback", err)

    def test_no_ros_environment_exits_3(self):
        port = free_port()
        e = dict(os.environ, PYTHONPATH=str(HERE / "no_ros"))              # 不管这台机器有没有 ROS，都让 import rclpy 失败
        p = subprocess.run([sys.executable, str(HERE.parent / "admittance_bridge.py"), "--port", str(port)], env=e, capture_output=True, text=True, timeout=15)
        self.assertEqual(p.returncode, 3)
        self.assertIn("无法启动真机数据源", p.stderr)


if __name__ == "__main__":
    unittest.main()
