"""测试用的假 rclpy：只模仿桥接用到的那一小部分，并且照着 Humble 的行为来——
节点初始化时无条件创建 /parameter_events 发布者，默认还会带 /rosout 和六个参数服务；
context 被关掉后 spin_once 抛 ExternalShutdownException，重复 shutdown 抛异常。
它不能代替真 ROS：QoS 匹配、消息定义、发现机制都测不到。"""
import os
import time
from types import SimpleNamespace

from .executors import ExternalShutdownException

STATE = SimpleNamespace()


def reset():
    STATE.ok, STATE.init_kwargs, STATE.shutdowns, STATE.nodes, STATE.queue = False, None, 0, [], []
    STATE.discovered = True
    STATE.auto_frames = os.environ.get("FAKE_ROS_AUTO_FRAMES") == "1"      # 子进程测试：自己不停产生反馈
    STATE.extra_publisher = os.environ.get("FAKE_ROS_EXTRA_PUBLISHER") == "1"   # 模拟「图上多出一个发布者」


reset()


def init(**kwargs):
    STATE.ok, STATE.init_kwargs = True, kwargs


def ok():
    return STATE.ok


def shutdown():
    if not STATE.ok:
        raise RuntimeError("failed to shutdown: rcl_shutdown already called on the given context")
    STATE.ok = False
    STATE.shutdowns += 1


def spin_once(node, timeout_sec=None):
    if not STATE.ok:
        raise ExternalShutdownException()
    if STATE.auto_frames:
        from control_msgs.msg import make_msg
        STATE.queue.append(make_msg(time.time()))
    while STATE.queue:
        msg = STATE.queue.pop(0)
        for sub in list(node.subscriptions):
            sub.callback(msg)
    time.sleep(0.02 if STATE.auto_frames else 0.005)
