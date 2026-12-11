# 关节导纳测试台 v0.5

本地只读诊断桥接订阅 `/rt_internal_state_broadcaster/dynamic_joint_states`。默认访问 `http://127.0.0.1:18150/`。

`bridge/admittance_bridge.py` 与原归档字节一致，SHA-256 为 `513de705e6775634fec3066670d8b2eab2036577d174c0fbeb306f5075eb3c9d`。

`demo_joints.csv` 是 50 Hz 合成样本，可用于无 ROS 回放。

```bash
python -m pip install aiohttp
python bridge/admittance_bridge.py --replay demo_joints.csv
```

在此目录用 `python -m unittest discover -s bridge/tests -v` 运行桥接单测。需要原始实机 CSV 的用例缺少样本时会跳过。v0.4.1 起完整进程信号测试使用 Linux。

用 `node tests/test_dyn.js` 运行页面动力学测试。与实机帧有关的两项用例保留在测试脚本中，公开夹具包含参考姿态和计算基准。

公开版 `model.js` 使用外包络方盒显示，保留原关节树和该版本的动力学字段。原始实体网格和实机采样保留在内部资料中。Three.js 的许可见 [THREE-LICENSE](THREE-LICENSE)。
