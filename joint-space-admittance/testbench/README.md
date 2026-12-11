# 关节导纳测试台 v0.4

本地只读诊断桥接订阅 `/rt_internal_state_broadcaster/dynamic_joint_states`。默认访问 `http://127.0.0.1:18150/`。

`bridge/admittance_bridge.py` 与原归档字节一致，SHA-256 为 `9289dc2261ef68662d994dbbfc58cfc6973d0904cbb6aea45d96feb5e42f7b9a`。

`demo_joints.csv` 是 50 Hz 合成样本，可用于无 ROS 回放。

```bash
python -m pip install aiohttp
python bridge/admittance_bridge.py --replay demo_joints.csv
```

在此目录用 `python -m unittest discover -s bridge/tests -v` 运行桥接单测。需要原始实机 CSV 的用例缺少样本时会跳过。v0.4.1 起完整进程信号测试使用 Linux。

**历史版本。** 使用这一版本做离线回放。Humble 下的图端点和退出问题在 v0.4.1 修复。

公开版 `model.js` 使用外包络方盒显示，保留原关节树和该版本的动力学字段。原始实体网格和实机采样保留在内部资料中。Three.js 的许可见 [THREE-LICENSE](THREE-LICENSE)。
