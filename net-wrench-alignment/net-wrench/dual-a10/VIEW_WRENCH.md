# 双腕六维力实时查看

在工控机的净力部署目录里运行。每列依次为 Fx、Fy、Fz、Tx、Ty、Tz 和三轴合力大小。力单位 N，力矩单位 N·m，方向沿各自腕部传感器坐标系。

```bash
./view-wrench                 # 本轮零偏，临时隔离预览，每秒刷新 10 次
./view-wrench --hz 5          # 每秒刷新 5 次
./view-wrench --once          # 只看一帧
./view-wrench --seconds 10    # 10 秒后自动退出
./view-wrench --node          # 直连已启动的正式净力节点
```

按 Ctrl+C 退出。每腕原始值和净值使用相同采样时间。两腕采样时间独立。净值无效、未同步或超过 200 ms 时显示 `--`。覆盖范围外仍可观察变化，不能据此确认跨姿态精度。

- **隔离预览**使用已部署的 C++ 净力程序、当前双腕实时数据和本轮只读复核零偏。临时实例运行在 localhost 域 199 的独立节点名下，使用 profile、50 Hz 和原始辅助话题。它不向运控发布，不下发命令，退出时回收临时实例和临时配置。查看工具使用普通用户 CPU 分区，不占用生产 CPU27。
- **正式节点**模式在域 77 申请双腕租约并续约，接收 `/la77_net_wrench/{left,right}/external_wrench` 和有效标志。原始值从 Runtime-LOG 按采样时间配对，不依赖正式节点打开辅助话题。服务未启动时明确报错，不切换来源。查看器不发清零命令。关闭后仅释放自己的租约。

预览读取部署目录私有的 `recordings/view-settings.json`，其中 `profile` 是已有双 A10 模型目录，`runtime` 是现场运行模型文件，`review` 指向 [独立复核目录](CONTACT_TEST.md)。也可通过 `--profile`、`--runtime`、`--review` 指定。预览校验开机标识、数据源、模型和零偏时效，重启、换源或采集起始满 90 分钟后停止使用该零偏。该文件和现场数据不入库。

在 [隔离测试环境](CONTACT_TEST.md) 下可运行 `python3 -B tests/view_wrench_smoke.py "$TEST_A10_PROFILE"`，验证正式节点未开启辅助话题时的同帧配对与续约。
