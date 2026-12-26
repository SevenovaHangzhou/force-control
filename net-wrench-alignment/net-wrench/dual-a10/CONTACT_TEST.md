# 双腕净力和贴合链路验证

## 现场只读检查

先看 [运控接收与订阅核对](LA77_双臂贴合判断节点_ROS2运控通信接口.md)。参数为 `false` 时预期没有贴合消息，常驻订阅端仍应可见。需在运行运控的 ROS 域检查，避免把另一个节点的六维力订阅当成贴合订阅。

双腕 A10 空载、静止、无外部接触、软管固定且传感器预热完成后，可使用只读工具估计本轮零偏。要求已加载本包、生产 ROS 域和已核对的 A10 模型。输出父目录须已存在。

```bash
python3 -B tools/review_session_zero.py "$A10_PROFILE" "$RUNTIME_URDF" "$OUTPUT_PARENT" \
    --confirmed-unloaded-stationary-warm
```

工具仅从 Runtime-LOG 读取新帧。沿用 `tools/prepare_a10.py` 的静止、噪声和计数检查。前 4 秒以原始值减工具重力和重力矩取均值，间隔 1 秒，再用 3 秒同姿态独立样本计算残余合力 RMS、P99 和峰值。旧配置仅提供已匹配的机械模型，不使用历史零偏。输出 `zero-review-*/raw.npz` 和 `review.json`，仅用于复核，不安装标定，不代表其他姿态精度。双 A10 的 profile 启动时会自动生成并复核独立的内存零偏，见[启动采零](README.md#启动采零)。

## 隔离回环

加载已构建版本后，用 `python3 -B tests/replay_startup_zero.py "$A10_PROFILE" "$REVIEW_FOLDER"` 离线复算历史静止记录。这一步不读取现场共享内存。下方 `startup_zero_smoke.py` 检查延迟上线、采零前禁止申请、同源断流恢复、旧租约作废和换源重新采零。

在已构建的 dual-a10 目录中，指定安装前缀的父目录和仅用于测试的双腕 A10 模型目录。回环使用临时合成共享内存及 `contact.yaml` 中的 10 N 双阈值、40 ms 均值和 50 ms 确认。检查运控空闲订阅、净力租约、压向、反向、横向、左右臂结果、单腕断流、接收超时、停止释放和重新触发。仅在独占的本机测试域运行。

```bash
source "$LA77_BUILD_ROOT/install/setup.bash"
unset FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE ROS_DISCOVERY_SERVER CYCLONEDDS_URI
export LA77_BUILD_ROOT ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=199 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python3 -B tests/test_observation_tools.py -v
python3 -Bu tests/startup_zero_smoke.py "$TEST_A10_PROFILE"
python3 -Bu tests/startup_zero_smoke.py "$TEST_A10_PROFILE" --backend numpy
python3 -Bu tests/ipc_contact_loopback.py "$TEST_A10_PROFILE"
# 可选。载入复核目录，使用零偏估计结束后的独立静止数据验证空载状态
python3 -Bu tests/ipc_contact_loopback.py "$TEST_A10_PROFILE" --review "$REVIEW_FOLDER"
```

回放使用 0.5 秒独立记录预热租约，随后按 1 kHz 重放 5 秒复核段。保留传感器计数、原始值和关节数据，更新时间戳以验证实时收发。150 ms 仅用于模拟接收超时。`test_contact_backends.py` 单独用不同阈值 4 N、8 N 验证两种姿态下的模式选择。该测试用例的自定义阈值不代表生产配置。
