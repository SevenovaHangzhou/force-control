# 双 A10 净力与 RPZ 的统一准入

适用范围为默认分进程入口的 C++ 净力服务和 Python RPZ 适配器。净力节点只发布数据，不写 Rolling、使能或泵阀。更换算法需重启净力服务，在无接触条件下建立新会话。Python 参考实现、短窗算法及未复核的 D 仅用于观察。

## 物理模型与 D

每腕独立使用 A10 装配资料。g 是当前传感器坐标系内的重力加速度，m 是测力面下游工具质量，c 是该工具质心相对传感器原点的向量。传感器坐标系、质量和质心来自对应侧标定，不直接使用整段 link7 惯性质量。

| 策略 | 扣除的三轴力 | 扣除的三轴力矩 |
|---|---|---|
| profile，physical | m g + bF | (m c) × g + bT |
| D，原生启动采零 | 基于 g 和 J5–J7 正余弦的冻结回归值 + bD | 同上 |

零偏来自本次空载估计，RPZ 的接触前 0.2 s 窗口只检查稳定性。两种算法均未扣除运动惯性。原生 D 仍要加载 physical 标定，不能删掉质量、质心和对应覆盖文件。

## 统一规则 la77.net.v1

1. 启动前确认双腕预热、静止、空载、无接触、管线自然和泵阀关闭。首次和换源时双腕同步估计 5 s、间隔 1 s、独立复核 2 s。任一腕超出本臂标定限值，整轮不生效。会话零偏 90 分钟到期。常驻发布不要求读者申请租约。
2. 检查两侧序列号、A10、工具参考系、模型摘要、标定 ID 和数据源。calibration_id 与 RPZ 渲染配置均取 assembly_id。algorithm_id 用于区分解算版本。automatic_tare 仅说明启动采零方式。启动后禁止用单侧短窗覆盖双腕会话。
3. 姿态用 17 维特征 [g/9.80665, sin(q), cos(q)] 及未折返的七轴角检查。D 要求同一 A10 锚点同时满足特征半径和最大关节距离。锚点约束物理模型适用范围，不代表 D 全域实测精度。
4. D 还需满足 ‖预测空载力D − 预测空载力physical‖ ≤ 本臂 limits.force_N。两边各计入本次会话参考。这里只比较预测值，不把压箱力误作模型差异。沿用本臂残差限值作为初始一致性阈值，待真实独立姿态复核。超限报 D_MODEL_DISAGREEMENT。诊断提供 model_disagreement_N 和 model_agreement_limit_N。
5. RPZ 仅接受唯一发布者。诊断年龄 ≤1.5 s，源样本及实际净力帧年龄分别校验 ≤30 ms，source_valid 新鲜且为真。默认模式检查 READY、net_valid、zero_valid、data_fresh、tool_model_matched、pose_verified、algorithm_qualified、closed_loop_eligible、coverage_supported 以及 observation_only=False。低速 RPZ 贴合配置显式设置 `admission.static_rpz_closed_loop=true` 后，允许 physical 的 `static_only=True` 通过启动门禁，保留 READY、零偏有效、A10、模型和标定匹配、源样本新鲜、source_valid、唯一发布者等硬门禁；pose_verified、coverage_supported、algorithm_qualified 和 closed_loop_eligible 只作为诊断信息，不再阻断该 RPZ 专用模式。此模式不把这些诊断字段改成真，也不宣称动态/惯性补偿。换源或变更算法使原会话失效。旧无版本消息仍按原物理模型规则处理。
6. 新版数据准入不会自动启动机器人。使用前先在隔离域验证实际 D 系数、独立姿态净力与触碰方向，确认无执行权冲突后再单独做受控闭环验收。

## 复核记录

ROS 2 Humble 本机隔离域、合成 Runtime-LOG。C++ 节点编译通过，D 使用合成回归系数，profile 使用本地 A10 标定。两路均验证零租约出流与 RPZ 输入校验，模拟左臂越界时只撤销左臂覆盖。另用 profile 检查短时断流恢复和换源重采。未执行实机运动、真空或真实 D 模型精度验收。

- [RPZ 输入与拒绝用例](../../test_net_input.py)
- [C++ 覆盖边界和外力保留测试](../../../net-wrench/dual-a10/tests/test_d_rpz.cpp)
- [启动和换源测试](../../../net-wrench/dual-a10/tests/startup_zero_smoke.py)

在 dual-a10 目录执行 C++ 离线检查，需要 C++17 与 yaml-cpp。

~~~bash
n=src/la77_net_wrench/native
g++ -std=c++17 -O2 -I"$n" tests/test_d_rpz.cpp "$n/pipeline.cpp" -lyaml-cpp -o /tmp/test_d_rpz
/tmp/test_d_rpz
~~~
