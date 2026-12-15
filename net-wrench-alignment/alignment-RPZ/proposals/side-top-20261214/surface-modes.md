# 箱面模式契约

`surface_mode` 是节点顶层字符串参数，值只能是 `horizontal_side` 或 `top_suction`。旧参数未给出此字段时保持 `horizontal_side`。不支持 `auto`，配置后冻结。

| 约束 | 水平侧吸 | 箱顶顶吸 |
|---|---|---|
| `forward.axis_reference` | 指向箱面的水平单位向量 | 指向箱顶的竖直向下单位向量 |
| 与 `forward.up_reference` 的关系 | 点积为 0 | 点积为 -1 |
| 低压时所需动作 | 水平靠近 | 向下压紧 |
| 高压时所需动作 | 水平退回 | 向上卸压 |
| Roll/Pitch | 吸盘局部 x/y 轴 | 吸盘局部 x/y 轴 |

校验使用 1e-6 数值容差。这是单位向量和坐标关系容差，不是实物姿态验收容差。配置校验不证明吸盘当前已经面向所选箱面。

## 力与位移

净力从输入传感器原点变换到吸盘中心后：

```text
P = forward.force_sign * dot(n, R_reference_cup * F_cup)
e = target_force_n - lowpass(P)
v = gain_m_per_n_s * deadzone(e, force_deadband_n)
Δp = n * constrained(v * dt)
R_target = R_actual * Ry(ΔPitch) * Rx(ΔRoll)
```

压缩力约定为正，增益符号必须经过实物核对，使低压时接近、高压时退回。`policy.axial_force_sign` 控制局部吸盘 Fz 的接触判据；`forward.force_sign` 控制参考系法向投影压力。两者用途不同，不能从模式名猜测符号。

法向固定在 `reference_frame`，不会随吸盘 Roll/Pitch 修正漂移。箱面倾斜等其他法向场景不属于这两种模式，不应伪装为顶吸。

## 模式与流程分离

模式由任务端根据箱面和接近方向显式指定；姿态/力趋势可以辅助诊断，不能仅靠某一瞬间 Fz 大小判定侧吸、顶吸或吸牢。

本次未新增吸附成功识别、泵振动识别或载荷估计。泵振动、接触、密封和提箱需要分阶段定义判据；不能用一个通用阈值覆盖全部过程。

进入提箱/搬运前退出当前 RPZ 恒压会话。顶吸提箱的竖直力包含箱重，继续使用箱面压力误差会产生不适当的运动请求。退出和下游在途命令处理由任务端协调。

## 状态与适配

`~/status` 增加以下键，既有 topic、单位及字段保持兼容：

- `surface_mode`
- `pressure_axis_reference_x/y/z`

流适配器核对配置与状态的模式、法向一致。新顶吸模式必须带这两个信息；旧无模式诊断仅在侧吸兼容路径接受。模式/法向不匹配时不生成运动建议。

配置变更需停止会话并处理下游命令，再经过 deactivate → cleanup → configure → activate。旧会话和旧建议不能带到另一种模式。
