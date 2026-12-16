# fixed-p/2 联调候选 · 2026-12-16

[架构图、代码索引及部署参数](../return-to-p.md) · [ROS 2 对接表](../../../运控与RPZ导纳_ROS2接口对接说明.md)

## Git 差异

| 比较范围 | 核对结果 | 本版处理 |
|---|---|---|
| [d0d986b 到 76def5a](https://github.com/SevenovaHangzhou/force-control/compare/d0d986b...76def5a) | 23 个文件，824 行新增、46 行删除。引入 AcceptedPath、ReverseSource、吸附屏障、回程监测及整条轨迹审批 | 替换倒序轨迹源。保留吸附屏障、监测和校验，停稳锚点来自最后确认窗口 |
| [76def5a 到 34afc2e](https://github.com/SevenovaHangzhou/force-control/compare/76def5a...34afc2e) | 固定周期 Rolling 更新及发出前时限检查 | 保留 CurrentStream 和 CycleClock |
| [34afc2e 到 1aa16e3](https://github.com/SevenovaHangzhou/force-control/compare/34afc2e...1aa16e3) | 双 A10 共进程建议桥、净力及 RPZ 组合 | 不更改净力算法和标定 |
| [1aa16e3 到 63f9233](https://github.com/SevenovaHangzhou/force-control/compare/1aa16e3...63f9233) | ROS 2 联调版 1.0，描述旧回程 | 新协议保留话题前缀，扩充消息关联键和期限，新增两个搬运预规划话题 |
| 63f9233 到本版 | 固定 P，按载荷重新安排脱离和构型恢复 | RPZ 与运控并行，运控在 P 停稳前只计算。无旧接口降级 |

```bash
git diff d0d986b 76def5a -- net-wrench-alignment/alignment-RPZ
git diff 63f9233 HEAD -- net-wrench-alignment
```

## 迁移顺序

1. 同步同一提交的 python-overlay、模板、启动和录包脚本及原有 monitor_return 服务。先在隔离域准备策略，旧六字段策略不能启用新版。保留旧制品和策略以备整套回滚，不混用消息。
2. 运控先接入 MotionHandoff，按真实场景准备逐侧脱离向量、挂接模型和目的地，接好吸附来源、失吸和取消。任务端必须保证同一场景快照下预规划与回程审批可并发。实际抓取关系以 Q 为准。
3. 复核单发布者、时钟、模型、全轴顺序、统一租约、每侧启动配置和 CPU27 分区。现场未定义可靠吸附反馈或不能验证带箱包络时，不放行带载。
4. 试验按隔离消息、仿真带箱扫掠、现场单侧、双侧独立载荷推进。验证 Q 和 P 停稳、失吸中止、挂接或场景变化、计划过期、运控起点不匹配、交权失败和禁止二次回撤。按两个分支分别记录时间。

## 可复核的验证范围

Windows Python 3.12，使用本地归档的 integ_operator_web 对应 CurrentStream、Knot 与 validate_window。执行目录为 alignment-RPZ，先在 Python 搜索路径加入匹配的 integ_operator_web 源码包父目录。NumPy 和 SciPy 为必需依赖。

```bash
python3 -B verification/r2/offline_return.py -v
python3 -B verification/r2/test_return_to_p.py -v
```

第一条隔离测试 13 项通过，含单左、单右、双臂、15 轴保持、双路先后顺序、校验摘要、过期和撤销、不可达 IK、停稳及会话关闭。第二条为加载真实依赖的入口，本机缺少 ROS 2，直接运行会跳过依赖 ROS 的用例。必须复核跳过数量。隔离测试以替身承接 ROS 消息、前探依赖和网关，使用合成运动学和回执，未在实际工控机、真机模型或公司搬运规划器上验证。无吸附可靠性、碰撞安全、CPU27 时延或节拍收益的实机结论。
