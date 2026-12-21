# 双臂贴合判断节点

la77_net_wrench 提供独立节点 /la77_contact_detector。节点只读取 /alfa_curobo_motion 的布尔参数 end_Cartesian_motion_is_running，在参数为 true 时申请双臂净力并发布判断结果。节点不订阅 RPZ、导纳状态、/motion/force/state 或气阀状态，也不负责开阀、真空确认和运动。

## 两种触发逻辑

通过启动时传入不同配置文件选择逻辑。两种逻辑都输出相同的 ROS 2 话题。

### 原版逻辑

配置文件为 contact.yaml，其中 trigger_logic 为 original。

- 每侧按原有 40 ms 滑动平均处理净力
- 自动模式使用基座力判断侧吸或顶吸
- 腕系要求 -Fz > hypot(Fx,Fy) 时才通过方向检查
- 合力严格大于侧吸或顶吸阈值，并连续 50 ms
- 当前侧吸和顶吸阈值均为 8 N

### 更新逻辑

配置文件为 contact-delta.yaml，其中 trigger_logic 为 delta。

- end_Cartesian_motion_is_running 变为 true 后，每侧建立一次 200 ms 参考窗
- 参考窗内的 40 ms 均值变化不得超过 8 N
- 参考值是三轴净力的逐轴中位数
- 计算三轴净力变化量 D = ||F - F_ref||
- D > 8 N 且连续 50 ms 才判定成功
- 不使用力矩、方向、压力、RPZ 状态或 P 点消息

## 输出接口

- /motion/contact/status
- /motion/contact/left/seated
- /motion/contact/right/seated

ContactStatus 每侧独立提供 valid、success 和净力源时间戳。

- valid=true, success=false 表示数据有效但尚未达到触发条件
- valid=true, success=true 表示当前侧达到贴合候选条件
- valid=false 表示本轮数据不能用于判断
- 运动参数变为 false 或运控服务失联时，节点清除结果并释放净力租约

## 启动

默认启动原版。

    bash start-contact.sh

启动更新逻辑。

    bash start-contact.sh "$PWD/contact-delta.yaml"

两份配置都属于冷配置，修改后需要重启判断节点。运行中可查看：

    ros2 topic echo /motion/contact/status
    ros2 param get /la77_contact_detector trigger_logic

运控根据对应侧的 *_valid && *_success 处理开阀。判断节点本身不操作气阀。贴合候选也不等于吸附成功，吸附确认仍由运控的真空流程负责。
