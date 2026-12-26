# Yomk Web Console

这是 18130 的独立网页控制网关。浏览器只连接 HTTP/WebSocket，网关再通过 ROS 2 Action 访问
'robot_cartesian_motion'。浏览器不连接 DDS，也不拥有控制器切换、使能、复位或直接发布权限。

网页视觉层使用预编译的 ALFA Sass token。ALFA 只是构建期和视觉依赖，YomkServer 只负责受控
'/Cartesian/command' 与 '/Cartesian/snapshot' 服务，业务通信仍由网关完成。YomkGraph 的只读快照
入口是 '/api/graph/snapshot'，可由外部采集器接管，不把浏览器变成通用 Yomk 调用器。

## 启动

需要先 source ROS 2 和已经构建的本地 ROS workspace。YOMK_PYTHONPATH 指向匹配的 YomkServerPy
安装目录。启动脚本只启动本地进程，默认将网页网关进程绑定到 CPU 27。不切换控制模式，不使能，不复位，也不发送目标。
如需使用其他 CPU，启动前设置 `FORCE_CONTROL_CPU`。

    cd /path/to/force-control
    source /opt/ros/humble/setup.bash
    export COLCON_WS=/path/to/colcon_ws
    # 如果使用 --install-base，则设置 COLCON_INSTALL=/path/to/install
    export YOMK_PYTHONPATH=/path/to/yomkserverpy/install
    bash "Cartesian Motion Node/scripts/start_cartesian_node.sh" /path/to/site/cartesian-motion.yaml
    bash "Cartesian Motion Node/scripts/start_yomk_web.sh" --host 127.0.0.1 --port 18130

网页地址为 http://127.0.0.1:18130/jog。如果 YOMK_PYTHONPATH 未设置，网关会在启动时
明确失败。实机配置必须由现场维护者提供，示例配置中的 TCP 连杆和规划基座不能直接用于实机。

## 换臂和连续目标

先获取控制权，再切换机械臂。页面按网关确认的选臂状态刷新 TCP 标记和绝对目标输入框。
运动或停车确认中不允许换臂或追加目标。绝对目标请求必须明确携带与网关一致的 `arm`。
相对方向按键在网关用所选臂的当前反馈生成 5 mm 绝对目标并保持姿态，不读取上次编辑的目标。
需要指定与节点一致的 `--jog-config`，提供时间戳和完整的 15 轴位置反馈。
反馈超过 200 ms、数据不全或基座与 TCP 未就绪时，禁用相对移动。

保持网页可见或当前网页正在执行运动时，页面每秒通过已有心跳续租。
空闲页面切到后台后停止续租，原有 3 秒超时仍然有效。重新进入页面若已失去控制权，需要重新获取。
释放或断开会取消本网页尚未完成的请求。网关不会自动重发或排队。

## TCP 加速度余量

页面以当前选择的机械臂展示两种数据。规划余量用配置上限减去反馈时刻的规划参考值，
单位为 mm/s² 和 °/s²。关节包络最小余量按实测位置、速度和运行关节限值计算，
显示约束较紧的基座方向和关节编号。各方向仅能独立解读，这些数据用于诊断，
不会改变控制权限和实际运动限值。

诊断由 ROS 节点通过 `/cartesian_motion/acceleration` 发送，网关加入已有状态推送。
网关超过 0.6 秒未收到诊断，或浏览器超过 1 秒未收到状态时隐藏旧数值。
最近规划展示整段轨迹的线加速度和角加速度估计上界。短动作的瞬时峰值可能落在两次采样之间。
Rolling 一行显示节点从开始执行到发出首窗的时间、单窗最长准备时间、发送前最小接缝提前量与运行要求。
这些时间不包含控制器接收和电机响应。双臂同步目标共用发送统计，单臂目标按所选臂保留最近一次记录。
TCP XYZ 空间限幅仍在停稳后刷新，与加速度旁路估算相互独立。

## 运行边界

节点启动时只做只读发现。只有网页获取本地网关控制权并发送绝对 TCP 目标后，才会执行 Mink
检查并通过官方 RollingSender 发布。发现 JTC 已激活、Rolling 未激活、反馈过期、使能状态未知、
模型或 15 轴参数改变、发布者数量不为 1 时，目标被拒绝。网页退出会停止并释放本地租约，节点
不会替网页自动切换控制器。

MoveCartesian.action 是独立 ROS 入口。它同样不允许排队和抢占，适合被其他受控 API 调用。
MoveDualCartesian.action 是双臂同步入口。它启动两个独立规划线程，二者使用同一反馈快照，
随后由节点合并完整 15 轴 Rolling 窗口并统一做碰撞复核。双臂入口和单臂入口共用一个执行锁。
直接给 Rolling 发送消息的程序需要遵守现场的唯一发布者和控制权规则。

## ALFA 构建

alfa.scss 只引入 ALFA 的 Sass mixin 并生成 public/alfa-tokens.css。运行时网页不加载远程
资源，生产网页也不需要把 ALFA 加入 Yomk 核心依赖。

    bash "Cartesian Motion Node/scripts/build_alfa_css.sh"

## 浏览器显示网格

`build_display_mesh.py` 只在离线制作显示包时使用，需要 NumPy 和 fast-simplification。
传入原始 `robot_description` XML 的路径 `--urdf` 和对应机器人描述包目录 `--package`。
脚本仅处理 visual 下的二进制 STL，逐件检查包围盒，默认将结果写入已忽略的
`public/display/v1-<URDF_SHA256>.bin`。更新网格时即使 XML 不变也需要重新构建。
浏览器仍使用网关返回的 URDF 和关节状态，按模型摘要加载显示包并核对网格路径。
包缺失、格式错误、模型摘要不匹配或浏览器不能解压时，保留原始网格加载路径。

显示包只供渲染，不能用作定位、碰撞或运动规划输入。无需更改 ROS 依赖。
