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
