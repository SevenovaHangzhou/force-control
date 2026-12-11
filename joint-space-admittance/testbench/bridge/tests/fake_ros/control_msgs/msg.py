from types import SimpleNamespace


class DynamicJointState:
    pass


def make_msg(stamp_s, status_word=0x1250):
    """一帧假的 DynamicJointState：14 个臂关节（Rolling 顺序，右臂在前）+ 升降 + 一个无关的传感器条目 + 左右腕 LA77。"""
    names, values = [], []
    for side in ("right", "left"):
        for i in range(1, 8):
            ifs = {"position": 0.1 * i, "velocity": 0.0, "torque_permille": float(i), "status_word": float(status_word), "error_code": 0.0}
            if 3 <= i <= 6:
                ifs["sensor_torque_mnm"] = 1000.0 * i
            names.append(f"{side}_joint{i}")
            values.append(SimpleNamespace(interface_names=list(ifs), values=list(ifs.values())))
    names += ["updown", "left_wrist_ft"]
    values += [SimpleNamespace(interface_names=["position"], values=[-0.2]), SimpleNamespace(interface_names=["channel_1_raw"], values=[123.0])]
    # 腕部 LA77：接口名和顺序照工控机 URDF 的 ros2_control 段
    ft = ["channel_1_raw", "channel_2_raw", "channel_3_raw", "channel_4_raw", "channel_5_raw", "channel_6_raw", "status_code_raw", "sample_counter_raw", "temperature_raw"]
    for side, base in (("left", 100000.0), ("right", -200000.0)):
        names.append(f"{side}_wrist_force_sensor")
        values.append(SimpleNamespace(interface_names=list(ft), values=[base + 1000.0 * k for k in range(6)] + [0.0, 4242.0, 300.0]))
    m = DynamicJointState()
    m.joint_names, m.interface_values = names, values
    m.header = SimpleNamespace(stamp=SimpleNamespace(sec=int(stamp_s), nanosec=int((stamp_s % 1) * 1e9)))
    return m
