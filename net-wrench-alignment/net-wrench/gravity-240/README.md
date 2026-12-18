# LA77 双十吸嘴重力辨识 · 240 姿态一键入口

本目录保存 2026-12-18 的 `onekey240-direct-v1` 交付版。它依赖现场已有的双十吸嘴工具包 v1.0.4 和 v1.0.3 移入验算文件。所需版本见 [现场文件指纹](onekey240/site.sha256) 和 [移入配置校验](onekey240/field.py)。

## 本地打包

在本目录执行。将 `LA77_TARGET` 设置为现场提供的 SSH 用户名和主机地址，将 `LA77_HOSTNAME` 设置为工控机实际主机名。现场参数仅写入本地交付文件。输出文件已存在时请使用新的文件名。

```bash
python3 -B build_onekey240.py --target "$LA77_TARGET" --hostname "$LA77_HOSTNAME" --output LA77-240.sh
```

打包不会连接机器人。完整操作、停止与回退见 [现场说明](onekey240/README.md)。首次执行交付脚本时才安装独立目录。沿用已有运动接口与现场依赖，未打包设备标定档案。

## 版本核对

```bash
python3 -B onekey240/test_sequence.py
bash -n onekey240/go
bash -n launcher.sh.in
```

原桌面交付文件 SHA-256 为 `6c9e50d92cbb3d6d3d3528a0b83facd67b79aef52b6deab09912a7afcaaf57c1`。归档时间等元数据会影响外层文件哈希。使用原现场配置时，解包后的 SHA256SUMS 和全部文件内容应与原版一致。

[单段移入及后续扫描验算](onekey240/offline-proof.json)使用保存的起点和工控机依赖。新版未做真机运动验收。
