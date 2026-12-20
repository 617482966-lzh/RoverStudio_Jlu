# RoverStudio_Jlu

当前工程根目录：`C:\Users\www61\OneDrive\JLU\pycharm_code\RoverStudio_Jlu`。

STM32 固件在 `car/`，上位机脚本在根目录。最新状态见 [CODEX_HANDOFF.md](CODEX_HANDOFF.md)，后续会话记录见 [docs/SESSION_LOG.md](docs/SESSION_LOG.md)。旧 `Desktop\Hao` 不再是开发入口，迁移前固件保存在 `diagnostics/firmware_legacy_20261205/`。

文档已按协议、使用说明、数据参考和历史资料分类，见[文档导航](docs/README.md)。诊断证据按批次/用途整理；双击`organize_files.cmd`可自动分类新增诊断文件，默认预览、命令行使用和原路径查找见[目录与归档说明](docs/guides/目录与归档说明.md)。

## 构建和运行

```powershell
# 根目录执行；工程附带运行工具链，无需 MSVC/cl.exe。
powershell.exe -NoProfile -ExecutionPolicy Bypass -File car/scripts/build.ps1 -Preset debug
powershell.exe -NoProfile -ExecutionPolicy Bypass -File car/scripts/build.ps1 -Preset release

# 融合总控界面（整合车辆底盘与贯入剪切仪；双击 run_fusion_gui.cmd 也可直接启动）
& C:\Users\www61\anaconda3\envs\common\python.exe fusion_control\main.py

# 眼在手上（装法 A）桌面交互工作台 GUI 与手眼标定套件（双击 run_hand_eye_gui.cmd 也可启动；详见 hand_eye_calibration/README.md）
& C:\Users\www61\anaconda3\envs\common\python.exe hand_eye_calibration\gui_app.py
& C:\Users\www61\anaconda3\envs\common\python.exe -m unittest discover -s hand_eye_calibration/tests -v

# 仅底盘上位机界面（本机已安装 common 环境）
& C:\Users\www61\anaconda3\envs\common\python.exe chassis_control_gui.py

# 固件原生回归 + 上位机离线测试，不打开串口
powershell.exe -NoProfile -ExecutionPolicy Bypass -File car/scripts/run-regressions.ps1 -IncludeHost
```

固件产物：`car/build/debug/firmware.hex`、`car/build/release/firmware.hex`。

在 VS Code 打开本目录，Ctrl+Shift+B 执行构建后直接下载运行，F5 执行下载并调试。单纯构建请选择 `Build firmware (Debug)` 任务。烧录/实车动作不是软件测试的一部分。

## 电机链路

- 控制：50 Hz PDO 最新命令批次，车辆协议独立在 `car/BALANCE/can_vehicle.c`。
- 监控：SDO 只读上传，四节点分别串行、节点之间并行；12 个动态对象以 10 Hz 为目标，35 个慢对象轮询。
- 上位机：10 Hz 发布原 24 字节底盘帧和一个变长 E4 无损压缩监测帧；E4 完整包含 E2 动态与 E3 对象详情，三路 UART DMA 并发发送。组合最大 367 字节，压缩无收益自动回退原始编码。
- 索引/宽度/符号定义：`car/BALANCE/can_sdo_objects.def`；修改后运行 `python car/scripts/export-sdo-objects.py` 更新上位机 JSON。
- 协议和单位见 [docs/protocols/CAN_SDO反馈协议.md](docs/protocols/CAN_SDO反馈协议.md)。查询频率是调度目标；离线、超时、SDO abort 会降低实际完成率，报文带有效性/新鲜度及原始值。

## 二次开发入口

| 需要修改 | 文件 |
|---|---|
| 节点、轮序、方向、减速比、PDO 控制 | `car/BALANCE/can_vehicle.c/.h` |
| SDO 对象、周期、超时和查询 | `car/BALANCE/can_sdo_objects.def`、`can_sdo.c/.h` |
| CAN 通用任务与收发队列 | `car/HARDWARE/can.c/.h` |
| 串口回传封装 | `car/HARDWARE/can_telemetry.c/.h` |
| 串口 DMA | `car/HARDWARE/uart_telemetry.c/.h` |
| 上位机 SDO 解码与高精度车速 | `can_sdo_feedback.py`、`protocol/motor_sdo_objects.json` |
| 上位机控制、显示与诊断 | `chassis_control.py`、`chassis_control_gui.py`、`chassis_diagnostic.py`、`chassis_motion_test.py`、`fusion_control/`、`hand_eye_calibration/` |
| 编译、下载与回归 | `car/scripts/`、根目录 `tests/` |

原 C 文件多为 GBK，修改时保留编码；Python、JSON 与新文档为 UTF-8。新增任务请遵循 `AGENTS.md`，将本轮需求和验证结果更新到项目文档。

当前验证：三种ARM构建通过，13个固件脚本共390项独立检查通过，Python全量138项通过。已修正RPDO3 DLC7和CAN轮询公平性，兼容足量精简SDO回复；修复版已实际下载校验，用户确认车辆恢复动作，四节点SDO静态数据已读出。真实C压缩向量也已由Python对拍，稀疏样本组合124字节；实际采样率和物理单位校准仍待测量。原生回归使用本机Clang/LLD（可设置CLANG/LLD），GUI测试为offscreen模拟。证据与日志见CODEX_HANDOFF和diagnostics。

最新全工程上位机统一同步（2026-12-19）：四驱等效轮径 `Hao_WheelDiameter = 0.15 m`、`0.1 rpm` 四轮 SDO 速度合成分辨率增强（自动消除 `24B X_speed short 1 mm/s` 低速截断、缺帧/过期/反号自动回退，统一由 `can_sdo_feedback.resolve_chassis_velocity()` 供 `ControlSession`、`fusion_control/`、`chassis_control_gui.py`、`chassis_diagnostic.py`、`chassis_motion_test.py` 与 `hand_eye_calibration/` 复用）及 `fusion_control/d455f_imu.py` RealSense `0x8007001f` 自动重试已完成并全部通过离线回归（`13 C + 47 SDO + 144 root + 15 fusion + 18 pen + 34 hand_eye_calibration`）。
