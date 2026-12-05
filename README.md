# RoverStudio_Jlu

当前工程根目录：`C:\Users\www61\OneDrive\JLU\pycharm_code\RoverStudio_Jlu`。

STM32 固件在 `car/`，上位机脚本在根目录。最新状态见 [CODEX_HANDOFF.md](CODEX_HANDOFF.md)，后续会话记录见 [docs/SESSION_LOG.md](docs/SESSION_LOG.md)。旧 `Desktop\Hao` 不再是开发入口，迁移前固件保存在 `diagnostics/firmware_legacy_20261205/`。

## 构建和运行

```powershell
# 根目录执行；工程附带运行工具链，无需 MSVC/cl.exe。
powershell.exe -NoProfile -ExecutionPolicy Bypass -File car/scripts/build.ps1 -Preset debug
powershell.exe -NoProfile -ExecutionPolicy Bypass -File car/scripts/build.ps1 -Preset release

# 上位机界面（本机已安装 common 环境）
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
- 协议和单位见 [CAN_SDO反馈协议.md](CAN_SDO反馈协议.md)。查询频率是调度目标；离线、超时、SDO abort 会降低实际完成率，报文带有效性/新鲜度及原始值。

## 二次开发入口

| 需要修改 | 文件 |
|---|---|
| 节点、轮序、方向、减速比、PDO 控制 | `car/BALANCE/can_vehicle.c/.h` |
| SDO 对象、周期、超时和查询 | `car/BALANCE/can_sdo_objects.def`、`can_sdo.c/.h` |
| CAN 通用任务与收发队列 | `car/HARDWARE/can.c/.h` |
| 串口回传封装 | `car/HARDWARE/can_telemetry.c/.h` |
| 串口 DMA | `car/HARDWARE/uart_telemetry.c/.h` |
| 上位机 SDO 解码 | `can_sdo_feedback.py`、`protocol/motor_sdo_objects.json` |
| 上位机控制、显示 | `chassis_control.py`、`chassis_control_gui.py` |
| 编译、下载与回归 | `car/scripts/`、根目录 `tests/` |

原 C 文件多为 GBK，修改时保留编码；Python、JSON 与新文档为 UTF-8。新增任务请遵循 `AGENTS.md`，将本轮需求和验证结果更新到项目文档。

当前验证：三种 ARM 构建通过，11 个固件原生脚本共 314 项独立检查通过（SDO 禁用用例另重复 5 次），Python 全量 138 项通过。真实 C 压缩向量也已由 Python 跨语言解码；稀疏测试样本组合包为 124 字节，实际压缩率随测量内容变化。原生回归默认使用本机 MATLAB 自带 Clang/LLD，可用 CLANG/LLD 环境变量指定其他安装；GUI 测试在 offscreen 模式执行。新固件尚未烧录，当前没有实机采样或频率测量结果。
