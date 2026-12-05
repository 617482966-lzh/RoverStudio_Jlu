# RoverStudio_Jlu 当前交接

更新日期：2026-12-05（Asia/Shanghai）。本目录是唯一继续开发的工程根目录。

## 当前需求与工作位置

用户要求统一保存所有相关代码和此后会话记录，并改为“PDO 控制 + SDO 监控”，10 Hz 返回电流、实际速度、位置等尽可能多的电机信息。

- 最新 STM32 固件：`car/`，现在直接在此修改、构建；不要再修改 Desktop\Hao。
- 上位机：根目录 Python 脚本及 `tests/`。
- 手册和固件工具链：`car/YZ-AIM_canopen用户手册_v1_66（出线版).pdf`、`car/.tools/`。
- 对象目录：`car/BALANCE/can_sdo_objects.def`，上位机元数据：`protocol/motor_sdo_objects.json`。
- 前一份 car 已完整移至 `diagnostics/firmware_legacy_20261205/`；没有搬用旧 build/OBJ/HEX 缓存。
- 历史交接：`docs/archive/CODEX_HANDOFF_20261204.md`，其中 Desktop\Hao 路径、PDO 监控方案和当时测试计数只作历史参考。
- 本轮及后续对话需求/结果按轮追加到 `docs/SESSION_LOG.md`；遵循根 `AGENTS.md`。

## 最新任务：无损压缩回传（2026-12-05）

用户要求自行将电机数据压缩进上位机回传报文，并提供四轮“等待 SDO”的界面截图。已将重复的 E1/E2/E3 默认发送改为：原 24 字节底盘帧 + 一个 E4 无损压缩监测帧。

E4 保留完整 E2 动态和 E3 对象详情，RLE8 压缩无收益时回退原始编码；不量化、不截断原始值，10Hz 与 PDO/SDO 分工不变。组合包最大 367 字节（原 408），常见测量内容可进一步缩短。上位机同步解压并复用原字段解码。

本轮三种 ARM 构建、314 项固件独立检查和 138 项 Python 测试均通过。真实生产 C 编码向量（100字节E4，组合124字节）由Python完整还原为两份原始监测数据，样本比原408字节减少约69.6%。原始界面截图只能证明尚未显示监测数据，不能据此断言电机是否真实离线；GUI已补充具体诊断。

## 当前已完成版本

- PDO 运动控制和原 11 字节串口控制帧保留。
- 四节点 SDO 只读请求通过 CAN 任务低优先级队列发送，按节点独立等待响应；不通过 SDO 改写电机配置或控制字。
- 每电机 12 个动态对象以 10 Hz 为查询目标：位置、实际速度、电流、状态字、报警、电压、温度、PWM、输入状态、工作模式、目标速度、目标位置。
- 另 35 个身份/配置对象每周期轮询一个，支持的情况下约 3.5 秒一轮，不把缓存重复发布说成静态对象也已完成 10 Hz 采样。
- 串口发布周期为 100 ms：24 字节底盘帧 + 变长 E4；E4 无损封装完整 E2/E3，保留旧 E1/E2/E3 的封装函数和解码兼容。
- 三路串口统一 DMA 并发发送实际长度，组合最大 367 字节（原408），任务不再逐字节等待 TXE。
- 已验证 SDO 实际位置/速度经 Balance 接入底盘反馈，PDO 回报不再作为四驱监测来源；该验证是生产代码软件路径测试。
- 根目录 `can_sdo_feedback.py` 和公共串口分帧器处理 E4、标准帧与旧 E1/E2/E3 混流。界面复用同一串口被动接收，四轮监测表区分无回传、无监测、未就绪、不支持、过期与有效0；原运动租约与停止逻辑保留。

## 验证状态

当前 Debug、Release、`ENABLE_CAN_VEHICLE=OFF` 三种 ARM 构建通过。11 个固件原生脚本共 314 项独立检查通过，SDO 关闭用例另重复 5 次；Python 全量 138 项通过。包括真实 SDO 引擎到 Balance、无损 E4、内外 CRC、RLE 边界/原始回退、DMA、跨语言对拍、E4到GUI的完整解码链路及原运动控制回归。

Debug 占用 Flash 90788 B、RAM 58720 B；Release Flash 91444 B、RAM 58704 B。原 OLED/USB 等旧代码仍有警告，不是零警告构建。新固件仍面向 STM32F407VE 的 512 KiB Flash。

最新日志：`diagnostics/compact-build-debug.log`、`compact-build-release.log`、`compact-build-disabled.log`、`compact-all-regressions.log`。验证摘要为 `diagnostics/compact_validation_summary.json`；旧sdo摘要及压缩前文档归档保留。界面预览为 `diagnostics/sdo_compact_monitor_preview.png`，模拟样本未连接真实串口；跨语言向量存于 `protocol/fixtures/`。

尚未烧录本轮新固件，尚未实际测量 SDO 查询完成率、电机转速、电流或串口数据。现场需核对节点地址、真实回包、单位/方向及实际更新周期。

## 构建与下载

从根目录运行：

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File car/scripts/build.ps1 -Preset debug
powershell.exe -NoProfile -ExecutionPolicy Bypass -File car/scripts/build.ps1 -Preset release
```

新产物在 `car/build/debug/firmware.hex` 和 `car/build/release/firmware.hex`。根目录 VS Code 任务已指向 car；Ctrl+Shift+B 是构建后直接下载运行，F5 为调试停在 main。

原始 C 文件多为 GBK/CP936，编辑须保留编码。新增独立文件为 ASCII/UTF-8。详细历史回归根因保存在归档交接中。

## 关键实现和下一步

- 节点/方向/减速比：`car/BALANCE/can_vehicle.c/.h`，A/B/C/D 对应 1/3/2/4，减速比沿用 8。
- SDO 引擎和目录：`car/BALANCE/can_sdo.c/.h`、`can_sdo_objects.def`。只发 CS40，匹配 580+node 响应；20 ms 超时、80 ms 隔离、5 秒 unsupported 重探。12 动态+35 慢对象。
- SDO 明确单位：速度 raw/10 rpm、电流 raw/2000 A、电压 raw/327 V；位置保留编码器计数。实际位宽保存在回传中。单位、轮周、减速比、方向以及单圈/多圈仍需实机核验。
- `CAN_Vehicle_ReadFeedback()` 读取 SDO 缓存，当前 FourWheel_Car 用实际轮速。旧阿克曼 381/382 和 187/188 兼容分支仍在，但该布局尚未完成新的实机核对；不将其当作四驱 SDO 的验证结果。
- 数据封装：`car/HARDWARE/can_telemetry.c/.h`；DMA：`uart_telemetry.c/.h`，DMA2S7、DMA1S3、DMA1S7，Channel4，显式 IRQ6。串口发布 10 Hz，不再轮询 TXE 发送整个监测包。
- 诊断：`CanSdoDiagnostics`、`UartTelemetryDiagnostics[3]`、`Can1Diagnostics`、`SystemFault`、`UsbPs2Diagnostics`。
- 原回归 PS2/OLED 的 CAN IRQ 优先级 0 根因及修复保持；本次没有关闭 FreeRTOS assert，也没有撤销串口/遥控输入队列架构。
- 下一步下载本目录新 HEX。若 GUI 有合法底盘帧却无监测，先核对固件版本；若已有监测节点却数据未就绪，再检查 CAN 节点/波特率/SDO 回包。实测采样率、单位和方向，验证断开节点时其他节点仍刷新。

## 后续 Codex 提示

> 请读取 AGENTS.md、CODEX_HANDOFF.md、CAN_SDO反馈协议.md 和 docs/SESSION_LOG.md，继续在本项目 car/ 开发。控制PDO、监控SDO；12动态目标10Hz，35对象低频轮询；串口10Hz发24字节+E4无损压缩监测（最大组合367）。三种ARM构建、314项固件独立检查和138项Python测试通过，但未烧录。C到Python压缩黄金向量已对拍，GUI有具体等待诊断。请继续实机联调并记录；同步对象JSON、协议和会话记录，不改Desktop\Hao或旧归档。
