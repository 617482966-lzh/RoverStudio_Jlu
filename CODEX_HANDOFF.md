# RoverStudio_Jlu 当前交接

更新日期：2026-12-05（Asia/Shanghai）。本目录是唯一继续开发的工程根目录。

## 最新整理：文件分类与自动归档

本轮按用户要求分类移动66个文档/诊断文件。当前协议在`docs/protocols/`，GUI说明在`docs/guides/`，数据表在`docs/reference/`，历史文档在`docs/archive/`；文档入口为`docs/README.md`。运动/反馈证据在`diagnostics/runs/2026-12-05/motion/`和`feedback/`；历史诊断按serial/sdo/compact归档，预览图独立存放。

新增`scripts/organize_files.py`，默认预览、`--apply`执行、`--verify`核验；根目录`organize_files.cmd`为一键执行入口。66项清单及前后SHA-256在`diagnostics/manifests/organization-20261205-150340-770463.json`。历史证据不改内容，旧路径通过清单映射；当前文档已同步引用。重复预览0项，清单66项核验通过；Python138项、SDO47对象一致性校验和Debug CMake增量构建均通过。本轮未修改运行代码或烧录固件；`pen/`独立工程、固件/工具链/构建路径保持。

本轮按用户要求整理`docs/reference/当前可读数据清单.md`，列出整车反馈、每电机12项动态和35项慢速对象、界面显示范围、查询/发布周期及限制。仅核对代码并更新记录，未修改或烧录固件；运动和持续反馈恢复的实机结论保持上一轮记录。

## 当前需求与工作位置

用户要求统一保存所有相关代码和此后会话记录，并改为“PDO 控制 + SDO 监控”，10 Hz 返回电流、实际速度、位置等尽可能多的电机信息。

- 最新 STM32 固件：`car/`，现在直接在此修改、构建；不要再修改 Desktop\Hao。
- 上位机：根目录 Python 脚本及 `tests/`。
- 手册和固件工具链：`car/YZ-AIM_canopen用户手册_v1_66（出线版).pdf`、`car/.tools/`。
- 对象目录：`car/BALANCE/can_sdo_objects.def`，上位机元数据：`protocol/motor_sdo_objects.json`。
- 前一份 car 已完整移至 `diagnostics/firmware_legacy_20261205/`；没有搬用旧 build/OBJ/HEX 缓存。
- 历史交接：`docs/archive/CODEX_HANDOFF_20261204.md`，其中 Desktop\Hao 路径、PDO 监控方案和当时测试计数只作历史参考。
- 本轮及后续对话需求/结果按轮追加到 `docs/SESSION_LOG.md`；遵循根 `AGENTS.md`。

## 最新结果：运动和持续反馈均已恢复（2026-12-05）

用户报告运动时界面RX仅184字节、底盘/SDO均0帧。实板发现三路DMA submitted=5404、completed=0、errors=5404；SDO采集仍在运行，问题在UART DMA发送。已将DMA改为FIFO模式（quarter threshold），清除外设请求后装载/使能stream，再打开DMAT；新增last_error_flags保留硬件错误位。

修复Debug版已实际下载校验。后续实读三路均submitted=completed=1059、errors=0、SystemFault=0；用户确认：“已经有持续反馈，电机数据能显示”。运动控制与E4格式保持。本轮13套固件脚本390项独立检查、Python138项及三种ARM构建通过。最新记录为`diagnostics/runs/2026-12-05/feedback/feedback_validation_summary.json`和feedback-*日志；DMA预览/模拟不替代本轮实板计数。

## 上一阶段：车辆运动恢复

用户报告上位机TX增长但车不动。已只读确认主控接管UART3、Move_X及四轮Target=0.01m/s，非零命令已到CAN邮箱；板内执行代码却为旧Desktop\Hao版本。

本轮将RPDO3有效长度修正为7字节，修复latest批次反复重置游标导致末尾节点饥饿的问题，并把旧工作区构建/下载/调试入口重定向到canonical car。保留PDO控制、SDO只读监测和E4压缩。SDO上传兼容CS声明宽度对应的精简回复，拒绝不完整数据。

**已备份整片512KiB Flash，实际下载并校验新Debug固件、复位运行。用户随后明确确认：“车辆已经能动了”。** 助手没有发送非零运动指令；实际运动由用户操作上位机并确认。通过SWD读到四节点12个动态对象均有有效值，状态字均0x0437、报警均0；读取时处于静止，不能把该快照说成测得非零速度。

完整证据、构建/测试和烧录摘要见 `diagnostics/runs/2026-12-05/motion/motion_validation_summary.json`；原板完整备份为 `diagnostics/runs/2026-12-05/motion/motion-board-full-before-fix.bin`。当前验证为388项固件独立检查、138项Python测试及三种ARM构建通过。

## 当前传输格式：无损压缩回传

用户要求自行将电机数据压缩进上位机回传报文，并提供四轮“等待 SDO”的界面截图。已将重复的 E1/E2/E3 默认发送改为：原 24 字节底盘帧 + 一个 E4 无损压缩监测帧。

E4 保留完整 E2 动态和 E3 对象详情，RLE8 压缩无收益时回退原始编码；不量化、不截断原始值，10Hz 与 PDO/SDO 分工不变。组合包最大 367 字节（原 408），常见测量内容可进一步缩短。上位机同步解压并复用原字段解码。

压缩功能已通过C到Python黄金向量对拍（100字节E4，组合124字节），样本比原408字节减少约69.6%。原始界面截图只能证明尚未显示监测数据，不能据此断言电机是否真实离线；GUI已补充具体诊断。运动修复后的完整测试计数见下文。

## 当前已完成版本

- PDO运动控制和原11字节串口控制帧保留；RPDO3为控制字16位+模式8位+目标速度32位，DLC=7，本地缓冲末尾第8字节只作填充。
- 四节点 SDO 只读请求通过 CAN 任务低优先级队列发送，按节点独立等待响应；不通过 SDO 改写电机配置或控制字。
- 每电机 12 个动态对象以 10 Hz 为查询目标：位置、实际速度、电流、状态字、报警、电压、温度、PWM、输入状态、工作模式、目标速度、目标位置。
- 另 35 个身份/配置对象每周期轮询一个，支持的情况下约 3.5 秒一轮，不把缓存重复发布说成静态对象也已完成 10 Hz 采样。
- 串口发布周期为 100 ms：24 字节底盘帧 + 变长 E4；E4 无损封装完整 E2/E3，保留旧 E1/E2/E3 的封装函数和解码兼容。
- 三路串口统一 DMA 并发发送实际长度，组合最大 367 字节（原408），任务不再逐字节等待 TXE。
- 已验证 SDO 实际位置/速度经 Balance 接入底盘反馈，PDO 回报不再作为四驱监测来源；该验证是生产代码软件路径测试。
- 根目录 `can_sdo_feedback.py` 和公共串口分帧器处理 E4、标准帧与旧 E1/E2/E3 混流。界面复用同一串口被动接收，四轮监测表区分无回传、无监测、未就绪、不支持、过期与有效0；原运动租约与停止逻辑保留。

## 验证状态

当前Debug、Release、`ENABLE_CAN_VEHICLE=OFF`三种ARM构建通过。13个固件脚本共390项独立检查，Python138项通过。UART DMA回归增至30项，检查FIFO配置、先使能stream再开请求、真实错误位留存及双缓冲；CAN公平性22项、完整命令路径30项、SDO76项仍通过。

Debug占用Flash 91092 B、RAM 58736 B；Release Flash 91860 B、RAM 58712 B。原OLED/USB等旧代码仍有警告，不是零警告构建。固件面向STM32F407VE的512KiB Flash。

最新日志：`diagnostics/runs/2026-12-05/motion/motion-build-debug.log`、`motion-build-release.log`、`motion-build-disabled.log`、`motion-all-regressions.log`、`motion-flash.log`。实机SDO快照为`motion-sdo-live.json`，验证摘要为`motion_validation_summary.json`；之前的压缩/SDO摘要为历史记录。界面预览`sdo_compact_monitor_preview.png`仍是离线模拟样本，不能与本轮SWD实读混淆；跨语言向量存于`protocol/fixtures/`。

本轮已实际下载、校验并运行，用户确认车辆能动；已读取四电机静止时的真实位置、电流、电压、温度和状态。准确采样完成率、速度/电流单位校准、持续负载和断线测试仍待进一步测量。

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
- 旧Desktop工作区的.vscode任务/调试配置也已指向新car，避免再次下载旧版本；旧源文件保留。后续继续从新根目录开发。若仍有状态异常，以新ELF符号和当前监测数据取证，不能使用旧版RAM地址。

## 后续 Codex 提示

> 读取AGENTS.md、交接、SDO协议与SESSION_LOG，在car/继续开发。PDO控制DLC7，SDO监控，10Hz回传24+E4。已修复CAN调度和UART DMA配置/启动顺序，390项固件检查、138项Python、三种构建通过，已下载校验；用户确认车辆能动且持续反馈可显示。三路DMA实板完成1059包且错误0。后续进行单位/速率/持续负载校准并记录，不用旧版RAM符号地址。
