# PDO 控制与 SDO 监测协议

更新日期：2026-12-05。当前源码：本目录 `car/`；依据 `car/YZ-AIM_canopen用户手册_v1_66（出线版).pdf` 第 11–14、16、18 页。

## 控制和查询分工

运动控制仍使用原 PDO：0x401/0x402/0x403/0x404，保留控制字、模式、方向与 50 Hz 最新批次。SDO 监测模块只发送 `0x40` 读取请求，不使用 SDO 写控制字、工作模式、目标或电机保存参数。

RPDO3有效长度已修正为 **7字节**：控制字6040(16位)+模式6060(8位)+目标速度60FF(32位)。本地8字节缓冲最后的padding不再作为总线载荷。相同电机布局的latest更新保留轮询游标，覆盖最新载荷并完成各节点一轮；尚未入硬件的低优先SDO不能挡住新PDO，已在硬件中的帧正常完成。

四轮对应关系保持 A/B/C/D → 节点 1/3/2/4；配置集中在 `car/BALANCE/can_vehicle.c`。

```text
请求 ID = 0x600 + node
请求 DLC = 8
DATA = 40 indexLo indexHi subindex 00 00 00 00

响应 ID = 0x580 + node
响应 DLC = 5/6/7/8，按CS声明的数据宽度检查；原填充到8字节的回复仍兼容
DATA = CS indexLo indexHi subindex value0 value1 value2 value3
```

`4F/4B/47/43` 分别表示1/2/3/4字节expedited值，小端；回复至少需要5/6/7/8字节（4字节头+实际数据），最长8。有符号字段按实际宽度扩展到int32。仅匹配节点、索引、子索引及当前请求时更新。头不足4、短于CS要求、扩展/远程帧均拒绝，错误包不取消pending；写ACK `60` 和segmented数据不当作读值。

`80`是SDO abort，必须8字节，后4字节保存完整错误码。`06020000`（对象不存在）和`06090011`（子索引不存在）标记unsupported，至少5秒后重探；不会把失败、超时或不支持当作有效零值。

手册第14页读回复表的COB-ID误写为0x600+node；代码按示例0x581采用0x580+node。为兼容厂商精简帧，不强制每个读回复都填充到8，但严格检查CS声明所需的字节，不接受截断数据。实际数据宽度2不等同于已测得回复DLC6，二者须区分。

## 采样和发布频率

每个节点最多一个未完成请求；四个节点并行。CAN 任务每 tick 调用非阻塞服务，SDO 进入普通低优先级队列，PDO 控制最新批次优先。

- 12 项动态对象每节点每 100 ms 为一轮目标；健康响应条件下各项目标 10 Hz。
- 每轮动态对象后增加 1 个慢对象；35 个慢对象约 3.5 秒完成一圈，不声称所有配置量也每秒读取十次。
- SDO 请求响应超时 20 ms，之后该节点隔离 80 ms，避免发送队列中的旧请求与新事务混淆；不会阻塞其他节点。
- 上位机串口发布固定以 100 ms 为周期。字段为缓存快照，valid/fresh/age 用于说明是否真正获得新读数；周期发布不等于每项查询都已完成。
- `CanSdoDiagnostics` 记录 request/response/abort/timeout/unmatched/invalid/queue_full/cycle_overrun，便于核对实际完成率。

原 CAN 初始化为 `CAN1_Mode_Init(1,7,6,3,0)`；标准 168 MHz 系统、APB1=42 MHz 时为 **1 Mbit/s**，本轮没有更改该配置。必须与电机实际 CAN 波特率一致。12 动态×4 节点×10 Hz 加慢查询约 520 请求/秒，另有响应和 PDO，实际负载和完成率需在板上验证。

## 动态对象

| ID | 名称 | Index:Sub | 手册宽度/符号 | 换算 |
|---:|---|---|---|---|
| 0 | 实际位置 POSITION | 6064:00 | int32 | 原始编码器计数 |
| 1 | 实际速度 VELOCITY | 606C:00 | int16，兼容实际返回 32 位 | raw / 10 rpm |
| 2 | 实际电流 CURRENT | 6078:00 | uint16 | raw / 2000 A |
| 3 | 状态字 STATUS | 6041:00 | uint16 | 位域 |
| 4 | 报警代码 ALARM | 260E:00 | uint16 | 原始代码 |
| 5 | 驱动电压 VOLTAGE | 6079:00 | uint16 | raw / 327 V |
| 6 | 温度 TEMPERATURE | 2612:00 | uint16 | ℃ |
| 7 | 输出 PWM | 2613:00 | int16 | 负值/32768、正值/32767 ×100% |
| 8 | 输入状态 INPUTS | 60FD:00 | uint16 | 位域 |
| 9 | 工作模式 MODE | 6060:00 | int8 | 1 位置、3 速度、6 回零、7 插补 |
| 10 | 目标速度 TARGET_VELOCITY | 60FF:00 | int32 | rpm；只读监测 |
| 11 | 目标位置 TARGET_POSITION | 607A:00 | int32 | 计数；只读监测 |

读取目标值是为了诊断，不用它替代实测速度或位置。位置保留原始计数，未在不确定单圈/多圈配置时虚构米制里程。轮速仍按实测 rpm / 减速比 × 轮周 / 60 ×方向换算，减速比沿用原表 8，需实机核对。

35 个慢对象涵盖设备类型、身份/厂商/产品/版本/序列号、SYNC、心跳、Modbus/输出使能、梯形速度和加速度、PID 参数、方向、电子齿轮、增量位置、参数保存状态、节点地址、静止输出、特殊功能、同步控制、最大电流配置、控制字、回零方法、电池电量、位置上下限和替代位置对象。

完整 47 项索引、宽度、符号和单位位于 `protocol/motor_sdo_objects.json`，由 `.def` 导出；可执行 `python car/scripts/export-sdo-objects.py --check` 检查固件与上位机一致。参数读数保留原始值，复合配置的个位含义不能仅按一般测量量理解。

## 串口总包

UART1/3/5 均为 115200、8N1，每 100 ms 各发送以下连续帧：

```text
原 24 字节底盘帧 + 变长 E4 无损压缩监测帧（最大 343 字节）
```

原 24 字节 `7B ... XOR 7D` 格式不变；默认不再重复发送 E1，而将完整 E2 动态和 E3 对象数据封装到 E4 中。E1/E2/E3 原封装函数和上位机旧包解析仍保留，方便历史版本兼容。四驱标准底盘速度要求四轮位置/速度都有效且未超过 500 ms；否则底盘速度归零，监测掩码可区分缺数据与真实停车。

组合包最大从 408 降为 367 字节，至少减少约 10.0%；实际长度取决于数据。生产 C 编码器的稀疏样本输出为 100 字节 E4，加底盘帧共 124 字节，比旧 408 字节减少约 69.6%；这是软件测试样本，不是实机流量测量。无压缩收益时自动回退原始编码，仍不超过 367 字节。

三路 DMA 并发发送，单路最坏 3670 B/s，约占 115200 8N1 的 31.9% 线路时间。任务不串行轮询三个串口的 TXE。每路一个活动包和一个待发最新包，忙时替换旧待发包，避免堆积过时监测信息。DMA 计数在 `UartTelemetryDiagnostics[3]`。

2026-12-05实板修复：DMA采用FIFO模式，配置/使能stream之后才打开UART DMAT，避免原实现每包进入错误中断。计数增加last_error_flags；诊断struct现在每路24字节（6个u32），不要沿用旧20字节步长。实读三路各1059包完成、错误0，用户确认持续回传可显示；线上E4编码不变。

CAN 车辆模块关闭时只发布原 24 字节底盘帧。串口控制命令仍为原 11 字节协议，不因新增监测帧改变。

### E4：变长无损压缩封装（当前默认）

| 偏移 | 内容 |
|---|---|
| 0..2 | 7E E4 01，头、类型、版本 |
| 3..4 | E4 总长度 uint16 小端，11..343；有效内层内容会使实际长度大于最小头长 |
| 5 | codec：0=原始数据，1=RLE8 |
| 6..7 | 解压后长度 uint16 小端，固定 332 |
| 8..N-4 | payload |
| N-3..N-2 | CRC-16/CCITT-FALSE 小端，覆盖 bytes0..N-4 |
| N-1 | 7F |

原始 332 字节严格等于 **完整 E2 的 250 字节 + 完整 E3 的 82 字节**，包括其原始头、CRC、序号、时间、数据宽度、有效位、年龄和 abort code。压缩不改变任何原始字段，也不截断或量化测量值。

RLE8 解码规则：

- 控制字 0..127：接下来 `控制字+1` 个字节按原样复制（1..128）。
- 控制字 128..255：取下一个字节，重复 `(控制字 & 127)+3` 次（3..130）。
- 固件仅在编码后 payload 小于 332 字节时采用 codec1；否则 codec0，E4 长度为 343。
- 解码必须恰好产生 332 字节且消费全部 payload，不能递归封装或把超量数据忽略。外层 CRC、长度、尾部及内层两个 CRC 都校验成功才接受。
- 合法且完整的 E4 校验失败时整体丢弃，避免其中原始 E2/E3 被当作独立有效包绕过外层校验；随后从后续包重新同步。

固件入口 `CAN_Telemetry_PackCompact()` 返回实际字节数。上位机 `decode_compact_feedback()` 返回 `type=sdo_compact`、`frames=[E2字典,E3字典]` 及 codec/压缩长度等元信息；`SdoFeedbackParser.feed()` 会自动展开为原来的两类字典，现有监测字段接口不变。流缓存参数至少 343 字节，默认 4096。

真实 C 编码器测试向量保存在 `protocol/fixtures/sdo_compact_c_fixture.bin` 和 `.hex`，已用 Python 解码对拍。黄金向量的序号为 0x12345678、时间 1000 ms、详细字段 ID=2。

### 内层 E2：250 字节动态快照

全部多字节字段均为小端，原始值归一化为 32 bit；有符号对象已经符号扩展。

| 偏移 | 内容 |
|---|---|
| 0..2 | 7E E2 01（头、类型、版本） |
| 3..4 | 总长度 uint16=250 |
| 5..8 | sequence uint32，同一发布周期 E2/E3 相同 |
| 9..12 | RTOS uptime_ms uint32 |
| 13 | 动态对象数量 12 |
| 14 | 电机数量 4 |
| 15..246 | 四个 58 字节电机记录，顺序 A/B/C/D |
| 247..248 | CRC16 小端，覆盖 bytes0..246 |
| 249 | 7F |

每个电机记录：节点 u8；valid_mask u16；fresh_mask u16；unsupported_mask u16；width_bits 3 字节；12 个 raw u32（48 字节）。三个掩码的 bit0..11 对应动态字段 ID。width_bits 每字段占 2 bit，编码为实际字节数减 1；没有有效值时不能仅凭编码推断已收到数据。

valid 表示曾成功且当前不标记 unsupported，fresh 表示该有效数据未超过 500 ms。raw 在过期后保留，界面和解码器必须结合标志显示。

### 内层 E3：82 字节单对象详细快照

每周期对象 ID 在 0..46 循环，约 4.7 秒发布完 47 项详细缓存；这是发布目录轮转，不是新增一轮 SDO 查询。

| 偏移 | 内容 |
|---|---|
| 0..2 | 7E E3 01 |
| 3..4 | 总长度 uint16=82 |
| 5..8 | sequence uint32 |
| 9..12 | uptime_ms uint32 |
| 13 | field_id 0..46 |
| 14..15 | index uint16 |
| 16 | subindex u8 |
| 17 | is_signed u8 |
| 18 | 电机数 4 |
| 19..78 | 四个 15 字节电机记录 |
| 79..80 | CRC16 小端，覆盖 bytes0..78 |
| 81 | 7F |

每个记录：节点 u8、flags u8（bit0 valid、bit1 fresh、bit2 unsupported）、实际宽度 u8、raw u32、age_ms u32、abort_code u32。未曾成功时 age=FFFFFFFF；其他值是最近一次成功样本年龄。SDO abort 不会更新时间或伪造新样本。

E2/E3 以及外层 E4 使用 **CRC-16/CCITT-FALSE**：poly=0x1021，init=0xFFFF，不反射，xorout=0，结果以小端存放。旧 E1 和原底盘帧仍用原 XOR，不能混用。

## 上位机开发

`can_sdo_feedback.py` 的 `SdoFeedbackParser.feed(bytes)` 支持 E4 解压以及旧包混流、拆包、粘包、CRC 检查，跳过旧 E1 并提取标准 24 字节帧。返回 `type=sdo_dynamic` 或 `sdo_object`，保留 raw、width、有效标志、换算 value/unit；E3 另有 age 和 abort。

```python
from can_sdo_feedback import SdoFeedbackParser

parser = SdoFeedbackParser()
for packet in parser.feed(received_bytes):
    if packet['type'] == 'sdo_dynamic':
        for motor in packet['motors']:
            fields = motor['fields']
            print(motor['node_id'], fields['VELOCITY'], fields['CURRENT'])
```

解码函数不打开串口、不发送命令。现有串口 worker 复用同一连接进行被动接收，运动的启用、租约和停止逻辑单独保留。

`can_sdo_feedback.py` 另提供 `compute_sdo_chassis_velocity()` 与 `resolve_chassis_velocity()`（默认按已实装四驱参数 `D = 0.15 m`、`ratio = 8.0`、轴距 `0.45 m`、轮距 `0.42 m`、`A/B=+1, C/D=-1`）：由于标准 24 字节底盘帧 `X_speed` 为有符号 `short`（`1 mm/s` 整型向零截断，例如 `5 rpm → 4.909 mm/s` 会被截断成 `4 mm/s`），上位机在四轮 `E2/E4` SDO `VELOCITY`（`606C:00`，`0.1 rpm`）全部 `valid & fresh & supported` 且与标准帧方向一致时优先合成为 `~0.0245 mm/s` 分辨率的 `vx_m_s / wz_rad_s`（标记 `source="sdo_velocity"`），否则自动回退标准 24 字节速度（`source="legacy_vx_mm_s"`）；`ControlSession.snapshot()` 原 `telemetry` 字段保持原始 24B 解码值不变，同时新增 `chassis_velocity` 供 `fusion_control/`、`hand_eye_calibration/`、`chassis_control_gui.py`、`chassis_diagnostic.py` 与 `chassis_motion_test.py` 统一使用。

界面诊断已区分：未收到串口字节、仅收到标准底盘帧却无电机监测、收到不可解析字节、已收到监测但电机数据未就绪、对象不支持、过期以及有效零值。截图中 `A/--` 表示尚未解码出该轮监测节点；不能仅靠压缩或填 0 生成真实测量。SDO 查询由主控进行，上位机自动接收。

## 已完成的实机确认与后续校准

2026-12-05已实际下载并校验修复固件，用户明确反馈“车辆已经能动了”。助手未发送非零命令。实机SWD读取四个节点的12项动态字段均有效，状态0x0437、报警0、模式3；读取时为静止状态。

| 轮/节点 | 原始位置count | 电流A | 驱动电压V | 温度℃ |
|---|---:|---:|---:|---:|
| A/1 | 25895 | 0.004 | 22.208 | 28 |
| B/3 | 6836 | 0.004 | 21.942 | 29 |
| C/2 | 21698 | 0.004 | 22.324 | 26 |
| D/4 | 26628 | 0.004 | 22.477 | 26 |

该表为一次真实静态缓存快照，按手册比例换算，不能替代转速/电流校准，也不证明每项实际查询已达10Hz。原始值与位宽在`diagnostics/runs/2026-12-05/motion/motion-sdo-live.json`，下载日志和整片旧Flash备份均已保存。

1. 后续继续使用新 `car/build/debug/firmware.hex`；当前板已是本轮修复版，旧工作区入口也已重定向。
2. 先确认 SDO request/response 成功增长，字段 valid/fresh 正常；未知对象应显示不支持，不能显示有效 0。
3. 核对速度 `/10 rpm`、电流 `/2000 A`、电压 `/327 V`、位置单圈/多圈及轮周/减速比/方向。
4. 检查序号、样本年龄、cycle_overrun、超时和 DMA 计数，记录实际完成率和丢包情况。
5. 断开一个电机，其他节点应继续刷新；旧样本应过期。反馈过期归零不等同于电机控制停止，仍需观察控制看门狗行为。
