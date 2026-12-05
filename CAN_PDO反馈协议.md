> 历史方案（2026-12-04）：当前开发路径为 RoverStudio_Jlu/car，监测已改为 SDO、发布 10Hz。最新内容见工程根目录 CAN_SDO反馈协议.md。下文只保留旧 PDO 监测方案记录。

# CANopen 电机反馈与上位机扩展报文

更新日期：2026-12-04。适用源码：`C:\Users\www61\Desktop\Hao`。

## 手册依据

已读取工程内 `YZ-AIM_canopen用户手册_v1_66（出线版).pdf` 全部 27 页，并渲染核对第 12、18、20、21、23 页的协议表。这里的页码为 PDF 实际页码。

- 第 20 页 TPDO3：COB-ID 为 `0x380 + node_id`；映射 `60640020`（实际位置 32 bit）和 `606C0020`（实际速度 32 bit）。
- 数据 bytes0..3 是位置，bytes4..7 是速度，均按有符号 int32 小端解析。第 23 页 `AF 7C 42 00 A8 FD FF FF` 可解为位置 4357295、速度原始值 -600。
- 第 20 页的 DLC 栏印为 `0x6`，但两个 32 bit 映射合计 8 字节，第 23 页示例也是 8 字节。代码严格要求 TPDO3 长度为 8，不越界读取 6 字节帧。
- TPDO3 中没有状态字。第 20 页标题写了“状态字”，实际表内及对象映射为位置与速度；不把速度字段当状态字。TPDO1/2/4 的状态字映射为另外的报文，本轮没有添加其解码。
- 第 20 页事件周期默认 100 ms，并注明收到 RPDO3 后立即回复。当前固件被动接收现有 PDO，没有写入 SDO、修改电机参数或保存到电机 EEPROM。

### 速度单位须保留可配置性

第 12 页对象表写 `606C0010` 且“实际转速 = 当前速度 / 10”；第 20 页 PDO 却映射 `606C0020`，第 23 页目标 -600 的示例同时出现原始反馈 -600。手册有位宽/说明不一致，不能凭示例认定实际电机已校准。

当前依照第 12 页明确的比例，默认 `10 raw = 1 rpm`，集中定义在 `BALANCE/can_vehicle.h`：

```c
#define CAN_VEHICLE_VELOCITY_UNITS_PER_RPM 10.0f
#define CAN_VEHICLE_FEEDBACK_TIMEOUT_MS 500U
```

减速比沿用原有电机表的 8。轮速计算：

```text
wheel_speed_m_s = velocity_raw / units_per_rpm / gear_ratio / 60
                  * wheel_perimeter_m * drive_polarity
```

扩展帧同时保留速度原始值，不依赖此比例即可检查电机回报。实机需要将原始速度与实际转速或连续位置变化核对；若确认本型号 PDO 的原始单位就是 rpm，将上述比例设为 `1.0f` 后重建。不会拿目标速度冒充实际速度。

## 当前接线映射及数据路径

与原有发送表共用同一节点、减速比和方向配置，记录顺序固定为运动学 A/B/C/D：

| 运动学轮 | 电机节点 | 控制 ID | TPDO3 ID | 正常行驶方向系数 |
|---|---:|---|---|---:|
| A | 1 | 0x401 | 0x381 | +1 |
| B | 3 | 0x403 | 0x383 | +1 |
| C | 2 | 0x402 | 0x382 | -1 |
| D | 4 | 0x404 | 0x384 | -1 |

`BALANCE/can_vehicle.c` 在 CAN 任务回调内解码并缓存四轮实际位置、原始速度和时间戳，`CAN_Vehicle_ReadFeedback()` 在短临界区取得快照，输出已接收与新鲜度掩码。

`Get_Velocity_Form_Encoder()` 对当前 `FourWheel_Car`（编号 4）使用 `CAN_Vehicle_ReadWheelSpeeds()`，更新原有 `MOTOR_*.Encoder`，因此原来的 24 字节报文会自动使用 CAN 实测速度计算 VX/VY/VZ。本地 TIM 编码器不再把这些数据覆盖为 0。

- 标准车速要求四轮均收到且时间不超过 500 ms；缺任一轮、数据过期或参数无效时，四轮输出全部清零，避免拿不完整样本计算底盘速度。
- 扩展帧保留每轮原始值，过期后的换算轮速为 0，并用新鲜度位标明，方便区分停车与断线。是否新鲜以最近处理该 PDO 的 RTOS 时间计算。
- `received_mask` 从初始化起锁存“曾经收到”；不是本周期到包标志，更不是电机状态字。
- 当前仅 `FourWheel_Car` 接管本地编码器路径；V550、全向、麦轮等原 PWM 车型保持原来的本地编码器路径。
- 阿克曼旧 0x381→D、0x382→C 赋值和 0x187/0x188 转向位置兼容保留。其节点布局、转向算法和实际速度比例需独立核对；不要把四驱方案视为已验证的阿克曼移植。

## 上位机报文：保留原 24 字节，加发独立 52 字节

正常模式 `Check=0`，`data_task` 仍以 20 Hz 工作。UART1、UART3、UART5 各发送原 24 字节帧，再发送新的 52 字节 CAN 电机帧；115200、8N1 不变。

原 24 字节 `7B ... XOR 7D` 的长度、字段和单位不变：速度为有符号 int16 大端，VX/VY 单位 mm/s，VZ 单位 0.001 rad/s；IMU 和电压仍来自原来的采样任务。完整原协议见 `串口通讯协议.txt`。

**新帧固定 52 字节（0x34）：**

| 字节偏移（从 0 开始） | 长度 | 含义 |
|---|---:|---|
| 0 | 1 | 帧头 0x7E |
| 1 | 1 | 类型 0xE1，CAN 电机反馈 |
| 2 | 1 | 版本 0x01 |
| 3 | 1 | 总长度 0x34（52） |
| 4 | 1 | received_mask，bit0..3 对应 A/B/C/D 曾收到有效 TPDO3 |
| 5 | 1 | fresh_mask，bit0..3 对应 A/B/C/D 当前新鲜有效 |
| 6..14 | 9 | A：节点 u8 + 位置 int32 LE + 速度原始值 int32 LE |
| 15..23 | 9 | B：同上 |
| 24..32 | 9 | C：同上 |
| 33..41 | 9 | D：同上 |
| 42..43 | 2 | A 轮速，int16 BE，mm/s |
| 44..45 | 2 | B 轮速，int16 BE，mm/s |
| 46..47 | 2 | C 轮速，int16 BE，mm/s |
| 48..49 | 2 | D 轮速，int16 BE，mm/s |
| 50 | 1 | XOR，覆盖 bytes0..49 |
| 51 | 1 | 帧尾 0x7F |

位置和原始速度保留电机方向，换算轮速才应用方向系数。位置单位保留原始编码器计数，不擅自转成车辆里程。轮速超出 int16 时饱和，NaN 转 0。

扩展报文属于本工程新增的上位机协议，**不是电机厂商的 PDO 格式**。上位机按各自帧头、固定长度、版本、XOR 和帧尾区分两种帧；不能继续把收到的所有字节每 24 字节硬切分。旧的纯 24 字节解析器不会显示新增电机字段。

## 修改文件与开关

```text
BALANCE/can_vehicle.c/.h        四节点 PDO 解码、快照、单位、方向和超时
BALANCE/balance.c               四驱轮速改取 CAN 实测反馈
HARDWARE/can_telemetry.c/.h     独立的 52 字节封装与三路任务发送
HARDWARE/usartx.c               引入扩展模块；原 24 字节发送后调用
CMakeLists.txt                 编入扩展模块
```

`ENABLE_CAN_VEHICLE=OFF` 时不编译车辆模块，不附加 52 字节帧，四驱回到原本地编码器路径；Debug、Release 及关闭 CAN 车辆模块的构建均应通过。

原有 RPDO3 控制报文维持原逻辑和 DLC=8；手册 RPDO3 命令表写 DLC=7，本轮没有调整已有控制发送行为，需与实机接收情况分开核对。

## 上位机辅助解码

`RoverStudio_Jlu/can_motor_feedback.py` 提供独立纯 Python 解码器，不打开串口，不发送运动指令：

```python
from can_motor_feedback import MotorFeedbackParser

parser = MotorFeedbackParser()
# 将串口 read() 得到的 bytes 持续传入，支持拆包和粘包。
for feedback in parser.feed(received_bytes):
    for motor in feedback['motors']:
        print(motor['name'], motor['node_id'], motor['position'],
              motor['velocity_raw'], motor['wheel_speed_m_s'], motor['fresh'])
```

它能跳过合法的原 24 字节帧，解析新的扩展帧。尚未将其接入现有 GUI 或诊断脚本的显示逻辑。

## 实机待验证

本轮 Debug、Release、关闭 CAN 车辆模块三种构建均通过；九个固件原生回归脚本合计 200 项通过，新增上位机解码器另有 31 项单元测试通过。包括生产代码 PDO→Balance→24 字节与 52 字节回传的完整软件路径，不能代替实际总线时序或电机转速校准。

尚未下载本轮新固件，也未采集真实 CAN 速度或位置。本轮结果属于协议核对、代码实现与软件测试。

下载后先确认扩展帧头 `7E E1 01 34`、掩码和各节点原始值。四轮全部有效时 `received_mask=fresh_mask=0x0F`；若只有一两个节点有效，优先核对节点地址、波特率和 TPDO 是否启用，而不是更换为控制目标值。

轮子静止时原始位置可以不为零，实际速度应接近 0；实测转动后比较方向、位置变化和速度原始值，确认 `units_per_rpm`、减速比和轮周。断开一个节点超过 500 ms 后，扩展 `fresh_mask` 应清除此轮，标准底盘速度应变为 0。该超时仅处理反馈有效性，不等同于电机控制命令超时保护。
