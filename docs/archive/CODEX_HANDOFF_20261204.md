# STM32 小车工程交接：FreeRTOS、CAN、CMake、下载与 PS2/OLED 回归

更新日期：2026-12-04（Asia/Shanghai）。本文供下一次 Codex 会话继续任务。

## 1. 开始前先确认工程位置

**本轮实际修改、构建的固件工程位于：**

```text
C:\Users\www61\Desktop\Hao
```

**本交接文件保存于用户指定的上位机项目：**

```text
C:\Users\www61\OneDrive\JLU\pycharm_code\RoverStudio_Jlu
```

指定目录已经有 Python 上位机脚本、`tests`、`diagnostics`、`CHASSIS_INTERFACE_NOTES.md`，以及另一份 `car` 固件。**`RoverStudio_Jlu\car` 与 `Desktop\Hao` 不是同一目录，代码也已有差异。** 后续串口反馈修复仍修改 `Desktop\Hao`，并在此更新交接 Markdown，没有复制固件、覆盖 `car` 或改动上位机脚本。

继续处理固件时先进入 `Desktop\Hao`；若要统一到 `RoverStudio_Jlu\car`，先比较并合并两个版本，不能直接整目录覆盖。冷启动反馈封装修复现已移植到 `Desktop\Hao`，详见第 8、12 节；最新四驱 CAN PDO 数据接入和上位机扩展帧见第 14 节及 `CAN_PDO反馈协议.md`。

## 2. 用户目标与当前结论

用户先后要求：

1. 排查串口与遥控切换引发死机，整个工程使用 FreeRTOS。
2. 将 CAN 控制车辆/电机的业务代码独立成文件，便于修改和删减。
3. 建立 CMake 工程并真正执行 ARM 编译。
4. 配置 ST-LINK 下载，支持只下载并运行，不自动进入调试。
5. 修复改动后 USB PS2 接收器无法配对、OLED 不显示的问题。
6. 提供当前串口通讯协议和可直接发送的 HEX 指令。
7. 将当前工作保存成 Markdown，供 Codex 继续任务。
8. 检查串口返回全 0，按照现有反馈协议修复并更新此 Markdown。

**当前固件状态：PS2/OLED、全零帧及四驱 CAN TPDO3 接入已落盘，原 24 字节帧保留，并增加 52 字节电机扩展帧。Debug、Release、关闭 CAN 车辆模块的构建均通过，200 项固件软件检查通过；修复版尚未在本会话中烧录、完成实机验证。** 不能把编译通过等同于 USB 配对、OLED 显示或电机已正常。上位机 GUI 的独立进展保留在第 13 节。

## 3. PS2 与 OLED 同时失效：已有板端证据及修复

用户确认手柄使用 **USB 接收器，指示灯无法配对**，同时 OLED 无显示。

曾使用 STM32CubeProgrammer 的 SWD HOTPLUG 方式只读当前板端内存，并核对复位向量与当时本地固件一致。没有为该诊断执行擦除、烧录或复位。

读取到的故障：

```text
SystemFault.reason = 1                      // configASSERT
file = FreeRTOS/portable/GCC/ARM_CM4F/port.c
line = 742
assert: ucCurrentPriority >= ucMaxSysCallPriority
IPSR = 0x24                                // CAN1_RX0 中断
NVIC 寄存器 0xE000E414 = 0                  // 实际 CAN RX 中断优先级为 0
task_name = IMU_task                        // 被中断的任务，不是根因
```

根因是前次 CAN/RTOS 迁移中的实现错误：`CAN_Mode_Init()` 使用标准库 `NVIC_Init(...DISABLE)` 时，虽然结构体填写优先级 6，但本工程 `FWLIB/src/misc.c` 的 DISABLE 分支只写 ICER，不设置优先级。随后 CAN 任务直接使能中断，优先级仍为复位值 0。第一次 CAN RX 调用 FreeRTOS FromISR API 时触发断言，整个系统停止，USB 服务和 OLED 任务也无法继续。

已修复 `HARDWARE/can.c`：

- 初始化时保持中断关闭，显式调用 `NVIC_SetPriority(CAN1_RX0_IRQn, configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY + 1U)`，即逻辑优先级 6。
- 清除 pending，再由 CAN 任务延后使能。
- 使能前用 `configASSERT(NVIC_GetPriority(...) >= configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY)` 再检查。
- 保留 FreeRTOS 断言，不通过关闭检查掩盖问题。

另外已修复 USB PS2 路径：

- HID 轮询优先消费 `URB_DONE`，防止轮询到期分支跳过已收到的报告。
- USB 主机任务以 1 ms 周期服务，PS2 任务栈从 256 扩至 512 words。
- 区分 USB 传输存活与最后一份真实控制报告；真实 DONE/NAK 更新链路存活，消费 NAK 后清除旧状态。
- HID SET_IDLE 请求 100 ms 周期报告，保留设备不支持时的兼容路径。
- 兼容 Android 型 USB 接收器的 13/14 字节报告，避免越界读取。
- 兼容旧数据中的 `0x79` 压力模式。
- 输入层锁存短 Start 按键，恢复 Start 加前推的接管操作，避免快照覆盖丢按键。
- 真实控制报告过期仍停车；USB 真断线或链路过期清除 Start 授权。

涉及文件：

```text
HARDWARE/can.c
HARDWARE/pstwo.c
HARDWARE/pstwo.h
HARDWARE/usartx.c
HARDWARE/usartx.h
HARDWARE/USB/USB_APP/usbh_hid_joy.c
HARDWARE/USB/STM32_USB_HOST_Library/Class/HID/src/usbh_hid_core.c
```

诊断变量：

- `SystemFault`，定义于 `USER/stm32f4xx_it.c`：reason 1=断言，2=堆分配失败，3=任务栈溢出，4=HardFault，5/6/7/8=其他异常。保存文件、行号、任务名、SCB 和中断寄存器。RAM 记录复位后不保留。
- `UsbPs2Diagnostics`，定义于 `HARDWARE/pstwo.c`，声明于 `.h`：`service_calls`、`transport_events`、`valid_reports`、`invalid_reports`、`report_length`、`host_state`、`urb_state`、`channel_state`。
- `Control_UartDropCount[4]`、`Control_UartErrorCount[4]`，用于输入队列/串口错误排查。

**重新编译后符号地址可能变化，读取 `SystemFault` 必须以该版 ELF 的符号为准，不复用旧故障地址。**

## 4. FreeRTOS 与 CAN 已完成的架构改动

### 输入控制

- USART1/2/3/UART5 中断只接收字节、处理状态错误并入队，不在中断内解析协议或直接驱动电机。
- 串口中断优先级为 6，调度器启动前不调用队列 FromISR API。
- `Control_InputInit()` 初始化输入队列；`Balance_task` 开头调用 `Control_InputProcess()`，统一处理输入和控制权切换。
- 每个串口有独立解析器，限制长度、检查 XOR、处理丢字节/过期字节，避免多个串口共用缓存破坏状态。
- 串口与遥控看门狗默认均为 500 ms，配置在 `HARDWARE/usartx.h`。
- 清理切换时残留模式和 `Zero_radius_Turn`；旧的 u8 写入 -1 会变成 255，曾导致切换后电机停止。
- 串口发送增加等待上限，避免无限轮询阻塞任务。

### CAN 驱动与车辆业务分离

**车辆 CAN 功能已经拆成独立文件：**

```text
BALANCE/can_vehicle.c
BALANCE/can_vehicle.h
```

- `HARDWARE/can.c/.h` 保留通用 CAN 队列、收发、回调和任务。
- CAN RX ISR 只入队；硬件发送集中在 `can_task`，不在串口 ISR 内发送。
- `can_task` 优先级 5、栈 384 words；发送超时 10 ms，过期批次 50 ms 丢弃，控制批次采用最新值覆盖。
- 通用报文类型 `CAN1_Message`，批次最大 4 帧；车辆模块使用 `CAN1_Queue_LatestBatch()`。
- `CAN_Vehicle_Update(A, B, C, D, Wheel_perimeter, Zero_radius_Turn)` 是车辆模块入口。
- 电机映射保存在 `vehicle_motors` 表：0x401=A、0x402=C、0x403=B、0x404=D；A/B 驱动方向为正，C/D 驱动方向为负，原有减速比参数保留为 8。
- 控制报文拼装、字节序和速度/位置反馈解析均在车辆模块；自动回充解码保留在 `AutoRecharge/AutoRecharge.c`，通过 CAN 回调接入。
- CMake 选项 `ENABLE_CAN_VEHICLE` 默认 ON，设 OFF 可不编译车辆 CAN 模块，头文件提供空实现。

### 初始化、故障与调度

- `USER/main.c` 在启动调度器前建立队列和所有任务，检查创建结果。
- FreeRTOS 1 kHz tick、32 KiB heap、栈溢出检查级别 2、malloc failed hook。
- `configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY=5`，调用内核 API 的中断实际优先级必须符合限制。
- Balance 控制维持 50 Hz；启动等待使用实际 tick 计时，约 10 秒。
- 异常路径记录 `SystemFault` 并关闭 PWM，不依赖 printf。
- 已修正 delay 边界/上下文、PWM 初始化、GCC stdio/syscalls 等移植问题。

## 5. CMake 编译与验证

实际目标板识别为 STM32F407VE 系列，Flash **512 KiB**。ST-LINK 读到 Device ID 0x413、Flash 512 KiB、供电约 3.2 V。旧 Keil 工程标为 F407ZG/1 MiB，不能将其存储配置直接套用。

当前 CMake 使用：

```text
CMakeLists.txt
CMakePresets.json
cmake/arm-none-eabi.cmake
cmake/startup_stm32f407xx.S
cmake/stm32f407ve.ld       // Flash 512 KiB、RAM 128 KiB、CCMRAM 64 KiB
cmake/syscalls.c
FreeRTOS/portable/GCC/ARM_CM4F/   // 官方 FreeRTOS V9.0.0 GCC 端口
```

`cmake/stm32f407zg.ld` 是遗留 1 MiB 脚本，目前不使用。旧 Keil 工程并未同步为已验证的编译入口。

工程内工具：

```text
.tools/cmake/bin/cmake.exe          // CMake 3.25
.tools/bin/ninja.exe                // Ninja 1.10.2
.tools/bin/arm-none-eabi-gcc.exe     // Arm GNU 14.3.1
.tools/bin/arm-none-eabi-gdb.exe
```

推荐从固件根目录执行，避开 IDE 扩展对工具路径的干扰：

```powershell
Set-Location 'C:\Users\www61\Desktop\Hao'
powershell.exe -NoProfile -ExecutionPolicy Bypass -File scripts/build.ps1 -Preset debug
powershell.exe -NoProfile -ExecutionPolicy Bypass -File scripts/build.ps1 -Preset release
```

已通过 Debug、Release 编译和链接，产物：

```text
build/debug/firmware.elf
build/debug/firmware.hex
build/debug/firmware.bin
build/release/firmware.elf
build/release/firmware.hex
build/release/firmware.bin
```

CAN PDO 接入后 `size`：Debug text=86508、data=368、bss=51336 字节；Release text=87860、data=368、bss=51312 字节。原代码仍有编译警告，未将其宣称为零警告构建。

软件回归使用 Node 脚本提取生产 C 代码并以本机 Clang/LLD 构建测试，不操作真实硬件：

| 命令 | 通过项数 |
|---|---:|
| `node scripts/test-ps2-usb.mjs` | 18 |
| `node scripts/test-input.mjs` | 37 |
| `node scripts/test-can-irq.mjs` | 6 |
| `node scripts/test-can-runtime.mjs` | 51 |
| `node scripts/test-motor-packing.mjs` | 8 |
| `node scripts/test-can-packing.mjs` | 11 |
| `node scripts/test-serial-feedback.mjs` | 23 |
| `node scripts/test-can-telemetry.mjs` | 20 |
| `node scripts/test-can-feedback-path.mjs` | 26 |
| 合计 | **200** |

这些测试已在 CAN PDO 接入后通过，包含真实 PDO 解码→Balance→24 字节速度与 52 字节原始数据扩展的端到端软件路径。`test-serial-feedback.mjs` 另用修复前备份复现第 1 项冷启动检查失败，当前代码 23 项全部通过，确认测试能捕获该回归。当前本机原生编译器来自 `C:/Program Files/MATLAB/R2025b/toolbox/sldrt/clang/win64/`，脚本依赖该环境，换机器需要调整。

## 6. 下载与调试配置

`scripts/flash.ps1` 使用 STM32CubeProgrammer CLI，默认构建后下载 HEX、校验、复位运行。支持 `-Preset`、`-Firmware`、`-SkipBuild`、`-CheckOnly`、`-DryRun`、`-NoRun`、`-ConnectMode NORMAL|UR|HOTPLUG`、`-FrequencyKHz`、`-ProbeSerial`。

```powershell
# 只读检查 ST-LINK/SWD 连接，不烧录、不复位
powershell.exe -NoProfile -ExecutionPolicy Bypass -File scripts/flash.ps1 -CheckOnly

# 下载并运行，不启动 GDB 调试（需要连接板子）
powershell.exe -NoProfile -ExecutionPolicy Bypass -File scripts/flash.ps1 -Preset debug

# 仅查看将执行的下载命令
powershell.exe -NoProfile -ExecutionPolicy Bypass -File scripts/flash.ps1 -Preset debug -SkipBuild -DryRun
```

VS Code：

- **Ctrl+Shift+B**：默认任务 `STM32: 仅下载并运行（不调试）`，执行构建、下载、校验、复位运行。
- **F5**：`STM32F407VE - 调试（下载后停在 main）`，进入调试并停在 main 是预期行为。
- `Build firmware (Debug)` 是单独的纯构建任务，也作为调试前置任务。
- 下载任务在 `.vscode/tasks.json`，调试配置在 `.vscode/launch.json`。

已安装 ST 工具的实际路径：

```text
%LOCALAPPDATA%/STM32Cube/bundles/programmer/2.24.0+st.1/bin/STM32_Programmer_CLI.exe
%LOCALAPPDATA%/STM32Cube/bundles/stlink-gdbserver/7.14.0+st.2/bin/ST-LINK_gdbserver.exe
%LOCALAPPDATA%/STM32Cube/bundles/stlink-server/2.1.1+st.8/bin/stlinkserver.exe
```

曾出现 ST-LINK `USB communication error`，当时共享/独占连接均失败，后续 HOTPLUG 读取已恢复成功。不要把 USB 通信错误直接解释成 ELF/CMake 错误。ST-LINK 序列号曾读为 `54FF70064857855655410967`，固件 V2J49S7；再次连接时应以实际枚举为准。

**本会话尚未执行新修复固件的实际下载。**

### IDE 工具路径仍有一个未解决事项

STM32Cube CMake Support 扩展会在启动时将 `.vscode/settings.json` 改回：

```json
{
  "cmake.cmakePath": "cube-cmake",
  "cmake.configureArgs": ["-DCMAKE_COMMAND=cube-cmake"]
}
```

这可能继续导致 CMake Tools 找不到 CMake。脚本显式调用 `.tools`，不受该问题影响。此前尝试通过界面设置时用户中止，没有完成工作区禁用扩展；不要宣称已彻底修好 IDE 自动配置。若需要继续修复，可核对扩展 `STMicroelectronics.stm32cube-ide-build-cmake` 的工作区状态，保持已有下载任务可用。

## 7. 当前固件串口协议

完整说明及 C/C++ 组帧示例已保存于：

```text
C:\Users\www61\Desktop\Hao\串口通讯协议.txt
```

### 参数和接线

| 端口 | MCU TX | MCU RX | 参数 |
|---|---|---|---|
| UART1 | PA9 | PA10 | 115200、8N1 |
| UART3 | PD8 | PD9 | 115200、8N1 |
| UART5 | PC12 | PD2 | 115200、8N1 |

3.3 V TTL，共地，TX/RX 交叉连接。UART2 为 PD5/PD6、9600 的蓝牙 APP 协议，不能发送下面的普通二进制控制帧。

### 上位机到小车：11 字节

```text
7B 00 00 VX_H VX_L VY_H VY_L VZ_H VZ_L XOR 7D
```

- byte0=0x7B；byte1=控制类型，普通运动用 00；byte2 保留用 00。
- byte3/4=VX，byte5/6=VY，byte7/8=VZ。
- 三者为有符号 int16，大端、二进制补码；VX/VY 单位 mm/s，VZ 单位 0.001 rad/s。
- byte9 是 bytes0..8 逐字节 XOR；byte10=0x7D。
- UART3 的类型 1/2/3 已用于回充或对接设置，普通运动不要使用。
- 四驱差速不支持横移，VY 填 0；阿克曼底盘将 VZ 内部换算成转角，不能原地旋转。

| 动作 | HEX |
|---|---|
| 停止 | `7B 00 00 00 00 00 00 00 00 7B 7D` |
| 前进 100 mm/s | `7B 00 00 00 64 00 00 00 00 1F 7D` |
| 后退 100 mm/s | `7B 00 00 FF 9C 00 00 00 00 18 7D` |
| 左旋 0.1 rad/s | `7B 00 00 00 00 00 00 00 64 1F 7D` |
| 右旋 0.1 rad/s | `7B 00 00 00 00 00 00 FF 9C 18 7D` |
| 前进并左转 | `7B 00 00 00 64 00 00 00 64 7B 7D` |
| 前进并右转 | `7B 00 00 00 64 00 00 FF 9C 7C 7D` |

以上 7 个示例的长度和 XOR 已另行核对。串口助手使用 **HEX 发送**，不附加回车换行。启动约 10 秒后开始接受控制，建议每 50 ms 持续发送，超过 500 ms 无新有效运动帧会清零串口指令。停止时先取消运动帧定时发送，再发零速帧。

当前 `BALANCE/balance.c` 的 `amplitude=0.1`，VX/VY 限幅 ±0.1 m/s，四驱 VZ 限幅 ±0.1 rad/s。该值是上限，不代表测试必须使用此速度。

### 小车到上位机：24 字节

| 字节 | 内容 |
|---|---|
| 0 | 0x7B |
| 1 | Flag_Stop 状态 |
| 2..3 | VX，int16，大端，mm/s |
| 4..5 | VY，int16，大端，mm/s |
| 6..7 | VZ，int16，大端，0.001 rad/s；阿克曼分支实际填转向角×1000 |
| 8..13 | 加速度 XYZ 原始量，各 int16、大端 |
| 14..19 | 陀螺仪 XYZ 原始量，各 int16、大端 |
| 20..21 | 电压，int16、大端，mV |
| 22 | bytes0..21 的 XOR |
| 23 | 0x7D |

`data_task` 在正常模式 `Check=0` 下以 20 Hz 调用发送。**Desktop\Hao 的整帧位置门控现已修复：不再等待两个初始位置标志才封装反馈。** 只有阿克曼速度计算等待两个转向原点；等待期间 VX/VY/VZ 为 0，帧头、状态、IMU、电压、XOR、帧尾正常更新。加速度/陀螺仪是驱动原始值，不能直接当作 SI 单位。

必须区分“24 个字节全为 00”和“合法帧内速度为 0”。即使所有传感器输入均为 0，正常的 24 字节帧也应有 `7B` 帧头、XOR 与 `7D` 帧尾。**当前 FourWheel_Car 的 `.Encoder` 已改为来自四节点 TPDO3 实测速度；不再被无接线的本地 TIM 数据覆盖。** 四轮须全部新鲜有效才输出底盘速度，缺帧/过期仍为 0，并通过新增电机扩展帧的掩码区分。详见第 14 节。

协议没有独立的命令 ACK；串口写入成功不等于主控已执行，零速命令也不等于实车停止已被观察确认。

## 8. 与 RoverStudio_Jlu 既有工作的衔接

已只读查看指定目录的 `CHASSIS_INTERFACE_NOTES.md`（记录日期 2026-11-22）和相关源码。它描述的是 `RoverStudio_Jlu\car` 的旧工作，不应直接覆盖本轮状态。

确认的差异：

1. `car/HARDWARE/usartx.c` 已有 `Prepare_Differential_Serial_Control()`，由旧 ISR 合法串口指令分支调用，清理差速控制状态。
2. `car` 已将初始位置等待移入阿克曼分支，使基础 24 字节反馈帧在冷启动也能封装。**此修复现已移植到 Desktop\Hao 的新队列/任务架构，保留阿克曼位置保护，并增加未知车型默认零速处理；没有恢复旧 ISR 运动控制。**
3. `car/BALANCE/balance.c` 中旧 `command_lost_count` 超时逻辑仍注释。**本文的 500 ms 看门狗描述仅适用于 Desktop\Hao 当前源码，不能推定旧板载固件或 car 版本也具备此行为。**
4. 旧说明说未找到 ARM 编译器、尚无修复 HEX；这是当时状态。本轮 Desktop\Hao 已配置本地 ARM GNU/CMake 并生成新产物，但没有自动迁移到 car。

上位机已有入口：`chassis_diagnostic.py`、`chassis_motion_test.py`、`run_chassis_test.cmd`、`run_chassis_low_speed.cmd`。旧说明记录 COM9、CH9102 和 common Python 环境；端口、设备与权限需重新枚举确认，不能当作本轮已验证事实。

旧低速脚本入口曾配置 0.01 m/s、名义 20 cm、20 秒/400 帧。**本轮没有执行该入口或发出新的运动指令。** 后续应先核对固件版本和静止收发，再根据现场条件验证运动。

## 9. 下一次 Codex 的建议顺序

1. 先读取本文和两个工程的相关源文件，确认实际要维护的是 Desktop\Hao 还是合并后的 car，明确目标固件版本。
2. 冷启动反馈封装修复已落盘并重新构建；串口联调使用本轮 `build/debug/firmware.hex` 或 Release 产物，不要拿 `car/OBJ` 的旧 HEX 充当新固件。若目标是合并到 car，先比较版本。
3. 下载最终确认的修复固件，验证 OLED 显示、USB 接收器配对，以及 `UsbPs2Diagnostics` 的服务/有效报告计数。
4. 上电约 10 秒后验证 Start 加前推接管、短 Start 不丢失、串口与 PS2/遥控来回切换。
5. 验证报告/串口超时停车、连接断开后恢复，以及 CAN 电机方向和反馈。区分软件检查、传输成功和实物观察结果。
6. 若仍死机，先保存 `SystemFault` 和诊断计数，记录所用 ELF/固件版本，避免复位后丢失证据。
7. 若要统一目录，按差异合并并重新构建，再同步上位机说明；保留目标目录已有脚本和诊断记录。

## 10. 文件、备份与编码

Desktop\Hao 根目录已有：

```text
工程修改与编译说明.txt
下载与调试说明.txt
PS2与OLED回归修复说明.txt
串口通讯协议.txt
.codex-backup/
.codex-backup-before-can-split/
.codex-backup/ps2-regression/
.codex-backup/download-config/
.codex-backup/direct-download/
```

原始大量 C 文件使用 **GBK/CP936**，编辑前先确认编码，避免把整个工程无意转换为 UTF-8。PowerShell 可用 `[Text.Encoding]::GetEncoding(936)` 配合 `.NET File.ReadAllText/WriteAllText`。本交接文件为 UTF-8。

Desktop\Hao 没有可依赖的 Git 历史，原文件备份应保留。生成的 `build` 缓存绑定原目录；迁移工程后重新配置，不搬用旧 CMakeCache。

## 11. 可直接粘贴给下一次 Codex 的提示

> 请先读取当前目录 CODEX_HANDOFF.md 第 14 节和 CAN_PDO反馈协议.md。固件最新修改实际在 C:\Users\www61\Desktop\Hao，当前目录 car 是另一份旧版本。四驱 CAN TPDO3 已解析四节点位置/实际速度并接入原 24 字节底盘反馈，另有 52 字节 CAN 电机扩展帧；Debug/Release/OFF 编译与 200 项固件检查通过，尚未烧录。请继续完成实机和上位机联调，确认 606C 实际比例、减速比、方向及新鲜度。使用 can_motor_feedback.py 解码新帧；它尚未接入现有 GUI。保留第 13 节既有 GUI 工作，不要覆盖 car 或上位机脚本。

## 12. 最新进展：串口全零帧修复（2026-12-04）

用户报告串口返回数据全为 0，要求按现有通讯协议返回并更新本文。

### 根因和代码变更

`HARDWARE/usartx.c::data_transition()` 原先用以下条件包住整帧数据生成：

```c
if (start_position_flagLB == 1 && start_position_flagRA == 1) {
    /* 速度、IMU、电压、帧头帧尾、校验和缓冲区赋值 */
}
```

未收到两个转向初始位置时，静态 `Send_Data.buffer` 保持初始零值；`USART1_SEND()`、`USART3_SEND()`、`USART5_SEND()` 仍各发 24 字节，因此上位机看见连续 `00`，连协议头尾都没有。该条件也错误地阻止四驱等不依赖转向原点的车型返回数据。

现已修复：

1. 移除整帧门控，每次调用都封装现有 24 字节协议。
2. VX/VY/VZ 先初始化为 0，再根据车型计算，避免未知车型或车型切换保留旧速度。
3. 只有 `Akm_Car` 的速度计算检查两个初始位置；缺任意一个时保持零速度并跳出该车型分支，后续 IMU、电压和封装仍执行。
4. 保持原有字节顺序、单位、坐标映射、Flag_Stop 对 gyroZ 的处理、XOR 范围和三路发送长度。
5. 回充 8 字节缓冲区也不再被位置门控阻止更新，但现有 UART1/3/5 发送函数仍只发送正常 24 字节帧，没有新增回充数据流。

只修改 `Desktop\Hao\HARDWARE\usartx.c` 的反馈封装逻辑，没有改变电机控制或 CAN 报文定义。原始 GBK 文件及修复前说明备份于 `.codex-backup/serial-feedback/`。

### 协议验收方法

正常模式下连续收包，按 `7B` 开头、固定 24 字节、最后 `7D` 切帧；确认 byte22 等于 bytes0..21 的 XOR。

即使 Flag_Stop、速度、IMU、电压都为零，也应得到：

```text
7B 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 7B 7D
```

这是合法的零数据帧，与 24 个 `00` 不同。真实硬件采样就绪后，IMU 和电压应取真实数据；不得为了让字节非零填写虚构测量值。

### 数据来源与仍待核对的部分

- 本阶段先修复整帧封装，随后第 14 节已将默认 `Car_Mode=4`（FourWheel）的 `MOTOR_A/B/C/D.Encoder` 数据源接到 CAN TPDO3；原先从 TIM2/3/4/5 读取无输入而得到零速的问题不再适用于该车型。
- 第 14 节实现四节点 0x381..0x384 的位置/速度解析，按与发送一致的电机表映射到 A/B/C/D；0x187/0x188 旧转向位置兼容保留。仍需实机核对速度单位、减速比和方向，不从目标速度推算测量结果。
- IMU 来自独立 100 Hz 任务；电压来自 `show_task` 的 10 Hz 平均采样。刚启动尚未采样可以为零，后续应随真实输入更新。
- `Check!=0` 时原有自检模式不会调用普通反馈发送；本次保留该行为。
- 阿克曼原算法中 B 转角使用 `start_position_motorRA` 的地方仍需单独核对，本轮没有顺带修改运动学。
- 新 HEX 已重新生成，尚未下载并实测串口、OLED 或 USB PS2。

### 本轮验证结果与产物

- `scripts/test-serial-feedback.mjs` 对生产 `data_transition()`、校验函数和三路发送循环做 23 项检查：冷启动合法帧、未初始化的四驱/V550 速度、负数大端、IMU 坐标映射、Flag_Stop/gyroZ、电压、XOR、阿克曼缺任一位置保护及就绪后恢复、未知车型清零、回充缓冲区和三路精确 24 字节发送。
- 修复前备份作为 `SERIAL_FEEDBACK_SOURCE` 输入时，第 1 项冷启动合法帧检查失败；当前代码全部通过。测试没有验证阿克曼曲线转弯数学模型。
- 当时原有 101 项回归检查也全部通过，总计 124 项；后续 CAN PDO 阶段增加至第 5、14 节记录的 200 项。
- Debug 与 Release 已重新构建并链接，产物仍在 `build/debug/firmware.hex`、`build/release/firmware.hex`；日志分别为 `build/serial-feedback-debug.log`、`build/serial-feedback-release.log`。
- 同步更新了 `Desktop\Hao\串口通讯协议.txt`，不再把整帧门控描述为未修复问题。
- 下一步实际串口收包须在下载此版本后进行，并确认正常模式及对应串口。本文记录的是代码与软件验证结果，不是板端已返回正确数据的实测结论。

## 13. 简单控制界面（2026-12-04 新增，保留既有上位机工作）

用户要求基于本文提供小型控制界面，用于现场验证车辆串口控制。

- 本机双击入口：`run_chassis_gui.cmd`；PyCharm 入口：`chassis_control_gui.py`，使用 common 环境，现有 PySide6/pyserial 可直接运行。
- `chassis_control.py` 管理命令有效期、50 ms 发送节拍和反馈统计，复用 `chassis_diagnostic.py` 的组帧/解析。
- 连接时仅接收；用户勾选“启用运动”后按住前进、后退、左旋、右旋按钮。默认直线 0.01 m/s、旋转 0.05 rad/s，单次最长 3 秒；最大允许 0.1 m/s、0.1 rad/s、10 秒。
- 松开、窗口失焦、停止键（空格/Esc）、取消启用、持续时间到期或 UI 心跳超过 200 ms 时，取消当前运动并尝试发送 10 帧零速。断开/正常关窗先发送零速再关闭；串口错误路径独立尝试零速，不自动重连或恢复运动。不能保证 USB 断开、进程终止后停车指令送达。
- 展示 TX/RX 计数、原始 HEX、有效帧数、反馈速度/电压/Flag_Stop；对全零流、无反馈和过期反馈分别提示。考虑第 7 节的已知问题，无合法反馈时仍可由用户手动启用试控，不误报控制已确认。
- 使用说明：`CHASSIS_GUI_README.md`。离线测试：`tests/test_chassis_control.py`、`tests/test_chassis_control_gui.py`，使用假串口验证，不打开真实端口。
- 本轮新增上位机文件，没有修改、编译、下载固件；实际车辆动作与停车尚未由本轮验证。
- 验证结果：common 环境运行 `python -m unittest discover -s tests -v`，共 44 项通过（新增控制会话/Qt 界面检查 20 项，已有检查 24 项）。包含真实 Qt 鼠标按压事件配合假串口的联动、失焦/松开/超时停车、串口写入失败和正常关窗。另已完成离线窗口渲染检查。

## 14. 最新固件：按电机 TPDO3 回传实际位置和速度（2026-12-04）

用户提供 YZ-AIM CANopen 手册并要求参考 PDO 解析速度等数据，加入上位机回传。已读取全部 27 页，并渲染核对关键表。详细协议、单位依据和字段表见当前目录 **`CAN_PDO反馈协议.md`**，相同文档也保存在 `Desktop\Hao` 根目录。

### 已实现

- `BALANCE/can_vehicle.c/.h` 按发送电机表统一解析四节点 TPDO3：0x381→A、0x383→B、0x382→C、0x384→D。bytes0..3 为实际位置 int32 小端，bytes4..7 为实际速度 int32 小端。
- 手册第 20 页 DLC 栏写 6，但两个 32 位映射及第 23 页示例均为 8 字节。按 8 字节解码，短帧/扩展帧/远程帧不更新样本。
- 新增任务上下文接口 `CAN_Vehicle_ReadFeedback()`、`CAN_Vehicle_ReadWheelSpeeds()`。短临界区快照；received/fresh 掩码按 A/B/C/D，500 ms 过期。
- 当前 `FourWheel_Car` 的 Balance 轮速改取 CAN 实测值，不再从 TIM 覆盖；四轮全新鲜才计算原 24 字节底盘速度，否则清零。其他本地 PWM 车型及关闭 CAN 功能时保留原路径。
- 原有 24 字节帧不改格式；`HARDWARE/can_telemetry.c/.h` 单独封装并在其后追加 52 字节帧，UART1/3/5 各 20 Hz。
- 新扩展帧：`7E E1 01 34 received_mask fresh_mask` + 四个 9 字节电机记录（节点、位置 LE32、原始速度 LE32）+ 四个轮速 BE16(mm/s) + XOR(bytes0..49) + `7F`。
- 位置和原始速度保留电机原始方向，轮速按发送表的方向和减速比换算。报文没有虚构 PDO3 状态字，received/fresh 仅是主控的接收有效性状态。
- 已新增独立上位机 `can_motor_feedback.py`，提供 `decode_motor_feedback()` 与 `MotorFeedbackParser.feed()`；支持原 24 字节帧与新扩展流的拆包、粘包、跳过合法旧帧和错误重同步。不打开串口，不发送命令，尚未接入现有 GUI 显示。

### 单位与适用边界

手册第 12 页 `606C0010` 写实际 rpm=raw/10，第 20 页 PDO 使用 `606C0020`，与示例说明存在位宽/比例不一致。因此保留配置宏 `CAN_VEHICLE_VELOCITY_UNITS_PER_RPM`（默认 10.0f），减速比沿用原表 8，不宣称实际比例已经实车校准。

```text
轮速(m/s) = raw / units_per_rpm / ratio / 60 * Wheel_perimeter * drive_polarity
```

原始速度直接回传，可独立核对。若实测确认该型号 PDO raw 单位为 rpm，修改比例为 1.0f 后重建。节点和方向集中在原 `vehicle_motors` 表；上位机解码器不硬编码节点值，按收到的记录读取。

阿克曼旧 381→D、382→C 的 raw 字段赋值以及 187/188 转向位置接收兼容保留；其实际节点布局与运动学没有借本轮修改重写。V550 仍为原本地编码器路径。RPDO3 控制报文仍保留原 DLC8，未按手册 DLC7 顺带改变控制输出。没有写入电机 SDO/EEPROM 参数。

### 验证与下一步

- Debug、Release、`ENABLE_CAN_VEHICLE=OFF` 三种构建均通过；日志为 `build/canopen-feedback-debug.log`、`build/canopen-feedback-release.log`、`build/canopen-feedback-disabled.log`。
- 第 5 节九个固件脚本合计 **200 项**通过，含 26 项生产代码端到端 PDO→Balance→标准/扩展串口路径，以及 CAN 开关分支。
- 上位机新增 `tests/test_can_motor_feedback.py` 的 **31 项**测试通过。这是额外的上位机协议检查，不与第 13 节旧 44 项 GUI 检查混为同一轮全量执行。
- 可执行：`C:\Users\www61\anaconda3\envs\common\python.exe -m unittest discover -s tests -p test_can_motor_feedback.py -v`，工作目录为 RoverStudio_Jlu。
- 当前固件产物：`Desktop\Hao\build\debug\firmware.hex` / `build\release\firmware.hex`。仍未在本会话烧录或实际采集电机反馈。
- 下载后先查看扩展 `received_mask` 和 `fresh_mask`。四轮就绪为 0F/0F；核对原始位置变化、速度方向和真实转速。断开任一节点超过 500 ms 后，应清对应 fresh 位且标准底盘速度归零。反馈超时处理不等同于电机指令超时保护。
- 原始文件备份于 `Desktop\Hao\.codex-backup/canopen-feedback/`，串口模块另有 `.codex-backup/can-pdo-feedback/` 备份。未将固件目录整体复制到本项目 `car`。

## 15. 上位机改为先控制、不处理反馈（2026-12-04）

用户最新要求：“你先建立通讯，不要管反馈数据，进行控制先”。本节更新第 13 节的 GUI 使用流程，未改动第 14 节的固件或 CAN 反馈解码器。

- `chassis_control_gui.py` 保持 PySide6，移除“启用运动”勾选及反馈展示；串口打开成功即启用方向按钮，按住才发送运动指令，不自动运动。
- 串口工作线程只发送，不访问 `in_waiting`、不调用 `read()` 或反馈解析；界面只显示 TX 计数和发送 HEX。不等待反馈、不按反馈状态限制控制。
- 保留默认 0.01 m/s、0.05 rad/s、单次最长 3 秒，以及松开/失焦/停止/超时/断开时的零速发送。
- `run_chassis_gui.cmd` 启动入口不变，使用说明已更新。
- 当前全量上位机测试 75 项通过，包括 31 项既有 CAN 反馈解码检查；GUI 测试用访问接收 API 即报错的假串口，确认仅发送也可按压控制及停车。
- 实际枚举起初只有 COM3、COM4 蓝牙串口，随后 CH9102 重新出现为 COM9。已尝试 COM9、115200 的打开和零速发送检查，全程不读取反馈；打开即被 Windows 拒绝访问。当前进程 `is_app_container=true`、完整性 Low，实际发送 0 帧 / 0 字节，未发送运动指令。记录：`diagnostics/chassis_send_only_connection.json`。
- 下一步从用户本机资源管理器双击启动入口，选择 CH9102/COM9 连接，按住方向按钮验证；当前工具环境没有建立成功的实车连接，不能把软件测试当成通信或运动已验证。
