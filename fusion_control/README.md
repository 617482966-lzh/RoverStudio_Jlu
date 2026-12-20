# 探测车与贯入仪融合总控软件 (`fusion_control/`)

> **完整技术架构与跨模块/外部工程文件索引（供其他 Agent 读取）**：[docs/guides/FUSION_CONTROL_AGENT_GUIDE.md](../docs/guides/FUSION_CONTROL_AGENT_GUIDE.md)

本目录整合了根目录 **车辆底盘串口控制与 10 Hz SDO 监测**（[chassis_control.py](../chassis_control.py) / [can_sdo_feedback.py](../can_sdo_feedback.py)）以及 **`pen/` 贯入与剪切测控 V2**（[serial_bus](../pen/serial_bus/manager.py) / [penetration_motor_control](../pen/penetration_motor_control/controller.py) / [cut_motor_control](../pen/cut_motor_control/controller.py) / [daq_sensor](../pen/daq_sensor/controller.py)），实现同一界面对整车移动与贯入剪切机构的协同控制与实时监测。

## 启动与打包

```powershell
# 方式一：根目录双击 run_fusion_gui.cmd 或命令行运行
& "C:\Users\www61\anaconda3\envs\common\python.exe" "fusion_control\main.py"

# 方式二：离线回归测试（不打开真实串口或 USB-4716）
& "C:\Users\www61\anaconda3\envs\common\python.exe" -m unittest discover -s fusion_control/tests -v

# PyInstaller 打包（可选）
pyinstaller --noconfirm "fusion_control\rover_fusion_control.spec"
```

## 三通道硬件拓扑与并发隔离

| 通道 | 对应后台线程 | 通信参数 | 复用核心模块 |
|---|---|---|---|
| **底盘主控串口** | `ChassisSerialWorker` | `115200 / 8N1` (`CH9102` `1A86:55D4`) | `chassis_control.ControlSession`、`chassis_diagnostic`、`can_sdo_feedback` |
| **贯入/剪切 RS485 总线** | `PenMotorWorker` | `19200 / 8E1` (`SERIAL-B`；Slave 1 贯入 / Slave 2 剪切，贯入加速段动态静默防抢占 + 25 Hz 编码器轮询 + 离线退避) | `pen/serial_bus.SharedSerialBus`、`penetration_motor_control`、`cut_motor_control` |
| **二维力/扭矩传感器** | `DaqSensorWorker` | **可切换**：`RS485 串口 (19200 / 8N1 / Modbus-RTU，支持 19200/115200/57600/9600 自动探测与断线重连)`（`SERIAL-C` / 寄存器 `0x01C2`/`0x005E`） ⇄ `USB-4716` 50 Hz 采集卡 | `pen/sensor_2`（RS485）或 `pen/daq_sensor` + `pen/vendor/Automation`（DAQ） |
| **D455F v2 机器视觉** | `VisionBridgeController` + `MeasurementSession` | RGB + 对齐深度 `1280×720@30`，GPU0 (`models/20261103.pt`)；仅显示 16:9 同帧分割与三维尺寸大图 + F8 联动点云/工况快照保存 | [vision_bridge.py](vision_bridge.py)、[vision_panel.py](vision_panel.py)（惰性引用 `d455f_v1`） |
| **D455F 内置 IMU** | `D455fImuWorker` | 仅打开 `Motion Module` 原生队列（加速度 `100 Hz m/s²` / 陀螺仪 `200 Hz rad/s` + 倾角 `Pitch/Roll`；内置最多 3 次 `0x8007001f` 自动退避重连）；独立启停或随视觉自动接入，`F8` 写入上下文快照 | [d455f_imu.py](d455f_imu.py) |

## 跨子系统安全联锁与驾驶交互

1. **基于历史记录与会话记忆的串口自动选择**（[port_selector.py](port_selector.py)）：
   - 依据历史实测档案自动优先匹配底盘适配器（`COM9`，`CH9102` `VID:PID=1A86:55D4` `SER=5A37020565`）、机构 RS485 通道（`COM5`，`CH344 SERIAL-B` `VID:PID=1A86:55D5`）与传感器 RS485 通道（`COM8`，`CH344 SERIAL-C` `VID:PID=1A86:55D5`）；
   - 自动将上次成功连接/手动选中的端口及硬件 ID 记忆到 `rover_fusion_control.ini` 供下次优先恢复（含 `sensor/mode` 与 `ports/last_sensor_port`）；
   - 蓝牙虚拟串口（`BTHENUM`）自动排至末尾且绝不作为默认端口。
2. **传感器连接方式一键切换**：设备连接区 `传感:` 行支持在 `RS485 串口 (19200)`（对接 [pen/sensor_2](../pen/sensor_2/communication.py)，支持多波特率自适应探测）与 `USB-4716 采集卡` 之间互斥切换，连接期间锁定方式防止误操作，切到 `RS485` 后三路串口互校验冲突并禁止共用同一物理 COM 口；清零按钮通过非阻塞队列在采集线程串行下发。
3. **底盘模式切换（点击持续 / 长按运行）与贯入/剪切纯长按交互**（[main_window.ui](main_window.ui) / [main_window.py](main_window.py) / [main.py](main.py) / [steering_wheel.py](steering_wheel.py)）：
   - **参数行（线速度 `mm/s` + 位移 `mm`）**：支持 `1.0 ~ 100.0 mm/s` 线速度与 `1.0 ~ 5000.0 mm` 位移设置并记忆于 `rover_fusion_control.ini`（自动将旧版 `m/s` 参数按 `×1000` 迁移为 `mm/s`；已移除单独的角速度输入与旧十字左右旋转按键）；
   - **左侧虚拟方向盘（`SteeringWheelWidget`）**：保留 `D前进` / `R倒车` / `◎原地` / `⊕推拉` 四档连续摇杆拖拽控制，按 `speed = max_speed` 叠加可控角速度（`0.05 rad/s`）；支持鼠标滚轮忽略、松手/窗口失焦即停及单次拖拽 `10 s` 安全限时；
   - **右侧 `4×2` 直线操控矩阵（支持一键切换`点击持续`/`长按运行`）**：
     - 第 1 行 **`点击持续` / `长按运行`**：互斥切换模式并持久化至 `[chassis] drive_mode`，切换时自动刹停当前连续直行；
     - 第 2 行 **`定距前进` / `定距后退`**：全程纯直线 `Wz=0.0`，结合四轮 `0.1 rpm` SDO 合成或左右平衡余轮降级 `sdo_velocity_partial` 积分累计里程与百分比进度条，内置逆向跑偏自停、断线失流自停、驻车联锁拦截与超时保护；
     - 第 3 行 **`持续前进` / `持续后退`**：在**点击持续**模式下单击启动 `Wz=0.0` 连续行驶（线程内 `20 Hz` 自动续租，直到反向切换、方向盘/定距抢占或点击 `■ 停止` / `Space`）；在**长按运行**模式下按住启动、松开或窗口失焦立即停止（且内置 UI 心跳看门狗与 `0.35 s` 工人级死人开关保活超时保护）；
     - 第 4 行 **`■ 停止` / `里程清零`**：随时急停当前连续直行、定距或方向盘控制；`里程清零` 仅在底盘静止时允许执行；
   - **贯入与剪切持续按键强制“仅长按运动”**：`penUpSustainBtn`（持续上升）、`penDownSustainBtn`（持续下降）、`cutCwSustainBtn`（持续顺转）、`cutCcwSustainBtn`（持续逆转）全部仅响应长按（`pressed` 按界面设定速度下发，`released` / 鼠标离开或窗口失焦 / `50 ms` 看门狗立即触发高优先级 `-100` `pen_stop` / `cut_stop` 并清空排队命令）；
   - **布局自动记忆与重置**：`MainWindow` 自动将窗口大小与位置（带屏幕边界保护）、深/浅主题、左栏模式（全部/底盘/贯剪）、右栏曲线模式与单曲线显隐、底部 Tab 与 SDO 折叠状态、贯入“驱动调优”/视觉“参数”抽屉状态及全部 6 组 `QSplitter` 比例记入 `[layout]` 节并在下次启动恢复；模式栏最右端提供 **`重置布局`** 按钮一键还原默认比例。
4. **D455F 自动手眼外参载入与视觉对位融合**（[vision_bridge.py](vision_bridge.py) / [vision_panel.py](vision_panel.py)）：
   - 启动时自动加载标定外参 [calib_mount_a.yaml](../hand_eye_calibration/data/calib_mount_a.yaml)（可在 `参数 ▼` 浏览并重载自定义 YAML），依据 `odom_slip_scale` 合理区间校核（`0.2722 < 0.5` 自动拦截并保持里程比例 `1.000`）；
   - `visionGroup` 新增单行外参与目标解算条（`外参:已载入`、`标定板`、`填位移`、`定距对位`），支持：
     - **左键点击 16:9 分割画面**（在标定板有效角点 `25 px` 内自动吸附并高亮）、**点击 `标定板` 自动识别 `GP290 11×8` 88 角点并定位 `C7`**、或 **点击 `visionRockTable` 石块行选取目标质心**（不吸附角点、右键清除选点）；
     - 基于帧内 RGB 内参 `calibration.profiles.rgb.intrinsics` 与 `T_C2V` 射线求交解算 `{C}/{V}` 三维坐标与纵向底盘位移 `ΔX_V (mm)`，一键 `填位移` 至底盘框或 `定距对位` 直接触发纯直线定距运动，并随 `F8` 快照写入 `vision_extrinsics`。
4. **多路串口冲突拦截**：底盘串口（`115200 8N1`）、机构 RS485 串口（`19200 8E1`）与传感器 RS485 串口（`19200 8N1`）任意两路禁止打开同一物理 COM 口，连接前及“全连”时强制校验拦截。
2. **作业驻车联锁（默认开启）**：当贯入/剪切处于采集或运动作业状态时，按压底盘移动按钮将被拦截并提示，防止探杆入土期间误触行车损坏机构；需要车轮滑转协同调试时可通过状态栏 `驻车联锁` 按钮一键切换。
3. **全局总急停（红色按钮 / `Space` / `Esc`）**：一键同步下发底盘 10 帧零速停车、贯入+剪切 `-100` 最高优先级急停，并停止全部采集开关。
4. **采集线程级超限保护**：50 Hz 采样线程检测到拉压力或扭矩超过设定上限时，不等待 Qt 绘图循环，立即直接投递高优先级急停并暂停对应采集；拉压力/扭矩默认值与实装传感器硬上限均统一封顶为 **`50.0 N` / `2.00 N·m`**（`main_window.ui` 控件范围与 `OverloadProtection.set_limits()` 双重钳位，旧超限 INI 参数加载时自动压回并写盘）。
5. **保留既有安全保护**：底盘保持按住移动、松开/失焦/超时即停、关闭前连发 10 帧零速停止帧；贯入无接近开关依赖，使用自身编码器位置反向软件回零。
6. **贯入防失步反转与高速实机优化**：`PenetrationMotorController` 依据实机联调将默认参数更新为 **开环电流 `1500 mA`、`5000` 细分（`25000` 脉冲/mm，将脉冲频宽减半至 `50 kHz @ 2 mm/s`）、起速 `100 rpm`、加减速 `100 ms / 100 ms`、确认停稳后延时 `0.08 s`、`0x0039` 使能软启动延时 `0.25 s`、`5 ms` 帧间保护**；增加连接态 `sync_from_hardware()`、基于实时 `0x0037==0` 的真停稳轮询（替代纯时间推算）、`0x0038=2` 安全映射为 `0`（防速度模式停不住并引发反转失控）、`0x0033` 与目标位置同号对齐、`0x001E/0x001F` 与 `0x0039` 去重下发；同时在 `penGroup` 内置默认折叠的 **驱动调优** 抽屉（v1 旧默认 INI 自动迁移至 v2 实测参数、支持自定义与 `恢复默认`；超 `2.0 mm/s` 提示 `[高速]` 并将实时配置与折算脉冲频率记入运行日志）。

## 界面结构（方案 A · 三栏融合总控）与二次开发扩展

- **顶栏（单行高密度连接与安全通栏）**：1 行紧凑集成底盘/机构/传感器三路均等加宽串口框（自动放宽下拉列表显示全称）、`485/4716` 模式切换、视觉识别开关、`刷新/全连`、`驻车:开`、`超限:开`、`主题/退出` 与红色 `全局急停(Space)`（`Space/Esc` 仅用于急停，不触发存图且不误关相机）。
- **左栏（`leftColumnSplitter` 纵向通高，`~428 px` 基准宽）**：上方 `controlScrollArea` 集成面板模式切换与最右侧 **`重置布局`** 按钮、底盘控制卡（顶部 `线速度(mm/s)` + `位移(mm)`，中段左侧 `SteeringWheelWidget` 虚拟方向盘 + 右侧 `4×2` `点击持续/长按运行`、`定距前进/定距后退`、`持续前进/持续后退`、`■ 停止/里程清零`，底部进度条/累计里程 `X`）、贯入与剪切控制卡片（`持续上升/下降`、`持续顺转/逆转` 均为长按运动、松开即停）；下方 `logGroup` 常驻 **运行日志与安全提示**（`logEdit` + `safetyFootNote`）。
- **右工作区（`rightMainSplitter` 上 81% / 下 19%）**：
  - 上半区水平分为 **中栏 (`57%`)** 与 **右栏 (`43%`)**（`upperWorkSplitter`）：
    1. **中栏 D455F 居中三段（上实时物理量 / 中视频流 / 下识别结果）**：
       - 顶部 `monitorGroup` 双行显示：第 1 行 7 张物理量砖块（`线速度 Vx`、`角速度 Wz`、`母线电压`、`贯入位移`、`剪切角度` 及暖琥珀色 `拉压力 F` / `扭矩 T`；`Vx/Wz` 与 `F8` 工况快照优先由四轮 `0.1 rpm` SDO 合成 `D=0.15 m` 高精度车速，缺帧或过期回退 24B 标准帧）；第 2 行集成 `连IMU/断IMU` 开关、三联 `D455F 加速度 / 角速度 / 倾角` 卡及 `F清零 / T清零 / 全部清零`；
       - 中部 `visionGroup`：单行工具栏（`开始识别/停止`、`近距`、`稀疏≈`、`框选基准`、`自动基准`、`参数 ▼` 折叠抽屉含外参 YAML 选择、`保存当前组 (F8)` 及遥测/基准状态）＋ 单行外参/目标栏（`外参:已载入`、`ΔX` 与 `{V}` XYZ 读数、`标定板`、`填位移`、`定距对位`）＋ 单路放大 `16:9` 同帧石块分割与三维尺寸画布（`result_view`，支持直接框选基准 ROI、左键选点解算与角点/靶标叠绘）；按 `F8` 保存同帧点云与 `rover_snapshots/*_rover_context.json`；
       - 底部 `rockResultGroup`：9 列石块测量结果表（`visionRockTable`，支持单击行直接选取石块质心解算 `{V}` 坐标与纵向位移）。
    2. **右栏上下排列实时曲线区（`curvePairSplitter` 纵向）**：启动**默认显示 `贯入+剪切` 上下 `1:1` 排列双曲线**，顶部支持一键切换 `50 Hz 波形`（F/T 双子图满幅）或 `三图同屏`（`贯入 / 剪切 / 50 Hz` 上中下纵向三联）。
  - 底部 `bottomPanelFrame`（跨越中+右工作区宽）：默认 `四轮 10 Hz SDO` 9 列居中表格（`sdoMonitorGroup`），支持切换 `24B 帧 / 扩展 SDO` 诊断页及一键 `收起底盘区`。
- **扩展接口**：调用 `window.register_extension_tab(title, control_widget, plot_title=None, plot_widget=None)` 即可向左侧面板及可选右侧曲线区动态注册新功能页。
