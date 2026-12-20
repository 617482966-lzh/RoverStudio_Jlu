# RoverStudio_Jlu · 车—探—视融合总控系统技术说明（Agent / 二次开发入口）

> **当前主入口**：[fusion_control/main.py](../../fusion_control/main.py)（绝对路径：`c:\Users\www61\OneDrive\JLU\pycharm_code\RoverStudio_Jlu\fusion_control\main.py`）  
> **推荐文档位置**：[docs/guides/FUSION_CONTROL_AGENT_GUIDE.md](FUSION_CONTROL_AGENT_GUIDE.md)  
> **适用对象**：后续接手开发、集成调试或跨仓库联调的 AI Agent 与工程师。本文仅描述已实现并落盘的当前代码与已验证边界。

---

## 1. 工程定位、环境与开发红线

| 项目 | 数值 / 路径 | 说明 |
|---|---|---|
| 当前工程根目录 | `c:\Users\www61\OneDrive\JLU\pycharm_code\RoverStudio_Jlu` | 唯一继续开发的工程根目录；**禁止**改动 `C:\Users\www61\Desktop\Hao` |
| 融合总控入口 | `c:\Users\www61\OneDrive\JLU\pycharm_code\RoverStudio_Jlu\fusion_control\main.py` | 一键启动脚本：[run_fusion_gui.cmd](../../run_fusion_gui.cmd) |
| Python 运行环境 | `C:\Users\www61\anaconda3\envs\common\python.exe` | 需含 `PySide6`、`pyserial`、`pycparser`、`matplotlib`、`numpy`、`openpyxl` |
| 打包规范文件 | [fusion_control/rover_fusion_control.spec](../../fusion_control/rover_fusion_control.spec) | PyInstaller `--noconfirm` 入口配置 |
| 外部视觉工程根目录 | `C:\Users\www61\OneDrive\JLU\pycharm_code\d455f_v1` | 可通过环境变量 `D455F_PROJECT_ROOT` 覆盖；仅惰性引用 `d455f.v2` |
| 只读归档目录 | `diagnostics/firmware_legacy_20261205/`、`docs/archive/` | 只读保留；STM32 当前源码与构建在 `car/` 与 `car/build/` |

### 关键开发与硬件安全红线
1. **无接近开关硬件**：机构无接近开关 A 传感器，严禁回引接近开关相关逻辑；贯入与剪切回零均基于各自编码器软件回零。
2. **底盘控制与监测分离**：底盘运动控制走 `50 Hz PDO`（`ControlSession`）；四轮状态监测走主控主动轮询、上位机被动接收的只读 `SDO` / `E4` 压缩帧（目标 `10 Hz`）。禁止在固件 ISR 中解析应用协议或阻塞等待电机响应。
3. **快捷键严格隔离**：`Space` / `Esc` 全局事件过滤器固定用于**全局急停**（同时停底盘、贯入、剪切并关闭采集），**不得**触发视觉存图或关闭识别会话；`F8` 专用于触发 D455F 同帧视觉 + 车探力学上下文联动保存，**不得**引发急停。
4. **源码编码约束**：修改 `car/` 原始 STM32 C 文件前须检查编码（多为 GBK/CP936），禁止全工程批量转码；`fusion_control/` 均采用 UTF-8。

---

## 2. 四通道并发与交互整体架构

```mermaid
flowchart LR
    UI["FusionMainWindow / MainWindow\n(Qt 主线程 · 方案1四层UI)"] --> CTRL["AppController\n(冲突校验 / 驻车联锁 / 急停 / 联动快照)"]
    CTRL --> W1["ChassisSerialWorker (QThread)\n115200 8N1 · 50Hz PDO + E4/SDO被动解析"]
    CTRL --> W2["PenMotorWorker (QThread)\n19200 8E1 · SharedSerialBus + 25Hz轮询"]
    CTRL --> W3["DaqSensorWorker (QThread)\n50Hz · RS485(19200 8N1自探测) / USB-4716"]
    CTRL --> VC["VisionBridgeController\n30ms轮询 · 惰性加载 d455f.v2"]
    W3 -->|"Observe 50Hz"| OVP["OverloadProtection\n线程级超限直发 urgent=True 急停"]
    OVP -->|"pen_stop / cut_stop (-100)"| W2
    W2 -->|"Slave 1 / Slave 2"| BUS["SharedSerialBus (RLock)"]
    VC -->|"F8 同步写盘 + sidecar"| SNAP["samples/* + rover_snapshots/*_rover_context.json"]
```

---

## 3. `fusion_control/main.py` 核心实现解析

### 3.1 启动路径隔离
`main.py` 启动时按顺序注入 `PROJECT_ROOT`、`PEN_ROOT`、`PEN_VENDOR`、`BUNDLE_DIR`、`THIS_DIR` 到 `sys.path`，并**刻意不将 `pen/apps/penetrometer_control_v2` 放入顶层 `sys.path`**，避免其同名 `main_window`、`plot_renderer` 等模块遮蔽融合界面组件；仅由 [fusion_control/plot_renderer.py](../../fusion_control/plot_renderer.py) 按路径显式加载性能绘图器。

### 3.2 核心常量清单
| 常量名 | 值 | 用途 |
|---|---|---|
| `WINDOWS_APP_USER_MODEL_ID` | `"JLU.RoverStudio.FusionControl.V1"` | Windows 任务栏图标分组标识 |
| `SENSOR_POLL_INTERVAL_S` | `0.02` | 二维力/扭矩传感器目标采集周期（`50 Hz`） |
| `MOTOR_POLL_INTERVAL_S` | `0.04` | 贯入/剪切电机编码器目标轮询周期（`25 Hz`） |
| `SLAVE_FAIL_THRESHOLD` | `2` | 单从站连续失败阈值（达 `2` 次触发退避） |
| `SLAVE_BACKOFF_SECONDS` | `2.0` | 离线/无应答从站退避重连间隔（避免拖慢另一从站） |

### 3.3 核心类与线程职责
1. **`OverloadProtection`**：
   - 使用 `threading.RLock()` 在采集线程 `50 Hz` 数据到达时实时比对 `|F| > force_limit`（默认与硬上限均为 `50.0 N`，`MAX_FORCE_LIMIT_N = 50.0`）与 `|T| > torque_limit`（默认与硬上限均为 `2.00 N·m`，`MAX_TORQUE_LIMIT_NM = 2.0`），带各自锁存（`latched`）防抖及 `set_limits()` 钳位；
   - 一旦超限，不等待 Qt 绘图定时器，**在采集线程内直接回调** `AppController._on_overload_stop()` 向 `PenMotorWorker` 投递 `urgent=True`（优先级 `-100`）停机指令，并发出 `tripped` 信号暂停对应采集与更新状态栏。
2. **`ChassisSerialWorker(QThread)`**：
   - 串口固定 `115200 8N1`、`DTR=False`、`RTS=False`、`write_timeout=0.05`；
   - 主循环 `5 ms` 节拍分别执行 `_step_distance_move()` 与 `_step_continuous_drive()`（共用 `_drive_linear_session()` 仅纯直线 `Wz=0.0`、`20 Hz` 自动续租防 `10 s` 租约停顿；支持点击持续 `click` 与长按 `hold` 两种模式，其中长按模式额外受 `0.35 s` UI 死人开关保活超时保护；定距另内置逆向/失流/超时自动刹停）、`session.tick(link)`（`50 Hz PDO` 发送、超时停机与 `10 帧` 零速停止）及被动 `link.read(...) -> session.receive(data)` 解析 `24B` 底盘帧与 `E4` SDO 动态反馈，并调用 `_update_odometry()` 依据 `resolve_chassis_velocity()`（支持 `sdo_velocity`、`sdo_velocity_partial` 余轮降级与 `24B` 回退）连续积分底盘纵向累计里程 `odom["x_mm"]`；
   - 每 `0.1 s` 发送 `build_snapshot()`（含 `odom`、`distance_move` 进度与 `continuous_drive` 含 `mode` 状态）刷新 `MainWindow`（`vxVal` / `wzVal` / `chassisOdomLabel` / `chassisMoveProgressBar` / `chassisFwdBtn`/`chassisBwdBtn` 连续激活高亮 / `chassisFrameDetail`）；异常断开时 `cancel_all_auto_motion()` 与 `best_effort_stop(link)` 尽力写入零速帧。
3. **`DaqSensorWorker(QThread)`（别名 `SensorWorker`）**：
   - 支持 **`SENSOR_MODE_RS485`**（`pen.sensor_2`，默认 `19200 8N1` 并调用 `autodetect_baudrate()` 自适应探测 `19200 / 115200 / 57600 / 9600`）与 **`SENSOR_MODE_DAQ`**（`pen.daq_sensor`，研华 USB-4716）双模式切换；
   - 通过无锁 `SimpleQueue`（`_zero_queue`）在采样线程安全串行执行 `zero_force` / `zero_torque` / `zero_all`，不阻塞 UI；
   - RS485 通信连续异常达 `15` 次时自动复探波特率与重连恢复。
4. **`PenMotorWorker(QThread)`**：
   - 独占打开贯入/剪切共用 RS485 串口（`SharedSerialBus.open_port`，`19200 / 8E1` + `RLock`），分别构建 `PenetrationMotorController(slave=1)` 与 `CutMotorController(slave=2)`；
   - 使用 `queue.PriorityQueue`：`urgent=True` 以优先级 `-100` 排在所有普通命令（`10`）之前，且提交 `emergency_all` / `pen_stop` / `cut_stop` / `disconnect` 时**同步清空队列中排队待发的普通运动指令**；
   - 独立针对 `pen` 与 `cut` 分别执行 `_poll_slave()` 退避隔离，避免单轴断电拖累另一轴或指令响应；
   - **全部支持指令（`dispatch`）**：
     - 贯入：`pen_up_dist(spd, dst)`、`pen_down_dist(spd, dst)`、`pen_up_sustain(spd)`、`pen_down_sustain(spd)`、`pen_stop`、`pen_home(spd)`、`pen_zero_pos`
     - 剪切：`cut_cw_dist(spd, ang)`、`cut_ccw_dist(spd, ang)`、`cut_cw_sustain(spd)`、`cut_ccw_sustain(spd)`、`cut_stop`、`cut_home(spd)`、`cut_zero_pos`
     - 系统：`emergency_all`（依次急停贯入与剪切）、`disconnect`
5. **`D455fImuWorker(QThread)`**（[fusion_control/d455f_imu.py](../../fusion_control/d455f_imu.py)）：
   - 仅打开 RealSense `Motion Module`（`accel 100 Hz` / `gyro 200 Hz`，`motion_xyz32f`，原生 `rs.frame_queue(64)`），内置最多 3 次 Windows UVC `HResult 0x8007001f` 瞬时失败自动重试与安全释放（未接硬件立即报错中止不空等），不占用 `RGB Camera` / `Stereo Module`，支持独立连接或与 D455F 视觉识别并发出流；
   - 按光学坐标系（`+X右/+Y下/+Z前`）解算 `Pitch` / `Roll` 倾角并约 `20 Hz` 推送至主界面 `imuBarLayout`；启动真实视觉识别时若 IMU 尚未连接会自动尝试拉起，关机与 `F8` 快照（`d455f_imu` 字段）均同步纳入。
6. **`AppController(QObject)`**：
   - **三路串口冲突拦截**：底盘（`115200 8N1`）、机构（`19200 8E1`）、RS485 传感器（`19200 8N1`）任意两路在单路连接或 `全连` 时禁止打开同一物理 COM 口；
   - **作业驻车联锁（`parkInterlockBtn` 默认开启）**：当贯入/剪切正在采集或处于运动状态（`is_pen_operation_active()`）时，拦截底盘方向盘、持续直行与定距下发；反之启动贯入/剪切或采集时通过 `_enforce_park_interlock_on_pen_start()` 自动刹停运行中的底盘；
   - **方向盘 + 持续直行（点击/长按双模式）+ 纯直线定距与 D455F 外参联动**：接入 `chassis_steering_started/changed/released`（含 `10 s` 单次按住到期后 `_steering_hold_expired` 防误复启，以及 `GEAR_SPIN`/`GEAR_JOYSTICK` 经过中心死区仅停机不断开拖拽）、`chassis_continuous_drive_requested`、`chassis_hold_drive_requested`（保活心跳转调 `refresh_continuous_hold_lease()`）及 `chassis_drive_mode_changed`（切模式立即停机）；贯入/剪切“持续上升/下降/顺转/逆转”均改为长按触发、松开或失焦发 `-100` 急停；自动同步 [calib_mount_a.yaml](../../hand_eye_calibration/data/calib_mount_a.yaml) 并校核 `odom_slip_scale`（`<0.5` 时维持比例 `1.000`）；支持 `detect_vision_calibration_board()`、`select_vision_target_pixel()`、`select_vision_rock_target()` 解算 `{C}/{V}` 三维坐标与纵向位移 `dx_mm`，以及 `填位移` / `定距对位` 触发底盘纯 X 向定距（`Wz=0.0`）；
   - **全局急停（`global_emergency_stop()`）**：同时复位方向盘、执行 `chassis_worker.cancel_all_auto_motion(...)` + `session.stop(...)`、向机构投递 `emergency_all (urgent=True)` 并关闭贯入/剪切采集开关；
   - **数据导出与联动快照**：`save_pen_data` / `save_cut_data` 流式导出 `.xlsx`（`export_points_xlsx`）；`collect_rover_context_snapshot()` 汇总底盘速度/电压/纵向里程/定距与持续直行状态、四轮 SDO 有效字段、贯入位移/剪切角度、力/扭矩实时值与峰值，以及 `vision_extrinsics` 与 `active_target`，供 `F8` 保存时透传给 `VisionBridgeController`；
   - **安全关机生命周期**：`FusionMainWindow.closeEvent` 调用 `controller.request_shutdown()`，若仍有活跃串口/传感器/视觉会话或后台存盘线程，先忽略关闭并触发全停与断开，待 `_finish_pending_close()` 确认全部退出后再关闭窗口。

---

## 4. `fusion_control/` 其余核心模块与方案 A 界面结构

| 模块 | 文件 | 核心功能与设计细节 |
|---|---|---|
| **UI 布局定义** | [main_window.ui](../../fusion_control/main_window.ui) | `方案 A · 三栏融合总控`：`topHeaderFrame` 单行等宽串口总线栏 + 左侧纵向 `leftColumnSplitter`（顶部模式栏含最右侧 `重置布局 (resetLayoutBtn)`；上 `controlScrollArea` 操控区：底盘 4 列紧凑 `线速度(mm/s)`/`位移(mm)` + 左 `steeringWheelPlaceholder` + 右 `4×2` `chassisLinearPadWidget` 含 `点击持续/长按运行`、`定距前进/后退`、`持续前进/后退`、`■ 停止/里程清零` + `里程/进度条`、贯入与剪切及各自长按持续按钮 / 下 `logGroup` 运行日志与安全提示，`~428 px` 基准宽）+ 右侧 `rightMainSplitter`（上 `81%` 为 `upperWorkSplitter` `[57% 中栏 centerVisionPanel | 43% 右栏 curvesPanelFrame]`；下 `19%` 为跨越中+右的 `bottomPanelFrame` 底盘四轮 SDO / 24B诊断页） |
| **主窗口逻辑与样式** | [main_window.py](../../fusion_control/main_window.py) | `DARK_STYLE` / `LIGHT_STYLE` 双主题（含 `gearBtn_*`、`chassisDriveClickBtn/HoldBtn` 及持续按键 `[active="true"]` 橙色激活高亮）；安装左侧 `SteeringWheelWidget` + 右侧 `4×2` 直线控制矩阵（`clicked`/`pressed`/`released` 与 `50 ms` 统一按压看门狗，底盘支持 `click`/`hold` 双模式切换与 `[chassis] drive_mode` 记忆，贯入与剪切持续按键强制仅长按运动，失焦/松手/急停/断线立即停机），自动将旧版 `.ini` 中的 `m/s` 线速度迁移为 `mm/s`；新增 `[layout]` 自动持久化与恢复（窗口几何/尺寸、`6` 组 `QSplitter`、主题、控制模式、曲线显隐、底部 Tab 与抽屉折叠状态）及 `reset_layout_to_default()`；启动自动加载 `calib_mount_a.yaml` 外参并在 `100 ms` 刷新中同步更新 `chassisOdomLabel` 与 `chassisMoveProgressBar` |
| **D455F IMU 线程** | [d455f_imu.py](../../fusion_control/d455f_imu.py) | `D455fImuWorker` + `RealSenseMotionBackend`：惰性打开 `Motion Module` 原生队列读取加速度/陀螺仪（内置 `0x8007001f` 退避重试）并按重力 EMA 解算 `Pitch/Roll`；支持注入 `backend_factory` 或 `rs_module` 离线单测 |
| **方向盘操控组件** | [steering_wheel.py](../../fusion_control/steering_wheel.py) | 在融合总控底盘区左侧恢复启用（`D前进`/`R倒车`/`◎原地`/`⊕推拉` 四档连续控制、滚轮忽略、失焦与 `10 s` 限时保护），同时继续供根目录独立 [chassis_control_gui.py](../../chassis_control_gui.py) 复用 |
| **串口指纹识别** | [port_selector.py](../../fusion_control/port_selector.py) | 按实测硬件指纹自动优选：`COM9` 底盘（`CH9102` `1A86:55D4` `SER=5A37020565`）、`COM5` 机构（`CH344 SERIAL-B`/`MI_02`）、`COM8` 传感器（`CH344 SERIAL-C`/`MI_04`）；优先恢复 `.ini` 记忆端口并排斥蓝牙 `BTHENUM` |
| **视觉惰性桥接** | [vision_bridge.py](../../fusion_control/vision_bridge.py) | `VisionBridgeController` + 手眼外参桥接：`load_d455f_extrinsics()` 校验加载 `calib_mount_a.yaml`；`build_rgbd_from_vision_frame()` 提取帧内 RGB 内参与未对齐保护（`depth_mm=None` + `ray_plane`）；`detect_board_on_vision_frame()` / `solve_target_on_vision_frame()` / `solve_board_corner_on_vision_frame()` 复用 `hand_eye_calibration` 纯算法解算 `{C}/{V}` 坐标与纵向位移 `ΔX_V`；`F8` sidecar 写入 `rover_context`（不修改原样本 `sha256.json`） |
| **视觉交互面板** | [vision_panel.py](../../fusion_control/vision_panel.py) | `VisionMeasurementPanel(QWidget)` + `VisionAspectPreview`：纵向 `visionBodySplitter`；工具栏下方新增单行 `extrinsics_bar`（`外参:已载入` 徽章、`ΔX` 与 `{V}` XYZ 读数、`标定板`/`填位移`/`定距对位` 按钮）；`params_drawer` 增设 `外参YAML` 选择/重载；`result_view` 支持左键选点（标定板内角点 `25 px` 内自动吸附）、右键清点、叠绘 `11×8` 角点网格与橘色目标十字标；`visionRockTable` 支持点击行选择石块质心 |
| **高性能曲线代理** | [plot_renderer.py](../../fusion_control/plot_renderer.py) | 动态加载 `pen/apps/penetrometer_control_v2/plot_renderer.py` 的 `XYCurvePlotRenderer` 与 `TimeSeriesPlotRenderer`（像素分箱极值包络 + blit 增量绘制 + 隐藏画布零开销跳过） |

---

## 5. 供其他 Agent 读取的完整文件链接与路径索引

### 5.1 `fusion_control/` 融合总控核心文件
- [fusion_control/main.py](../../fusion_control/main.py) — `c:\Users\www61\OneDrive\JLU\pycharm_code\RoverStudio_Jlu\fusion_control\main.py`
- [fusion_control/main_window.py](../../fusion_control/main_window.py) — `c:\Users\www61\OneDrive\JLU\pycharm_code\RoverStudio_Jlu\fusion_control\main_window.py`
- [fusion_control/main_window.ui](../../fusion_control/main_window.ui) — `c:\Users\www61\OneDrive\JLU\pycharm_code\RoverStudio_Jlu\fusion_control\main_window.ui`
- [fusion_control/vision_bridge.py](../../fusion_control/vision_bridge.py) — `c:\Users\www61\OneDrive\JLU\pycharm_code\RoverStudio_Jlu\fusion_control\vision_bridge.py`
- [fusion_control/vision_panel.py](../../fusion_control/vision_panel.py) — `c:\Users\www61\OneDrive\JLU\pycharm_code\RoverStudio_Jlu\fusion_control\vision_panel.py`
- [fusion_control/d455f_imu.py](../../fusion_control/d455f_imu.py) — `c:\Users\www61\OneDrive\JLU\pycharm_code\RoverStudio_Jlu\fusion_control\d455f_imu.py`
- [fusion_control/steering_wheel.py](../../fusion_control/steering_wheel.py) — `c:\Users\www61\OneDrive\JLU\pycharm_code\RoverStudio_Jlu\fusion_control\steering_wheel.py`
- [fusion_control/port_selector.py](../../fusion_control/port_selector.py) — `c:\Users\www61\OneDrive\JLU\pycharm_code\RoverStudio_Jlu\fusion_control\port_selector.py`
- [fusion_control/plot_renderer.py](../../fusion_control/plot_renderer.py) — `c:\Users\www61\OneDrive\JLU\pycharm_code\RoverStudio_Jlu\fusion_control\plot_renderer.py`
- [fusion_control/README.md](../../fusion_control/README.md) — `c:\Users\www61\OneDrive\JLU\pycharm_code\RoverStudio_Jlu\fusion_control\README.md`
- [fusion_control/rover_fusion_control.spec](../../fusion_control/rover_fusion_control.spec) — `c:\Users\www61\OneDrive\JLU\pycharm_code\RoverStudio_Jlu\fusion_control\rover_fusion_control.spec`
- [fusion_control/tests/test_fusion_control.py](../../fusion_control/tests/test_fusion_control.py) — `c:\Users\www61\OneDrive\JLU\pycharm_code\RoverStudio_Jlu\fusion_control\tests\test_fusion_control.py`

### 5.2 根目录底盘通信模块、启动入口与约定文档
- [chassis_control.py](../../chassis_control.py) — 底盘 `ControlSession`（`50 Hz` 保活租约、关闭前 10 帧零速停车、收帧聚合及 `chassis_velocity` 高精度 SDO 车速合成）
- [chassis_diagnostic.py](../../chassis_diagnostic.py) — `24B` 底盘反馈帧 + SDO 动态速度混合编解码（`encode_command` / `TelemetryParser.record_chunk`）
- [can_sdo_feedback.py](../../can_sdo_feedback.py) — `E2`/`E3`/`E4` 扩展帧、`OBJECTS` 47 项 SDO 对象目录解析、`crc16_ccitt` 及公共 `resolve_chassis_velocity()`（`D = 0.15 m`, `0.1 rpm`）
- [can_motor_feedback.py](../../can_motor_feedback.py) — 四轮电机状态解码与流同步
- [chassis_control_gui.py](../../chassis_control_gui.py) — 独立底盘控制 GUI 参考（同步复用 `SteeringWheelWidget`）
- [run_fusion_gui.cmd](../../run_fusion_gui.cmd) — 一键启动融合总控 GUI 脚本
- [AGENTS.md](../../AGENTS.md) — 全仓库开发约定与编码/归档规范
- [CODEX_HANDOFF.md](../../CODEX_HANDOFF.md) — 最新工程交接状态（`c:\Users\www61\OneDrive\JLU\pycharm_code\RoverStudio_Jlu\CODEX_HANDOFF.md`）
- [README.md](../../README.md) — 工程总入口说明

### 5.3 贯入/剪切与传感器子工程（`pen/`）
- [pen/serial_bus/manager.py](../../pen/serial_bus/manager.py) — `SharedSerialBus`（`19200 8E1` 共享 RS485 串口复用与 `RLock`）
- [pen/penetration_motor_control/communication.py](../../pen/penetration_motor_control/communication.py) / [controller.py](../../pen/penetration_motor_control/controller.py) — Slave 1 贯入电机驱动与编码器回零
- [pen/cut_motor_control/communication.py](../../pen/cut_motor_control/communication.py) / [controller.py](../../pen/cut_motor_control/controller.py) — Slave 2 剪切电机驱动与定角/连续/回零控制
- [pen/sensor_2/communication.py](../../pen/sensor_2/communication.py) / [controller.py](../../pen/sensor_2/controller.py) — 二维力/扭矩 RS485 驱动（`19200 8N1` 默认 + 多波特率探测 + `0x01C2`/`0x005E` 读写与独立清零）
- [pen/daq_sensor/communication.py](../../pen/daq_sensor/communication.py) / [controller.py](../../pen/daq_sensor/controller.py) — 研华 USB-4716 采集卡驱动与通道清零
- [pen/apps/penetrometer_control_v2/plot_renderer.py](../../pen/apps/penetrometer_control_v2/plot_renderer.py) — `TimeSeriesPlotRenderer` / `XYCurvePlotRenderer` 原实现
- [pen/README.md](../../pen/README.md) / [pen/项目文件夹说明.md](../../pen/项目文件夹说明.md) — `pen/` 独立工程文档

### 5.4 协议、数据清单、文档索引与会话记录（`docs/` & `protocol/`）
- [docs/README.md](../README.md) — `docs/` 文档导航页
- [docs/protocols/CAN_SDO反馈协议.md](../protocols/CAN_SDO反馈协议.md) — CAN-FD SDO 查询与 `E2/E3/E4` 回传协议
- [docs/reference/当前可读数据清单.md](../reference/当前可读数据清单.md) — 整车与电机可读测量清单
- [docs/guides/CHASSIS_GUI_README.md](CHASSIS_GUI_README.md) — 底盘 GUI 使用说明
- [docs/guides/目录与归档说明.md](目录与归档说明.md) — 文件分类与 `scripts/organize_files.py` 归档规则
- [protocol/motor_sdo_objects.json](../../protocol/motor_sdo_objects.json) — 固件/上位机共享 47 项 SDO 对象目录
- [docs/SESSION_LOG.md](../SESSION_LOG.md) — 历次任务变更与实测验证流水
- [docs/conversations/2026-12-13.md](../conversations/2026-12-13.md) — 最近界面选型与布局/字体定型对话摘要

### 5.5 STM32 固件脚本（`car/`）与外部 `d455f_v1` 视觉工程
- [car/scripts/build.ps1](../../car/scripts/build.ps1) — 固件 CMake 构建入口（`debug|release`）
- [car/scripts/export-sdo-objects.py](../../car/scripts/export-sdo-objects.py) — 校验 `protocol/motor_sdo_objects.json` 与固件一致性的脚本（`--check`）
- [car/scripts/run-regressions.ps1](../../car/scripts/run-regressions.ps1) — 原生 C 与上位机回归入口
- 外部视觉工程桥接目标（绝对路径）：
  - `C:\Users\www61\OneDrive\JLU\pycharm_code\d455f_v1\d455f\v2\session.py`（`MeasurementSession`, `STATUS_TEXT`）
  - `C:\Users\www61\OneDrive\JLU\pycharm_code\d455f_v1\d455f\v2\storage.py`（`MeasurementWriter`, RGB-D / Mask / PLY+NPZ / `sha256.json`）
  - `C:\Users\www61\OneDrive\JLU\pycharm_code\d455f_v1\d455f\v2\gui.py`
  - `C:\Users\www61\OneDrive\JLU\pycharm_code\d455f_v1\programs\v2\measurement\live_rock_measurement_gui.py`
  - `C:\Users\www61\OneDrive\JLU\pycharm_code\d455f_v1\docs\LIVE_ROCK_MEASUREMENT_V2_GUIDE.md`
  - `C:\Users\www61\OneDrive\JLU\pycharm_code\d455f_v1\docs\V2_SPARSE_DEPTH_DIMENSION_PLAN.md`

---

## 6. 常用启动、全量离线回归与打包命令

```powershell
# 1. 启动融合总控 GUI（也可直接双击根目录 run_fusion_gui.cmd）
& "C:\Users\www61\anaconda3\envs\common\python.exe" "fusion_control\main.py"

# 2. 融合总控单元测试（含布局几何、F8快照、Space急停隔离与表头/按钮字宽防裁切检查）
$env:QT_QPA_PLATFORM='offscreen'; & "C:\Users\www61\anaconda3\envs\common\python.exe" -m unittest discover -s fusion_control/tests -v

# 3. 贯入/剪切与传感器单元测试
$env:QT_QPA_PLATFORM='offscreen'; & "C:\Users\www61\anaconda3\envs\common\python.exe" -m unittest discover -s pen/tests -v

# 4. SDO 对象目录与底盘协议单元测试
& "C:\Users\www61\anaconda3\envs\common\python.exe" car/scripts/export-sdo-objects.py --check
$env:QT_QPA_PLATFORM='offscreen'; & "C:\Users\www61\anaconda3\envs\common\python.exe" -m unittest discover -s tests -v

# 5. PyInstaller 单目录打包（可选）
pyinstaller --noconfirm "fusion_control\rover_fusion_control.spec"
```

### 当前已验证边界说明
- **已验证（离线 / 模拟替身 / 离屏 GUI 实渲）**：`fusion_control/tests` **20 项 OK（11.630 s）**、根目录 `tests` **149 项 OK（6.418 s，含 3 项 [check_four_wheel_sdo_online.py](../../scripts/check_four_wheel_sdo_online.py) 自检测试）**、`pen/tests` **18 项 OK（2.076 s）**、`export-sdo-objects.py --check` **47 对象 PASS**（未改动 `hand_eye_calibration/`，其 **38 项 OK / 150.810 s**）；`1920×1080` Dark / `1280×760` Light 离屏双主题截图与几何断言实测 `controlScrollArea` 水平滚动条 `maximum == 0`，方向盘与 `4×2` 右侧控制阵等高对齐（`140 px`）、`重置布局` 与各组按键无裁切或溢出。
- **待现场实机验证**：运行 `check_four_wheel_sdo_online.py --port COM9` 或打开融合界面核查恢复供电后 D 轮与 A/B/C 三轮全在线 `fresh=True`、`sdo_velocity` 及四轮 `CURRENT` 电流可读性（供 7.2 节四轮电流对比试验），并接入贯入/剪切（`COM5`）、传感（`COM8`/`USB-4716`）与 D455F 开展整机实操联调（含 `50.0 N / 2.00 N·m` 超限联锁与长按启停手感）。
