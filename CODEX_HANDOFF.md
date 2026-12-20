# RoverStudio_Jlu 当前交接

更新日期：2026-12-20（Asia/Shanghai）。本目录是唯一继续开发的工程根目录。

## 最新状态：第 7 章整车试验软件规划第一阶段开发与首轮实机连机验证完成（2026-12-20）

在不改动 `car/`、`pen/`、`hand_eye_calibration/`（含 [calib_mount_a.yaml](hand_eye_calibration/data/calib_mount_a.yaml)）、[chassis_control.py](chassis_control.py)、外部 `d455f_v1/` 源码、第 6 章原始数据及原有桌面 `.xlsx` / `F8 samples/` 兼容行为的前提下，完成第 7 章整车试验第一阶段全部 4 项离线模块开发、模型导出、全量离线回归及首轮实机硬件联机验证（实机 `COM9` SDO + 实机 D455F `SN=253443060770` + `COM8` RS485 传感器 `F8` 抓帧实测）：

### 本轮实机硬件验证实测记录（2026-12-20）

1. **`COM9` 底盘四轮 SDO 被动零 TX 全在线自检（[scripts/check_four_wheel_sdo_online.py](scripts/check_four_wheel_sdo_online.py)）**：
   - 运行 `python scripts/check_four_wheel_sdo_online.py --port COM9 --seconds 2.5`（`RX=7084 B, TX=0 B`）：**PASS** — 收到 `50` 帧 SDO + `25` 帧 24B 标准帧，速度源为 **`sdo_velocity`**，缺/过期轮为无；`A(1)/B(3)/C(2)/D(4)` 全部 `7/7 fresh=True`、电流 `+0.004 A`、母线电压 `22.02~22.40 V`、温度 `22~23°C`、状态字 `0x0437`（此前 `F8` 前底盘连接期间亦累计接收 `3,040` 帧四轮全在线 SDO 报文）。
2. **D455F 真机 `F8` 采集与 `vision_bridge` / `d455f_imu` / `rock_geometry` 全链路实测（样本 `20261220_182317_067740_71de6a`）**：
   - **`request_id` 精确匹配**：[vision_bridge.py](fusion_control/vision_bridge.py) 下发 `save_request_id = "vis_12172750000000_0001"`（`sequence=359`），与 `d455f_v1` 写入的 `metadata.json["settings"]["save_request_id"]` 及 `rover_snapshots/20261220_182317_067740_71de6a_rover_context.json["request_id"]` 完全 1:1 匹配；
   - **真机 D455F IMU + `COM8` RS485 传感器**：`accel_hz=102.0 Hz`、`gyro_hz=203.0 Hz`、`pitch_deg=-83.04°`（与 [calib_mount_a.yaml](hand_eye_calibration/data/calib_mount_a.yaml) `pitch_down_deg=82.34°` 一致）、`roll_deg=+0.57°`、`rel_yaw_deg=+1.93°`；`COM8` 力传感器 `force_n=0.28 N`、`torque_nm=0.105 N·m`；
   - **真机 `rock_geometry.py` 点云投影、凸包反投影与帧质量门控**（实拍 `2,768` 点石块，`conf=0.771`，`L=57.2 mm, W=47.7 mm`）：
     - `{D}->{C}->{V}->{B}` 映射质心 `{V}=(+165.8, -21.4) mm` → `{B}=(+165.8, -65.4) mm`（精确满足 `ΔY = -44.0 mm`），`28` 顶点凸包 `X_V=[+141.6, +202.1] mm, Y_V=[-55.2, +0.4] mm`；
     - 相对高度 `height_mm=33.4 mm`（`p98=32.8 mm`，支撑面系）/ `29.8 mm`（`{V}` 系 `Z_V`），`height_over_limit=False`（`< 140.0 mm`）；
     - `project_ground_circle_to_pixels()`（`R=60.0 mm` 保护圆）与地面凸包反投影叠加图已归档于 [diagnostics/live_f8_rock_geometry_verify_20261220.png](diagnostics/live_f8_rock_geometry_verify_20261220.png) 并经人工视觉核对吻合；
     - `assess_frame_quality()` 在整帧视野（`coverage=80.0%`）及落点保护圆目标区（`coverage=92.0%`）均返回 `decision="accept"`（`pair=-0.04 ms`, `ref_rms=0.95 mm`, `ref_inlier=99.8%`）。
   - **现场使用提示**：当前样本因未勾选 GUI 视觉参数抽屉 `近距模式`，石块顶部距离 `0.506 m` 略近于 D455F 名义近限 `0.52 m`，`d455f_v1` 报 `dimension_status="partial"`（`L/W` 有值、`H` 显示 `--`）；后续近距试验开启 `近距模式`（或将相机微调至 `0.55~0.8 m`）即可。

### 第一阶段离线模块与回归清单

1. **多源同步试验记录与统一归档器（[fusion_control/experiment_recorder.py](fusion_control/experiment_recorder.py)、[d455f_imu.py](fusion_control/d455f_imu.py)、[vision_bridge.py](fusion_control/vision_bridge.py)、[main.py](fusion_control/main.py)）**：
   - 建立 `captures/trials/<batch_id>/<run_id>/P<point_idx:02d>/A<attempt_idx:02d>/` 归档目录（支持 `start_attempt()` 试次切换）；
   - 全通道统一宿主单调时钟 `time.monotonic_ns()`（`run.json` 另记 `wall_time_iso`），经单向无锁 `queue.SimpleQueue` 后台写入：
     - `run.json`：含 `batch_id, run_id, group, soil_density, calib_yaml, probe_offset_y_in_body_mm=-44.0, force_limit_n, torque_limit_nm` 等配置与条数统计；
     - `events.csv`、`chassis.csv`（含指令/SDO反馈速度、`velocity_source`、`stale_wheels`、`odom_x_mm` 及仅新鲜有效的四轮 `CURRENT`/`VELOCITY` 与母线电压）、`imu.csv`（含 [d455f_imu.py](fusion_control/d455f_imu.py) 新增重力投影积分 `rel_yaw_deg` 与 `valid`）、`sensor.csv`（`seq`、原值/去皮值、`overload_tripped`、`valid`）、`axes.csv`（**断数/过期严禁将缓存旧值标为 `fresh=True`**）及 `vision_index.csv`；
   - 修复 [vision_bridge.py](fusion_control/vision_bridge.py) `save_current_group()` / `_pending_snapshots` FIFO 错配风险：为每次保存注入唯一 `save_request_id`（透传至 `d455f_v1` 自动生成的 `metadata.json["settings"]` 且不改动 `d455f_v1`），按显式 `request_id` 精确弹出回执并增设 `sample_save_completed` 信号；
   - [main.py](fusion_control/main.py) `AppController`、`DaqSensorWorker`、`PenMotorWorker` 无阻塞挂接可选 `ExperimentRecorder`，保持 50 Hz `OverloadProtection` 与串口轮询零磁盘 I/O。
2. **月岩 3D 点云投影与帧质量门控模块（[fusion_control/rock_geometry.py](fusion_control/rock_geometry.py)）**：
   - 只读解析 `d455f_v1` `MeasurementFrame`：筛选 `labels == i + 1 & visible & valid` 有效点（`m` → `mm`），经 `calibration["extrinsics"]["depth_to_rgb"]` 变换至 `{C}`、经 [calib_mount_a.yaml](hand_eye_calibration/data/calib_mount_a.yaml) `T_C2V` 映射至 `{V}`、并叠加 `(dx_V2B_mm=0.0, dy_V2B_mm=-44.0)` 得车体中心系 `{B}`；
   - 提取每块月岩地面 2D 凸包 `hull_v_xy` / `hull_b_xy`、最大相对高度 `height_mm`（`>= 140.0 mm` 标记 `height_over_limit=True`），提供地面保护圆反投影 `project_ground_circle_to_pixels()` 与 `draw_ground_protection_circle()`；
   - 实现 `assess_frame_quality(frame, target_v_xy=None)` 与 `FrameQualityGate`：联合检验 `pair_info["status"] == "ok"`、`frame.reference` 有效性、边缘截断及候选区深度覆盖率，不合格返回具体重拍原因并始终锁定保留首帧。
3. **第 6 章数据隐伏石块离线预测管线（[analysis/hidden_rock_73.py](analysis/hidden_rock_73.py) → [fusion_control/config/hidden_rock_logreg.json](fusion_control/config/hidden_rock_logreg.json)）**：
   - 建模特征输入严格隔离为轴向三通道 `(z_mm, force_n, t_s)`（`extract_causal_features` 签名禁止任何侧向力/弯矩输入；`aux_f_lat_n = hypot(Fx, Fy)` 仅作训练折真实触石标注核对）；
   - 扫描去重第 6 章 51 份 `.xlsx`（剔除精确重复副本 `大石块_20mm/...153648_04.xlsx` 及 `基准 #01`、单列 5 条近基准平滑未触石试次）+ `normal_baseline_penetration.csv`，在 **45 条独立试次（3 基准 + 42 有效触石）** 上按整条曲线严格因果留一交叉验证（LOOCV）：
     - **因果 4 维特征逻辑回归**（`rel_dev, excess_n, df_dz, sustain_steps`，`p >= 0.85` 连续 2 步）：**误报 `0/3 (0.0%)`**（3 条基准盲测最大概率 `0.4176 / 0.1021 / 0.1150`）、**漏报 `0/42 (0.0%)`**；
     - **单一力阈值（`50.0 N`）对比**：误报 `0/3 (0.0%)`，**漏报 `2/42 (4.8%)`**（`中石块_20mm #01` 峰值 `42.47 N`、`中石块_50mm #02` 峰值 `36.07 N`，逻辑回归均提前检出）；
     - 相对 `50.0 N` 提前预警深度（40 条触达样本）：**均值 `17.44 mm`、中位 `5.50 mm`、范围 `[0.00, 89.00] mm`**；
   - 预留 `--validate-rover-csv` CLI 入口（兼容独立 CSV 与 `ExperimentRecorder` 试次归档目录并严格剔除 `pen_fresh=False` 断数行）供后续 7.4 节车载无岩曲线离线核验。
4. **验证结论（全量离线/离屏回归通过，未进行实车串口/真机相机在线联试）**：
   - `fusion_control/tests`（`QT_QPA_PLATFORM=offscreen` + `CREATE_NO_WINDOW`）：**32 项 OK（11.164 s）**（原 20 项 + 新增 [test_chapter7_phase1.py](fusion_control/tests/test_chapter7_phase1.py) 12 项）；
   - 根目录 `tests`：**149 项 OK（6.355 s）**；`pen/tests`：**18 项 OK（2.193 s）**；`car/scripts/export-sdo-objects.py --check`：**PASS（47 objects）**；
   - **实机待办**：① 接入实车串口与 D455F 在 `7.2 / 7.3` 试车验证 `ExperimentRecorder` 实机归档目录；② 采集 `7.4` 节车载无岩贯入曲线并运行 `python analysis/hidden_rock_73.py --validate-rover-csv <path>` 核验基准跨平台兼容性。

## 历史状态：D 轮供电恢复登记、STM32 轮径固件烧录确认与过载保护上限统一 (`50.0 N` / `2.00 N·m`)（2026-12-20）

1. **D 轮（Node 4）供电故障已解决，并保留 SDO 余轮降级冗余与新增四轮全在线只读自检**：
   - D 轮供电故障现场已排除；按工程安全冗余要求，继续完整保留 [can_sdo_feedback.py](can_sdo_feedback.py) 中 `sdo_velocity_partial` 异常降级机制（当后续出现单轮瞬断且对称余轮仍新鲜时可平滑兜底）；
   - 新增只读自检脚本 [scripts/check_four_wheel_sdo_online.py](scripts/check_four_wheel_sdo_online.py)（严格零 TX、被动旁路监听，默认自动选 `CH9102` 或传 `--port COM9`）：校验 `A/B/C/D` 四轮全部 `fresh=True`、底盘速度源恢复为 `sdo_velocity`（`stale_wheels=[]`）且四轮 `CURRENT`（电流，`1/2000 A`）均可正常读取，服务于 7.2 节四轮电流对比试验。
2. **STM32 固件状态确认**：
   - `Hao_WheelDiameter = 0.15 m`（[robot_select_init.h](car/BALANCE/robot_select_init.h)）的 STM32 固件已完成烧录与实车验证（上位机 [can_sdo_feedback.py](can_sdo_feedback.py) 默认运动学轮径已对齐 `0.15 m`）。
3. **统一拉压力/扭矩过载保护硬上限与默认值为 `50.0 N` 和 `2.00 N·m`（按实装传感器量程封顶）**：
   - [fusion_control/main_window.ui](fusion_control/main_window.ui)：`penForceLimitSpin` 上限由 `500.0` 降至 `50.0`、默认值由 `16.0` 改为 `50.0`；`cutTorqueLimitSpin` 上限由 `100.00` 降至 `2.00`、默认值保持 `2.00`；
   - [fusion_control/main_window.py](fusion_control/main_window.py)：`_load_settings()` 加载旧 INI 参数若超出控件允许上限，自动将钳位后的合法值回写 `.ini` 消除历史超量程残留；
   - [fusion_control/main.py](fusion_control/main.py)：`OverloadProtection` 默认参数改为 `force_limit_n: float = 50.0, torque_limit_nm: float = 2.0`，新增 `MAX_FORCE_LIMIT_N = 50.0` / `MAX_TORQUE_LIMIT_NM = 2.0` 并在 `__init__` 与 `set_limits()` 执行 `[0.01, MAX]` + 有限值钳位。
4. **验证结论（离线单元测试与协议一致性全过；四轮全在线自检尚待在实车 `COM9` 执行）**：
   - `fusion_control/tests/test_fusion_control.py`（`QT_QPA_PLATFORM=offscreen` + `CREATE_NO_WINDOW`）：**20 项 OK（11.630 s）**（更新默认 `50.0 N / 2.00 N·m` 超限、未超限不误触发、旧 INI 上限迁移钳位及 RS485 `52.0 N` 触发用例）；
   - 根目录 `tests`：**149 项 OK（6.418 s）**（含新增 3 项 [tests/test_check_four_wheel_sdo_online.py](tests/test_check_four_wheel_sdo_online.py) 四轮全在线、`sdo_velocity_partial` 降级识别及 `CURRENT` 不支持报错用例）；
   - `pen/tests`：**18 项 OK（2.076 s）**；`car/scripts/export-sdo-objects.py --check`：**PASS（47 objects）**（`hand_eye_calibration/` 本轮未改动，上轮已过 **38 项 OK / 150.810 s**）；
   - **实机确认待办**：在实车通电后运行 `python scripts\check_four_wheel_sdo_online.py --port COM9` 并在融合界面底部 SDO 表核对 `A/B/C/D` 四轮 `7/7 项新鲜`、速度源 `SDO 0.1rpm 四轮合成` 及四轮电流读数。

## 历史状态：融合主控贯入/剪切纯长按运行 + 底盘“点击持续/长按运行”双模式切换（2026-12-20）

1. **贯入与剪切持续按键强制“仅长按运动，松开即停”（[main_window.ui](fusion_control/main_window.ui)、[main_window.py](fusion_control/main_window.py)、[main.py](fusion_control/main.py)）**：
   - 保持 `car/`、`pen/`、`hand_eye_calibration/`、[calib_mount_a.yaml](hand_eye_calibration/data/calib_mount_a.yaml)、[chassis_control.py](chassis_control.py)、[chassis_control_gui.py](chassis_control_gui.py) 与 [steering_wheel.py](fusion_control/steering_wheel.py) 原封不动；
   - `penUpSustainBtn`（持续上升）、`penDownSustainBtn`（持续下降）、`cutCwSustainBtn`（持续顺转）、`cutCcwSustainBtn`（持续逆转）移除 `.clicked` 锁存绑定并关闭 `autoRepeat`，仅在 `pressed` 时按各自设定速度（`penSpeedSpin` / `cutSpeedSpin`）触发运动并显示橙色激活高亮 `[active="true"]`；松手（`released` / 全局 `MouseButtonRelease`）、窗口失焦（`WindowDeactivate` / `ApplicationDeactivate`）、`50 ms` 看门狗或触发超限/急停/断线时立即投递最高优先级 `-100` `pen_stop` / `cut_stop` 并清空队列排队指令（若未连机构串口则即时复位激活状态）。
2. **底盘操控矩阵升级为 `4×2`：可切换`点击持续` / `长按运行`（[main_window.ui](fusion_control/main_window.ui)、[main_window.py](fusion_control/main_window.py)、[main.py](fusion_control/main.py)）**：
   - `chassisLinearPadGrid` 顶部新增互斥模式开关行 `chassisDriveClickBtn`（`点击持续`，默认）与 `chassisDriveHoldBtn`（`长按运行`），支持记忆至 `rover_fusion_control.ini` `[chassis] drive_mode`，切换模式时若底盘正处于连续直行则自动刹停，其余三行保持 `定距前进/定距后退`、`持续前进/持续后退`、`■ 停止/里程清零`，按钮高度收拢至 `28 px` 与左侧方向盘等高对齐（`140 px`）；
   - `ChassisSerialWorker.start_continuous_drive(..., hold_mode=...)` 在长按模式下增设 `0.35 s` UI 死人开关保活租约（由 `50 ms` 看门狗经 `heartbeat_chassis_motion()` 持续续租，UI 卡顿或失联超 `0.35 s` 串口线程自动停机），并在 `build_snapshot()["continuous_drive"]["mode"]`（`click` / `hold` / `idle`）与 `chassisMotionStatus` 区分显示。
3. **验证结论（离线/离屏回归与双主题截图实读审查；尚未连接实车串口与真机相机）**：
   - `fusion_control/tests/test_fusion_control.py`（`QT_QPA_PLATFORM=offscreen` + `CREATE_NO_WINDOW`）：**20 项 OK（12.193 s）**（新增 `test_pen_and_cut_sustain_buttons_require_hold_and_stop_on_release_or_blur` 与 `test_chassis_drive_mode_switch_click_vs_hold_deadman_and_persistence`）；
   - 根目录 `tests`：**146 项 OK（6.594 s）**；`pen/tests`：**18 项 OK（2.265 s）**；`hand_eye_calibration/tests`：**38 项 OK（150.810 s）**；`car/scripts/export-sdo-objects.py --check`：**PASS（47 objects）**；`hand_eye_calibration/calibration_workflow.py` 无 `calibrateHandEye`；
   - 离屏 Dark (`1920×1080`) 与 Light (`1280×760`) 双主题截图实读审查通过：`hbar.max == 0`，左侧方向盘与右侧 `4×2` 按钮阵等高对齐（`140 px`），零裁切与溢出；
   - **硬件待办**：仍待排查实车 **D 轮（Node 4）** CAN/供电故障，并连机实测贯入/剪切长按启停手感与停止响应、底盘 `点击持续/长按运行` 模式切换及 `0.35 s` 保活停机。

## 历史状态：融合主控保留方向盘控制、取消按住点动改用持续前进/后退编排并新增界面布局记忆与重置（2026-12-19）

1. **底盘控制区重排：左 `SteeringWheelWidget` 方向盘 + 右 `3×2` 直线控制矩阵（[main_window.ui](fusion_control/main_window.ui)、[main_window.py](fusion_control/main_window.py)、[main.py](fusion_control/main.py)）**：
   - 保持 `car/`、`pen/`、`hand_eye_calibration/`、[calib_mount_a.yaml](hand_eye_calibration/data/calib_mount_a.yaml)、[chassis_control.py](chassis_control.py)、[chassis_control_gui.py](chassis_control_gui.py) 与 [steering_wheel.py](fusion_control/steering_wheel.py) 原封不动；
   - `chassisGroup` 顶部采用 4 列紧凑参数行 `线速度(mm/s):` + `chassisSpeedSpin` 与 `位移(mm):` + `chassisDistSpin`（缩减标题长度并取消独立单位冗余列，彻底消除左栏 `controlScrollArea` 水平滚动条与右缘按钮裁切）；中段采用 **左 `SteeringWheelWidget`**（`D前进` / `R倒车` / `◎原地` / `⊕推拉`，滚轮忽略、松手/失焦即停、`10 s` 按住限时保护）+ **右 `3×2` 直线控制阵**：第 1 行 `定距前进`/`定距后退`，第 2 行 `持续前进`/`持续后退`（**移除按住点动**），第 3 行 `■ 停止`/`里程清零`；底部保留 `chassisOdomLabel` 与 `chassisMoveProgressBar`；
   - `ChassisSerialWorker` 新增 `_continuous_drive` 状态、`start_continuous_drive()`、`stop_continuous_drive()`、`cancel_all_auto_motion()` 及 `_step_continuous_drive()`（与 `_step_distance_move()` 共用 `_drive_linear_session()`，全程固定 `Wz = 0.0` 并按 `20 Hz` 自动续租保活，支持反向切换、方向盘或定距互斥抢占、异常退避急停与 `continuous_drive` F8 快照字段）；
   - `AppController` 恢复 `start_chassis_steering()` / `update_chassis_steering()`（含 `_steering_hold_expired` 防过期复启保护及中心死区仅停机不断开拖拽）与 `start_chassis_continuous_drive()`，并将作业驻车联锁扩展至贯入/剪切运动或采集启动时自动刹停底盘（`_enforce_park_interlock_on_pen_start()`）。
2. **界面布局自动记忆与一键 `重置布局`（[main_window.ui](fusion_control/main_window.ui)、[main_window.py](fusion_control/main_window.py)）**：
   - 在 `rover_fusion_control.ini` `[layout]`（`LAYOUT_SETTINGS_VERSION = 1`）防抖保存并启动恢复窗口几何/宽高/最大化状态（带多屏可见区域边界保护）、深/浅主题、左栏控制模式、右栏曲线模式与单曲线显隐、底部选项卡索引、SDO 表折叠状态、贯入“驱动调优”/视觉“参数”抽屉展开状态以及全部 6 组 `QSplitter` 比例（`mainSplitter` 默认 `[428, 1476]`）；`funcTabBar` 右端新增 `重置布局`（`resetLayoutBtn`）并在 `register_extension_tab()` 中固定在最右对齐。
3. **验证结论（离线/离屏回归与双主题截图实读审查；尚未接实车串口或真机相机联调）**：
   - `fusion_control/tests/test_fusion_control.py`（`QT_QPA_PLATFORM=offscreen` + `CREATE_NO_WINDOW`）：**18 项 OK（10.054 s）**（含新增 `test_layout_memory_restore_and_reset`、`GEAR_SPIN` 中心死区与持续直行续租测试，以及 `1280×760` / `1536×864` / `1920×1080` 零溢出/`hbar.max == 0` 校验）；
   - 根目录 `tests`：**146 项 OK（6.201 s）**；`pen/tests`：**18 项 OK（2.030 s）**；`hand_eye_calibration/tests`：**38 项 OK（194.394 s）**；`car/scripts/export-sdo-objects.py --check`：**PASS（47 objects）**；`calibration_workflow.py` 无 `calibrateHandEye`；
   - 离屏 `1920×1080` Dark / `1280×760` Light 双主题截图实读审查通过（此前初版截图曾捕获到左栏长标题/宽松参数列导致的 `controlScrollArea` 右缘按钮裁切，修复并复渲复测后 `hbar.max == 0`、零裁切）；
   - **硬件待办**：仍待排查实车 **D 轮（Node 4）** CAN/供电故障，并连机实测方向盘四档拖拽、持续前进/后退启停、定距对位精度与布局记忆关闭重启恢复。

## 历史状态：将手眼自动外参加载与纯直线定距/点动控制融合进 `fusion_control/` 总控界面（2026-12-19）

1. **D455F 自动加载手眼外参与视觉目标纵向对位融合（[vision_bridge.py](fusion_control/vision_bridge.py)、[vision_panel.py](fusion_control/vision_panel.py)、[main.py](fusion_control/main.py)）**：
   - [vision_bridge.py](fusion_control/vision_bridge.py)：新增 `default_calib_yaml_path()`、`load_d455f_extrinsics()`、`format_extrinsics_badge()`、`build_rgbd_from_vision_frame()`（从 `MeasurementFrame.calibration.profiles.rgb.intrinsics` 提取已标定内参；因 `d455f_v1` 原始 `frame.depth` 未与 RGB 对齐，未显式传入 `depth_mm` 时严格传 `depth_mm=None` 并用 `ray_plane` 求解避免索引错位）、`detect_board_on_vision_frame()`、`solve_target_on_vision_frame()`（点击石块行传 `label_prefix` 时禁用 `25 px` 角点吸附，防止石块选点跳到重叠标定板角点）与 `solve_board_corner_on_vision_frame()`，保持只读复用 [hand_eye_calibration/](hand_eye_calibration/visual_penetration_workflow.py) 且延迟加载、不破坏无相机/无 GPU 离线启动；
   - [vision_panel.py](fusion_control/vision_panel.py)：`VisionAspectPreview` 支持左键选点、右键清点、叠加 `11×8` 标定板网格/`C7` 黄圈与目标橘色十字靶标；`VisionMeasurementPanel` 启动自动加载 [calib_mount_a.yaml](hand_eye_calibration/data/calib_mount_a.yaml)（参数抽屉支持浏览/重载外参 YAML 与 `.ini` 持久化），`visionGroup` 工具栏下方增设紧凑外参目标栏（`外参:已载入`、`ΔX`/`{V}` 读数、`标定板`/`填位移`/`定距对位`），`visionRockTable` 支持单行点击选定石块质心，`F8` 联动快照同步写入 `vision_extrinsics` 与 `active_target`；
   - `AppController._apply_extrinsics_to_chassis()` 沿用异常滑移比保护（`0.5 <= odom_slip_scale <= 2.0` 且来源有效方生效，如 `calib_mount_a.yaml` 中 `0.2722` 自动维持里程比例 `1.000`）。
2. **底盘移动控制改版：引入线速度/位移定距与点动，删除旋转与方向盘（[main_window.ui](fusion_control/main_window.ui)、[main_window.py](fusion_control/main_window.py)、[main.py](fusion_control/main.py)）**：
   - 界面彻底移除 `chassisTurnSpin`、`SteeringWheelWidget`、`chassisLeftBtn`、`chassisRightBtn` 等旋转控件（保留磁盘 [steering_wheel.py](fusion_control/steering_wheel.py) 供独立 [chassis_control_gui.py](chassis_control_gui.py) 复用）；
   - `chassisGroup` 改为纯直线控制：`线速度 (1.0~100.0 mm/s)`、`位移 (1.0~5000.0 mm)`、`▲ 定距前进` / `▼ 定距后退` / `里程清零`、`▲ 点动前进` / `■ 停止` / `▼ 点动后退`、累计里程读数 `chassisOdomLabel` 与百分比进度条 `chassisMoveProgressBar`；`.ini` 自动将旧版 `m/s` 线速度（如 `0.035`）迁移为 `mm/s`（`35.0`）；
   - `ChassisSerialWorker` 在串口线程内置 `_update_odometry()`（复用 `resolve_chassis_velocity()` 自动支持 `sdo_velocity` / 缺轮平衡降级 `sdo_velocity_partial` / `24B` 回退积分 `odom["x_mm"]`）、`_step_distance_move()`（全程固定 `Wz = 0.0`、`20 Hz` 连续续期防 `10 s` 租约停顿、逆向跑偏自动刹停、断线失流自动刹停与 `Space`/急停/驻车联锁同步拦截）。
3. **验证结论（离线/离屏回归与双主题截图目检；未连接实车串口或真机相机开展实体运动）**：
   - `fusion_control/tests/test_fusion_control.py`（`QT_QPA_PLATFORM=offscreen` + `CREATE_NO_WINDOW` 管道）：**17 项 OK（9.402 s）**（含新增定距+余轮降级 `SDO缺D`+逆向急停单测、及自动外参+标定板/画面/石块选点+`填位移`/`定距对位`单测）；
   - 根目录 `tests`：**146 项 OK（6.614 s）**；`pen/tests`：**18 项 OK（2.273 s）**；`hand_eye_calibration/tests`：**38 项 OK（190.649 s）**；`car/scripts/export-sdo-objects.py --check`：**PASS（47 objects）**；
   - 离屏 Dark (`1920×1080`) / Light (`1280×760`) 截图目检：无按钮裁剪与左栏水平溢出，棋盘格、`C7` 目标靶标、`SDO缺D` 里程与纯直线面板完整显示；
   - **硬件待办**：仍待现场排查 **D 轮（Node 4）** CAN/供电故障，并用 [fusion_control/main.py](fusion_control/main.py) 实机联调 D455F 自动外参标定板/目标选点与 `+20 mm` 纯直线定距对位。

## 历史状态：定位 D 轮 CAN SDO 离线导致总位移/里程计归零并上线左右平衡余轮 `sdo_velocity_partial` 自动降级恢复（2026-12-19）

1. **实车只读诊断结论（`COM9` 纯被动 RX 监听 2.5 s：收到 24 帧标准帧 + 50 帧 SDO，零 TX）**：
   - `A`（node 1）、`B`（node 3）、`C`（node 2）三轮在线且 `fresh=True`（`POS = -354879 / -353144 / +351011`，温度 `27~29°C`，母线 `21.7~22.1 V`）；
   - **`D` 轮（node 4）已持续离线/过期约 49 分钟**（`fresh=False`、`source_fresh=False`、`age_ms ≈ 2,932,726 ms`，卡死旧编码器 `POS = +12355` 与异常温度 `205°C`）；
   - 下位机 [can_vehicle.c](car/BALANCE/can_vehicle.c#L181) 强制要求 `fresh_mask == 0x0F`（四轮全在线），单轮离线即把 `MOTOR_A..D.Encoder` 全清零并输出 `24B X_speed = 0, Z_speed = 0`；同时原上位机 `compute_sdo_chassis_velocity()` 也要求四轮全在线而回退到已归零的 `24B` 帧，导致 `ChassisBridge` 里程计与第 3 页 **`定距与点动` 总位移/已走位移/实测里程** 全程停在 `0.0 mm`。
2. **上位机余轮容错降级与告警（不改动 `car/`、`pen/` 与 `calib_mount_a.yaml`）**：
   - [can_sdo_feedback.py](can_sdo_feedback.py)：新增 `_extract_fresh_wheel_speeds()` 与 `compute_sdo_chassis_velocity(..., allow_partial_balanced=False)`；`resolve_chassis_velocity(..., allow_partial_sdo=True)` 在 4 轮不全且 `24B` 速度归零、同时左右两侧均至少各有 1 轮新鲜数据时（如 `A, B` + `C`），输出 `source="sdo_velocity_partial"`、`fresh_wheels`、`stale_wheels`，按左右均值精确合成 `Vx` / `Wz`；单侧整边缺失（如仅 `A, B`）拒绝降级并返回空。
   - [hand_eye_calibration/hardware_interfaces.py](hand_eye_calibration/hardware_interfaces.py)、[adapters.py](hand_eye_calibration/adapters.py)、[visual_penetration_workflow.py](hand_eye_calibration/visual_penetration_workflow.py)、[gui_app.py](hand_eye_calibration/gui_app.py)：沿 `OdomPose -> ChassisOdomState -> move_linear_distance_mm -> LongitudinalTargetPositioningWorkflow -> GUI` 透传 `stale_wheels` 与 `sdo_velocity_partial`；顶栏 `底盘里程计 / 状态` 显示 `·缺D轮` 与琥珀圆点、一次去重 `WARN` 日志（全部恢复时记录 `INFO`），定距进度/完成标签与日志明确显示 `缺D轮` 降级来源。
   - [fusion_control/main_window.py](fusion_control/main_window.py)、[fusion_control/main.py](fusion_control/main.py) 与 [chassis_control_gui.py](chassis_control_gui.py)：同步识别 `sdo_velocity_partial` 并显示 `SDO 余轮降级(缺D轮)` 与 `stale_wheels` F8 快照字段（不改变 `sdo_velocity` 与 `24B 1mm/s` 原有文本协议）。
3. **验证结论（离线/离屏回归 + 实车 `COM9` 被动只读验证）**：
   - 实车 `COM9` 纯被动 RX 监听（1.5 s，4,354 B，15 标准帧 + 30 SDO 帧，零 TX）：立即解析为 `source='sdo_velocity_partial'`, `fresh_wheels=('A', 'B', 'C')`, `stale_wheels=('D',)`；
   - 根目录 `tests`（`QT_QPA_PLATFORM=offscreen`，`-X faulthandler`）：**146 项 OK（6.290 s）**；
   - `fusion_control/tests`（`QT_QPA_PLATFORM=offscreen`，`-X faulthandler`，管道子进程）：**15 项 OK（7.290 s）**（首次直接运行因 ConPTY/Qt 线程竞态返回 `3221226505` 后重跑通过）；
   - `pen/tests`（`QT_QPA_PLATFORM=offscreen`，`-X faulthandler`）：**18 项 OK（2.047 s）**；
   - `hand_eye_calibration/tests`（`QT_QPA_PLATFORM=offscreen`，`-X faulthandler`）：**38 项 OK（147.337 s）**；
   - `car/scripts/export-sdo-objects.py --check`：**PASS（47 objects）**；`calibration_workflow.py` 无 `calibrateHandEye`。
   - **硬件待办**：仍强烈建议物理排查底盘 **D 轮（Node 4）** 的 CAN 通信线、供电与驱动器，并在重开上位机后于实车核对 `缺D轮` 告警及 `20 mm` 短距移动总位移读数。

## 历史状态：`hand_eye_calibration` 标定板目标 4 步显式纵向对位工作流上线（2026-12-19）

根据用户新需求，在保持 `car/`、`pen/`、`fusion_control/`、`chassis_control.py` 及实车标定文件 `hand_eye_calibration/data/calib_mount_a.yaml` 只读不变、`calibration_workflow.py` 不引入 `cv2.calibrateHandEye` 的前提下，将 `hand_eye_calibration/` 目标位置对位重构为清晰的 4 步显式流程（当前仅控制行进方向 X 向位移，固定 `wz = 0`、不作 IMU 航向纠偏、不动 Z 轴）：

1. **步骤 1 — 识别标定板**：
   - `hand_eye_calibration/visual_penetration_workflow.py` 新增 `detect_calibration_board_in_frame()`（自动重排 `GP290 11×8` 88 个内角点、估计中心深度与 `{V}` 系纵向可达 X 范围）；
   - `hand_eye_calibration/gui_app.py` 第 2 页 `对位贯入 (4)` 新增 `1. 识别标定板`、`显示行列号`（画面叠绘 `c0..c10` 列号与 `r0..r7` 行号）与状态栏摘要；同步在 `_PreviewThread` 增加 `_preview_gen` 代次校验以防后台陈旧帧覆盖新选目标。
2. **步骤 2 — 选择标定板要到达的目标**：
   - 新增 `select_board_target()` 支持行/列角点选点（越界返回明确错误）与像素点击（`25 px` 内吸附最近角点或板内/边缘任意像素）。
3. **步骤 3 — 计算 XYZ 位移并转换为底盘行进方向位移**：
   - 增强 `compute_board_target_in_vehicle(..., xyz_source="ray_plane"|"rgbd_3d")` 并新增 `compute_target_xyz_and_chassis_displacement()`；
   - 界面增加 `算法` 选择框（`射线交板面 (推荐)` / `RGB-D 深度直算`）、`3. 计算 XYZ 与位移` 按钮与 4 行诊断卡片，展示 `{C}` 3D XYZ、`{V}` 相对 `ΔX/ΔY/ΔZ`、参考下探与 `RGB-D Z偏差`，并将底盘行进方向位移 `chassis_displacement_mm = ΔX_V` 填入 `前移 dx`；`_paint_hud_banner()` 改为基于字体度量的自适应宽度背景框，画面 HUD 无溢出。
4. **步骤 4 — 给底盘下发纵向位移指令并移动**：
   - `LongitudinalTargetPositioningWorkflow.run()` 补充实时 `target_mm` / `remaining_mm` / `traveled_mm` / `cmd_vx_mm_s` / `elapsed_s` / `odom_source` 回传；界面新增 `4. 下发底盘位移指令并移动 (仅 X 向)`、`■ 刹停` 与进度条（支持 `单次定距前移 (仅 X 向)` 与 `视觉X闭环+盲区定距 (角点)`，全程 `wz=0`、不动 Z 轴）。
5. **文档与离线/离屏回归验证**：
   - 更新 `hand_eye_calibration/README.md` 与 `docs/guides/手眼标定与视觉对位贯入试验操作手册.md` 第六之续节；
   - 明暗双主题（`1520×920` Dark / `1280×760` Light）离屏截图复检确认 `c0..c10`/`r0..r7`、`TARGET(r2,c5)`、3 行 HUD 及 4 步控件区无裁剪、无水平溢出；
   - 全量离线/离屏回归结果：
     - `hand_eye_calibration/tests`（`QT_QPA_PLATFORM=offscreen`，`-X faulthandler`）：**36 项 OK（226.177 s）**；
     - `fusion_control/tests`（`QT_QPA_PLATFORM=offscreen`，`-X faulthandler`，经由 `subprocess.run` 管道捕获避开 PowerShell 5.1 ConPTY 截断）：**15 项 OK（7.671 s）**；
     - `pen/tests`（`QT_QPA_PLATFORM=offscreen`，`-X faulthandler`）：**18 项 OK（2.378 s）**；
     - 根目录 `tests`（`QT_QPA_PLATFORM=offscreen`，`-X faulthandler`）：**144 项 OK（6.822 s）**；
     - `car/scripts/export-sdo-objects.py --check`：**PASS（47 对象）**；`calibration_workflow.py` 不含 `calibrateHandEye`。
   - 注：本轮验证均为离线仿真与离屏 GUI 单测，尚未连接实机 `COM9`/`COM5`/RealSense D455F 执行现场移动测试。

## 历史状态：将高精度 SDO `0.1 rpm` 车速合成（`D = 0.15 m`）与 D455F IMU `0x8007001f` 重试容错全量统一同步至全工程所有上位机程序（2026-12-19）

- 针对用户指令“**将当前发现的问题全量更新到其他程序中**”，从单一事实源将 `hand_eye_calibration/` 验证收敛的两项关键修复（四轮 `0.1 rpm` SDO 速度消除 `24B short 1 mm/s` 低速截断、RealSense D455F Windows UVC 瞬时 `HResult 0x8007001f` 自动重试）推广至工程内全部其余上位机程序（不改动 `car/`、`pen/`、`calib_mount_a.yaml`、`diagnostics/firmware_legacy_20261205/`，且严格保持 `ControlSession.update_target()` 租约与原 `24B telemetry` 字段只读兼容）：
  1. **抽离公共四轮 SDO 车速解算核心（消除重复实现）**：
     - [can_sdo_feedback.py](can_sdo_feedback.py)：新增规范运动学常量（`DEFAULT_WHEEL_DIAMETER_M = 0.15`、`DEFAULT_GEAR_RATIO = 8.0`、`DEFAULT_WHEEL_SPACING_M = 0.42`、`DEFAULT_AXLE_SPACING_M = 0.45`、`FOUR_WHEEL_DRIVE_POLARITY`）、`validate_chassis_geometry()`、`compute_sdo_chassis_velocity()`（兼容 dict/list 两种四轮 SDO 结构）与 `resolve_chassis_velocity()`（缺失/不新鲜/`unsupported`/反向冲突自动回退 24B）；
     - [chassis_control.py](chassis_control.py)：`ControlSession` 支持上述几何参数配置并在 `snapshot()` 中保持原 `telemetry`（24B 原始解码）不变的同时新增 `chassis_velocity`；
     - [hand_eye_calibration/hardware_interfaces.py](hand_eye_calibration/hardware_interfaces.py) & [imu_heading.py](hand_eye_calibration/imu_heading.py)：`ChassisBridge` 直接复用 `can_sdo_feedback` 常量与 `compute_sdo_chassis_velocity / resolve_chassis_velocity` 删除重复逻辑；`D455fImuHeadingAdapter` 默认传入 `RealSenseMotionBackend(max_open_attempts=1)` 防止与底层内置重试叠乘成 `3×3`。
  2. **同步更新 `fusion_control/` 融合总控**：
     - [fusion_control/d455f_imu.py](fusion_control/d455f_imu.py)：`RealSenseMotionBackend` 新增 `max_open_attempts=3`、`retry_delay_s=0.4`、`rs_module` 参数，打开或 `start(queue=...)` 遭遇瞬时 `0x8007001f` 时安全释放传感器句柄后退避重试，未接入设备直接报错中止不空等；
     - [fusion_control/main_window.py](fusion_control/main_window.py) & [fusion_control/main.py](fusion_control/main.py)：顶部 `vxVal`/`wzVal` 砖块在四轮 SDO 有效时显示 4 位小数（如 `+0.0049`）与 `SDO 0.1rpm` 悬停提示并在 `chassisFrameDetail` 追加 SDO 合成行，缺帧/过期自动回退 3 位 24B；`F8` 联动快照 `collect_rover_context_snapshot()` 的 `chassis` 字段记录高精度 `vx_m_s` / `wz_rad_s`、`velocity_source` 并同步留存 `legacy_vx_m_s` / `legacy_wz_rad_s`。
  3. **同步更新独立底盘工具链**：
     - [chassis_control_gui.py](chassis_control_gui.py)：在“3 指令发送与被动接收”区新增 `feedback_status`（`实测车速：Vx=+0.0049 m/s (+4.91 mm/s) [SDO 0.1rpm · D=0.15m]` / 自动回退 `[24B 1mm/s]`）；
     - [chassis_diagnostic.py](chassis_diagnostic.py) & [chassis_motion_test.py](chassis_motion_test.py)：`TelemetryParser` 新增 `record_chunk()`，`listen()` 与 `run_motion_test()` 统一记录 `sdo_frames` 与 `last_chassis_velocity`。
  4. **新增全套单测与同步工程文档**：
     - 新增 [test_can_sdo_feedback.py](tests/test_can_sdo_feedback.py)、[test_sdo_control_integration.py](tests/test_sdo_control_integration.py)、[test_chassis_diagnostic.py](tests/test_chassis_diagnostic.py)、[test_chassis_motion_test.py](tests/test_chassis_motion_test.py) 与 [test_fusion_control.py](fusion_control/tests/test_fusion_control.py) 相关单测；同步更新 [CAN_SDO反馈协议.md](docs/protocols/CAN_SDO反馈协议.md)、[当前可读数据清单.md](docs/reference/当前可读数据清单.md)、[CHASSIS_GUI_README.md](docs/guides/CHASSIS_GUI_README.md)、[FUSION_CONTROL_AGENT_GUIDE.md](docs/guides/FUSION_CONTROL_AGENT_GUIDE.md)、[fusion_control/README.md](fusion_control/README.md) 与 [README.md](README.md)。
- **验证结果（纯离线仿真与离屏 GUI 验证；未打开实机串口 `COM5/COM9/COM8` 或驱动真实电机/相机）**：
  - `powershell.exe -NoProfile -ExecutionPolicy Bypass -File car/scripts/run-regressions.ps1 -IncludeHost`：**13 套原生 C 回归 390 项检查 PASS** + `export-sdo-objects.py --check` **PASS（47 对象）** + 根目录 `tests` **144 项 OK（6.224 s）**；
  - `fusion_control/tests`（`-X faulthandler`，由测试自身设置 `offscreen`）：**15 项 OK（7.408 s）**；
  - `pen/tests`：**18 项 OK（2.295 s）**；
  - `hand_eye_calibration/tests`（`QT_QPA_PLATFORM=offscreen` + `-X faulthandler`）：**34 项 OK（150.977 s）**；
  - `calibration_workflow.py` 不含 `calibrateHandEye`；未改动 `car/`、`pen/` 或 `calib_mount_a.yaml`。
- **尚未完成的实机验证**：待用户在现场分别用 `hand_eye_calibration`、`fusion_control` 与 `chassis_control_gui` 实机验证低速（如 `5 mm/s`）`SDO 0.1rpm` 车速显示/积分及 `fusion_control` 独立 D455F IMU 热插拔重试效果。

## 历史状态：上位机接入 4 轮 SDO `0.1 rpm` 速度积分，消除 `5 mm/s` 低速整型截断过冲（方案 A，2026-12-19）

- 针对用户烧录 `Hao_WheelDiameter = 0.15 m` 新固件后实测“**20 mm/s 速度正常，但 5 mm/s 仍多出 20 mm 左右**”并选定 **方案 A**（不改底层固件、不重烧主板），锁定根因为传统 24 字节串口帧 [usartx.c](car/HARDWARE/usartx.c#L122) 中 `Send_Data.Sensor_Str.X_speed` 的 `short` `1 mm/s` 向零整型截断（`5 rpm → 4.909 mm/s` 被截断为 `4 mm/s`，导致上位机按 `4 mm/s` 积分并在 `25 s` 后多走 `+20.9~+22.7 mm`），严格限定在 `hand_eye_calibration/` 内升级高分辨率 SDO 里程积分（`car/`、`fusion_control/`、`pen/`、`chassis_control.py`、`can_sdo_feedback.py` 及 `calib_mount_a.yaml` 均未修改）：
  1. [hand_eye_calibration/hardware_interfaces.py](hand_eye_calibration/hardware_interfaces.py)：
     - 新增与已烧录四驱底盘一致的默认运动学参数：`DEFAULT_WHEEL_DIAMETER_M = 0.15`、`DEFAULT_GEAR_RATIO = 8.0`、`DEFAULT_WHEEL_SPACING_M = 0.42`、`DEFAULT_AXLE_SPACING_M = 0.45` 及电机极性表 `_FOUR_WHEEL_DRIVE_POLARITY = {"A": +1, "B": +1, "C": -1, "D": -1}`；
     - `ChassisBridge._compute_sdo_chassis_velocity()` 从已稳定到达的 10 Hz `E2/E4` 遥测提取四轮 SDO `VELOCITY`（`606C:00`，`0.1 rpm` 换算为四轮均速 `0.0245 mm/s` 分辨率，在 `5 rpm` 下精确解算出 `4.909 mm/s`），在仍锚定 24 字节帧 `valid_frames` 节拍（杜绝分片到达时重复积分 `dt`）的前提下自动切换使用高分辨率 `(vx_sdo, wz_sdo)`；
     - 内置多重安全回退保护：任意电机 `VELOCITY` 缺失、不新鲜（`> 0.5 s`）、`unsupported`、非有限值，或在 `|vx_legacy| >= 2 mm/s` 时与标准帧符号相反，自动无缝回退至传统 24 字节 `vx_m_s`；并在 `OdomPose` 与 `ChassisBridge` 公开 `odom_source`（`"sdo_velocity"` / `"legacy_vx_mm_s"` / `"mock"`）。
  2. [hand_eye_calibration/adapters.py](hand_eye_calibration/adapters.py) & [hand_eye_calibration/gui_app.py](hand_eye_calibration/gui_app.py)：
     - `ChassisOdomState` 与 `ChassisAdapter.move_linear_distance_mm()` 透传 `odom_source`；
     - 第 3 页 **`定距与点动`** 任务完成提示（`manDistStatusLbl`）与运行日志追加当前里程数据源标签（`SDO 0.1rpm` / `标帧 1mm/s` / `Mock`），便于现场直接核验已激活高精度 SDO 积分。
  3. [hand_eye_calibration/tests/test_workflows_adapter.py](hand_eye_calibration/tests/test_workflows_adapter.py) & [hand_eye_calibration/README.md](hand_eye_calibration/README.md)：
     - 新增 `test_chassis_bridge_sdo_velocity_eliminates_low_speed_truncation`，通过构造真实二进制 24 字节 + E2 报文复现 `5 mm/s` 传统截断（`~121 mm` 过冲）与升级后 SDO 积分（`100 mm` 目标实停 `~99.0 mm`、`1 mm/s` 超低速不误截断、分片收包不重算 `dt`、`3/4` 残缺与 `>0.5 s` 过期安全回退、极性冲突保护及 `-5 mm/s` 倒退）。
- **验证结果（纯离线仿真与离屏 GUI 验证；未打开 `COM5/COM9` 或在真实硬件上复测 `5 mm/s`）**：
  - `hand_eye_calibration/tests`（`QT_QPA_PLATFORM=offscreen` + `-X faulthandler`）：**34 项 OK（180.973 s）**；
  - `fusion_control/tests`（`-X faulthandler`，由用例自身设定 `offscreen`；首轮单测曾退出码 1 后重跑通过）：**13 项 OK（7.765 s）**；
  - 根目录 `tests`：**138 项 OK（6.304 s）**；
  - `pen/tests`：**18 项 OK（2.123 s）**；
  - `car/scripts/export-sdo-objects.py --check`：**PASS（47 对象）**；
  - `calibration_workflow.py` 严格零出现 `calibrateHandEye`；未改动 `car/`、`fusion_control/`、`pen/`、`chassis_control.py` 或 `calib_mount_a.yaml`。
- **尚未完成的实机验证**：待用户在实机开启第 3 页 **`定距与点动`**，无需重新烧录固件直接以 **`5 mm/s` / `100 mm`** 复测一次（确认状态栏提示 `数据源 SDO 0.1rpm`），并核查钢直尺实际位移与耗时（预计收敛至 `99~101 mm` / 约 `20~21 s`）。

## 历史状态：修改 STM32 固件四驱等效轮径 `Hao_WheelDiameter = 0.15` m 并完成编译与回归验证（2026-12-19）

- 针对用户实测反馈（`5 mm/s` 预设 `100 mm` 实走 `125 mm` 耗时 `33.84 s`、`20 mm/s` 预设 `100 mm` 实走 `120 mm` 耗时 `6.53 s`，等效半径计算有误）并明确选定“**仅修改 STM32 固件等效轮径为直径 0.15 m 并编译，上位机保持现状**”，在保持 `hand_eye_calibration/`、`fusion_control/`、`pen/`、`chassis_control.py` 及旧固件归档 `diagnostics/firmware_legacy_20261205/` 不动前提下完成修改与验证：
  1. [car/BALANCE/robot_select_init.h](car/BALANCE/robot_select_init.h)：
     - 保留原始 **GBK/CP936 编码与 CRLF 换行**（第 95 行仅替换 `#define Hao_WheelDiameter 0.136` → `#define Hao_WheelDiameter 0.15`），对应等效半径 `75.0 mm`、名义轮周长 `0.471239 m`（原为 `0.427257 m`）。
  2. [car/scripts/test-motion-command-path.mjs](car/scripts/test-motion-command-path.mjs)：
     - 按 `0.15 m` 周长同步更新 `RPDO3` 目标 RPM 整型截断断言（`±10 mm/s` → `±10 rpm` / `-10` 低字节 `0xF6`、`±100 mm/s` → `±101 rpm`、横摆转向 `±22 rpm` 与复合运动 `(-11,-11,32,32)`），全部 30 项实机指令链原生 C 检查通过。
  3. **编译与回归验证（均在本地离线完成；尚未烧录到 STM32 主板）**：
     - **编译构建**：运行 `car/scripts/build.ps1 -Preset debug|release -Clean` 均成功：
       - `debug`（[firmware.elf](car/build/debug/firmware.elf) `1,466,592 B` SHA256 `f81d8cbaa8caf015dd359f57a861189e7da17253410c1547337a7d9be6fe063a`；[firmware.hex](car/build/debug/firmware.hex) `256,258 B` SHA256 `786d32ed6960917cfd6f8b0df8fe2919a2e5583a28f24163e3760fe7a2c38084`），`FLASH 91092 B / RAM 58736 B`；
       - `release`（[firmware.elf](car/build/release/firmware.elf) `152,772 B` SHA256 `86f121598957b303dac5dacad4573f427d7f1b5cb66df8f70c1e9d3723e12661`；[firmware.hex](car/build/release/firmware.hex) `258,418 B` SHA256 `8525d2bf769aae80b7a38c18819cbe48fb1f7a6d0365cbb056e010d774ece411`），`FLASH 91860 B / RAM 58712 B`。
     - **软件回归**：`car/scripts/run-regressions.ps1 -IncludeHost` 全部通过 — 13 套原生 C 回归共计 390 项检查 PASS、`export-sdo-objects.py --check` PASS（47 对象）、根目录 `tests` **138 项 OK（6.104 s）**（含 `test_legacy_firmware_source_remains_gbk`）。
     - **烧录与实机观察**：**尚未烧录**，待用户使用 ST-Link / VS Code 下载任务烧录新固件并重测 `20 mm/s` 与 `5 mm/s` 实际位移及耗时。

## 历史状态：分开独立控制“底盘/Z 轴串口连接”与“D455F 相机连接”（2026-12-19）

- 针对用户提出“**分开相机连接**”，在保持 `fusion_control/`、`car/`、`pen/`、`chassis_control.py` 及 `calib_mount_a.yaml` 不动前提下，将 [hand_eye_calibration/gui_app.py](hand_eye_calibration/gui_app.py) 的连接控制与生命周期彻底解耦为双按钮独立管理：
  1. **顶栏与样式**（`DARK_STYLE` / `LIGHT_STYLE`、`_build_header_frame`）：
     - 移除原冗余 `cameraOnlyCheck`（`仅连相机`），改为并列双按钮：绿色 **`连接底盘/Z轴`**（`connectBtn` → `toggle_hardware_connection()`）与青蓝色 **`连接相机`**（`connectCamBtn` → `toggle_camera_connection()`），微调串口下拉宽度（`115~175 px`）确保 `1280×760` 窄窗下无任何按钮裁剪。
  2. **双状态机与动态协同**：
     - 将单一 `_connected` 拆分为独立 `self._hw_connected` 与 `self._cam_connected`（`@property def _connected` 保持兼容 `bool(_hw_connected or _cam_connected)`），新增独立 `connect_hardware()` / `disconnect_hardware()` / `_cleanup_hardware_backends()` 与 `connect_camera()` / `disconnect_camera()` / `_cleanup_camera_backends()`（保留 `connect_devices()` / `disconnect_devices()` / `toggle_connection()` 兼容）；
     - 无论先连相机还是先连硬件，Mock 位姿桥接 `_get_mock_pose()` / `_get_mock_wz()` 与实时 D455F IMU 均支持动态挂接/解绑（`chassis_ad.set_imu_heading(...)`），相机断连时仅清理预览线程与相机/IMU，已连接的 `COM9`/`COM5` 底盘与 Z 轴继续可用；相机打开失败（如 `0x8007001f`）亦不会断开已连接的底盘/Z 轴；增加 `_on_frame_payload()` 中 `if not self._cam_connected: return` 防止已入队帧回写清空后的画布；
     - `_sync_connection_combo_states()` 仅受 `_hw_connected` 与 `mockCheck` 约束，先连相机后仍可随时挑选 `COM9`/`COM5` 并加连串口；对应按钮按需独立启用（仅连硬件可立即运行第 3 页 **`定距与点动`** 与 Z 轴点动，仅连相机可运行第 1 页全手动采图）。
  3. **测试与文档**（[test_gui_app.py](hand_eye_calibration/tests/test_gui_app.py)、[hand_eye_calibration/README.md](hand_eye_calibration/README.md) & [操作手册](docs/guides/手眼标定与视觉对位贯入试验操作手册.md)）：
     - 新增 `test_gui_independent_hardware_and_camera_connections` 覆盖仅连硬件运行定距、先连硬件再连相机动态挂 IMU、单独断相机不断硬件、先连相机再连硬件反向联动、单独断硬件不断相机以及仅连相机保留串口启用状态；升级 `test_gui_connect_failure_cleans_up_opened_ports` 同时覆盖硬件半途失败清口与相机 `0x8007001f` 不断开已连 `COM9`/`COM5`；更新仅连相机全手动测试与双分辨率零裁剪断言。
- **验证结果（纯离线仿真与离屏 GUI 验证，未打开 `COM5/COM9` 或驱动实车电机）**：
  - 离屏 `1520×920` 暗色（`断开底盘/Z轴` + `连接相机`，第 3 页 **`定距与点动`**）与 `1280×760` 明亮（双侧均连接）双主题截图实读核查通过：`DARK_HSCROLL=0`、`LIGHT_HSCROLL=0`，顶栏所有按钮与左栏全部控件清晰无裁剪；
  - 5 套回归校验全部串行通过：`hand_eye_calibration/tests`（`QT_QPA_PLATFORM=offscreen` + `-X faulthandler`）**33 项 OK（143.962 s）**、`fusion_control/tests`（`-X faulthandler`，由用例自身设定 `offscreen`）**13 项 OK（6.854 s）**、根目录 `tests` **138 项 OK（6.330 s）**、`pen/tests` **18 项 OK（2.050 s）**、`car/scripts/export-sdo-objects.py --check` **PASS（47 对象）**（`calibration_workflow.py` 严格无 `calibrateHandEye`）。

## 历史状态：上线第 3 页 `定距与点动` 独立“前进/后退速度 mm/s + 总位移 mm”直行控制面板（2026-12-19）

- 针对用户确认实机前后位移已对上并提出“**现在我要控制前进后退速度mm/s以及总位移mm进行控制**”，在保持 `fusion_control/`、`car/`、`pen/`、`chassis_control.py` 及 `calib_mount_a.yaml` 不动前提下，新增专用定速定距控制工作组并放宽低速/长行程限制：
  1. [hand_eye_calibration/adapters.py](hand_eye_calibration/adapters.py) & [visual_penetration_workflow.py](hand_eye_calibration/visual_penetration_workflow.py)：
     - `ChassisAdapter.move_linear_distance_mm()` 自动超时分母底数由 `5.0` 放宽至 `1.0` mm/s（防止 `1.0~4.0 mm/s` 低速长行程误报超时）；`LongitudinalPositioningConfig.max_move_mm` 提升至 `5000.0 mm`。
  2. [hand_eye_calibration/gui_app.py](hand_eye_calibration/gui_app.py)：
     - 第 3 页更名为 **`定距与点动`**，置顶新增 **`1. 底盘定速定距控制（速度 mm/s + 总位移 mm，纯直线）`**：
       - **独立前进/后退速度（`manFwdSpeedSpin` / `manBwdSpeedSpin`，`1.0~100.0 mm/s`）+ 速度快捷预设（`10/20/35/50/80/100`）**；
       - **总位移 `manDistSpin`（`1.0~5000.0 mm`）+ 位移快捷预设（`20/50/100/200/500`）**；
       - **`▲ 定速前进 (+mm)` / `▼ 定速后退 (-mm)`**（固定 `use_imu_heading=False` 纯直线 `wz=0`）、运行中始终可点的 **`■ 刹停`**（`manDistStopBtn`）、**`回原点 (X→0)`**（`manReturnZeroBtn`）、**`里程计清零`**、实时百分比进度条 **`manDistProgressBar`** 与动态预计时间/实时位移状态显示 **`manDistStatusLbl`**；
       - 保留第 2 组 `manVxSpin` 同步能力（调 `manVxSpin` 或速度预设同步两向，单调 `manFwdSpeedSpin`/`manBwdSpeedSpin` 互不覆盖）；同步扩展第 2 页 `targetMoveDxSpin`（`±5000 mm`）与 `targetMoveSpeedSpin`（`1.0~100.0 mm/s`）。
  3. **测试与文档更新**（[test_workflows_adapter.py](hand_eye_calibration/tests/test_workflows_adapter.py)、[test_gui_app.py](hand_eye_calibration/tests/test_gui_app.py)、[hand_eye_calibration/README.md](hand_eye_calibration/README.md) & [操作手册](docs/guides/手眼标定与视觉对位贯入试验操作手册.md)）：
     - 新增 `120 mm @ 1.0 mm/s` 无超时慢速直行单测及独立前后速度（`40.0 mm/s` 前进 / `15.0 mm/s` 后退）、`120 mm` 位移、进度条 `100%` 与 `回原点 (X→0)` 全链路 GUI 单测。
- **验证结果（纯离线仿真与离屏 GUI 验证，未打开 `COM5/COM9` 或驱动实车电机）**：
  - 离屏 `1520×920` 暗色与 `1280×760` 明亮双主题第 3 页 **`定距与点动`** 截图实读核查：`DARK_TAB3_HSCROLL=0`、`LIGHT_TAB3_1280_HSCROLL=0`，中文字体与所有预设/进度条/控件无裁剪无溢出；
  - 5 套回归校验全部通过：`hand_eye_calibration/tests`（`QT_QPA_PLATFORM=offscreen` + `-X faulthandler`）**32 项 OK（144.430 s）**、`fusion_control/tests`（`QT_QPA_PLATFORM=offscreen` + `-X faulthandler`）**13 项 OK（7.040 s）**、根目录 `tests` **138 项 OK（6.179 s）**、`pen/tests` **18 项 OK（2.076 s）**、`car/scripts/export-sdo-objects.py --check` **PASS（47 对象）**。

## 历史状态：关闭定距行走 IMU 航向矫正，GUI 改为默认仅监测不纠偏（2026-12-19）

- 针对用户反馈“**定距行走，后期就会偏移，先不要用imu矫正**”，在保持 `fusion_control/`、`car/`、`pen/`、`chassis_control.py` 及 `calib_mount_a.yaml` 不动前提下，关闭定距与 GUI 默认的 IMU 偏航闭环注入：
  1. [hand_eye_calibration/gui_app.py](hand_eye_calibration/gui_app.py)：
     - 初始化 `self._imu_cfg = ImuHeadingConfig(enabled=False)`，第 1 页第 4 组 `启用 IMU 航向防偏 (默认关)`（`imuHoldCheck`）默认**不勾选**（顶栏 IMU 状态砖默认显示 `Δψ · 仅监测`）；
     - 第 2 页选点 X 向定距对位 `on_move_to_target_x_clicked()` 与第 3 页显式定距按钮 `_on_manual_chassis_distance()` 均显式传入 `use_imu_heading=False`，严格保持 `wz = 0.0` 纯直线行走、不受后期 IMU 积分漂移影响。
  2. [hand_eye_calibration/tests/test_gui_app.py](hand_eye_calibration/tests/test_gui_app.py)：更新 `test_gui_imu_heading_hold_controls_and_drift_suppression`（核验默认关闭状态、`仅监测` 文案及即使用户勾选 `imuHoldCheck` 后点击 `manMoveFwdDistBtn` 仍仅发 `wz = 0.0`），并在 `test_gui_board_target_click_and_longitudinal_x_move_and_manual_distance` 断言全过程 `abs(wz) < 1e-9`；同步更新 [hand_eye_calibration/README.md](hand_eye_calibration/README.md)、[操作手册](docs/guides/手眼标定与视觉对位贯入试验操作手册.md)、[SESSION_LOG.md](docs/SESSION_LOG.md) 与 [2026-12-19.md](docs/conversations/2026-12-19.md)。
- **验证结果（纯离线仿真与离屏 GUI 验证，未打开 `COM5/COM9` 或驱动实车电机）**：
  - `hand_eye_calibration/tests`（`QT_QPA_PLATFORM=offscreen` + `-X faulthandler`）：**31 项 OK（141.691 s）**（含 `1520×920`/`1280×760` 深浅主题 `HSCROLL=0`）；
  - `fusion_control/tests`（`QT_QPA_PLATFORM=offscreen` + `-X faulthandler`）：**13 项 OK（6.985 s）**；
  - 根目录 `tests`：**138 项 OK（6.250 s）**；
  - `pen/tests`：**18 项 OK（2.084 s）**；
  - `car/scripts/export-sdo-objects.py --check`：**PASS（47 对象）**。

## 历史状态：诊断并修复底盘定距控制缺陷，上线“标定板选点 + 仅 X 向底盘定距对位”功能（2026-12-19）

- 针对用户提问“**底盘的移动距离控制是否正确？我目前没有看到运动距离控制**”并结合实机标定截图与 `calib_mount_a.yaml`（`X=+97.4 mm / 里程=-97.44 mm`、`slip_scale=0.2722`），在不修改 `fusion_control/`、`car/`、`pen/`、`chassis_control.py` 或实测 `calib_mount_a.yaml` 前提下，核查并修复 4 项定距控制底层问题，同时新增标定板选点与纯纵向（仅 X 向）运动控制：
  1. **修复底盘定距底层 4 项问题**：
     - [hardware_interfaces.py](hand_eye_calibration/hardware_interfaces.py)：修复 `ChassisBridge.send_velocity()` 在 `ControlSession.update_target()` 不延长 0.6 s 截止时间导致的连续运动每 `0.6 s` 刹车顿挫（改为在 `deadline` 到期前调用 `start()` 续期并保留 `0.20 s` 失联看门狗与单次点动自停）；
     - [adapters.py](hand_eye_calibration/adapters.py)：`ChassisAdapter` / `GuardedChassisController` 新增 `cmd_vx_sign`、`odom_vx_sign`、`distance_scale` 与 `configure_linear_calibration()`；修复 `move_linear_distance_mm()` 误用 `abs(signed_proj) >= abs_target` 导致的反方向误判到位缺陷，新增按行程自动放宽超时、里程反号失控自动急停护卫（`> max(8mm, 4*tol)` 立即刹车报错）及 `duration_s=5.0` 连续控速；
     - [calibration_workflow.py](hand_eye_calibration/calibration_workflow.py)：修复手动模式在各站之间手动清零里程计导致 `odom_slip_scale` 回归失真（如 `0.2722`）的缺陷——改为按采集站序配对差分、结合线性相关度与 `[0.5, 2.0]` 物理合理区间校核，中途清零自动安全回退 `1.0`（`default_manual_odom_inconsistent`），单调反号时精确标出 `odom_polarity_inverted=True`；
     - [gui_app.py](hand_eye_calibration/gui_app.py)：禁止把旧 YAML 中的异常 `slip_scale`（如 `0.2722`）覆盖写入 `ChassisBridge.odometry_scale` 造成 4 倍缩放误差。
  2. **新增显式手动底盘定距控制与“标定板选点 + 仅前后（X 向）对位”**：
     - [geometry_utils.py](hand_eye_calibration/geometry_utils.py) & [visual_penetration_workflow.py](hand_eye_calibration/visual_penetration_workflow.py)：`intersect_ray_with_ground_plane()` 支持任意水平靶面高度 `plane_z_mm`；新增 `compute_board_target_in_vehicle()` 与 `LongitudinalTargetPositioningWorkflow`（纯 X 向，零偏航转向转向/仅可选直行防偏、不动 Z 轴），支持 **`distance_only`（单次定距前移）** 与 **`visual_x_closed_loop`（角点实时闭环 + 视觉越走越远自动刹停 + 盲区里程计续走）**；
     - [gui_app.py](hand_eye_calibration/gui_app.py)：`VideoCanvasLabel` 支持居中保持纵横比的精确点击反算图像坐标 `(u, v)` 并绘制 `TARGET` 靶标与 HUD 提示；第 2 页 **`对位贯入 (4)`** 新增 **第 2 组 `2. 选点前后对位与底盘定距运动 (仅 X 向，不动 Z 轴)`**（支持点击吸附最近角点/任意像素/行列指定、自动填充并允许微调 `前移 dx`、方向模式 **`标准 (+Vx 朝板)` / `车头反向 (-Vx 朝板)` / `仅里程反号 (+Vx 朝板)`** 与实测比例因子）；第 3 页 **`点动与互锁`** 新增 **`定距距离 (mm)`** 与 **`▲ 定距前进 (+mm) / ▼ 定距后退 (-mm)`** 按钮（全部支持只连底盘与相机、无需 Z 轴即可操作）。
  3. **测试与文档更新**（[test_workflows_adapter.py](hand_eye_calibration/tests/test_workflows_adapter.py)、[test_gui_app.py](hand_eye_calibration/tests/test_gui_app.py)、[hand_eye_calibration/README.md](hand_eye_calibration/README.md) & [操作手册](docs/guides/手眼标定与视觉对位贯入试验操作手册.md)）：
     - 新增连续多秒 `ControlSession` 无顿挫续期、正反极性/比例与里程反号自动急停、实机中途清零复现回归保护、`distance_only` / `visual_x_closed_loop` 纯 X 向选点对位及 `VideoCanvasLabel` 逆映射点击 + Tab 2/Tab 3 交互闭环单测。
- **验证结果（纯离线仿真与离屏 GUI 验证，未打开 `COM5/COM9` 或驱动实车电机）**：
  - 离屏 `1520×920` 暗色（Tab 2 点击/选中角点 `(r2,c5)` 显示黄色 `TARGET(r2,c5)` 靶标与 `dx=+260.0 mm` 提示）及 `1280×760` 明亮（Tab 3 显式定距按钮）截图实读核查通过：`HSCROLL=0`（Tab 2 与 Tab 3 均为 `0`），文字/控件无裁剪；
  - 5 套回归校验全部通过：`hand_eye_calibration/tests`（`QT_QPA_PLATFORM=offscreen` + `-X faulthandler`）**31 项 OK（145.370 s）**、`fusion_control/tests`（独立串行 `QT_QPA_PLATFORM=offscreen` + `-X faulthandler`）**13 项 OK（7.063 s）**、根目录 `tests` **138 项 OK（6.283 s）**、`pen/tests` **18 项 OK（2.087 s）**、`car/scripts/export-sdo-objects.py --check` **PASS（47 对象）**（`calibration_workflow.py` 严格无 `calibrateHandEye`）。

## 历史状态：上线“全流程手动标定”（仅连相机/手输全几何与步长/累计/横偏参数）（2026-12-19）

- 根据用户要求“**我要全流程手动标定，自己输入移动距离等数据**”，在不重写任何底层串口/Modbus/CAN/RealSense 驱动（`fusion_control/`、`car/`、`pen/`、`chassis_control.py` 均保持不动）前提下，彻底将标定界面重构为 **纯手工优先、支持仅连相机或完全离线重算** 的全手动工作台：
  1. [hand_eye_calibration/calibration_workflow.py](hand_eye_calibration/calibration_workflow.py)：
     - `MountAChessboardCalibConfig` 新增 `ref_offset_y_mm: float = 0.0`（参考角点初始横偏），并按 `pattern_cols/rows * square_size_mm` 自适应计算几何期望跨度 `expected_row0_mm` / `expected_col0_mm`；
     - `solve_mount_a_chessboard_extrinsics()` 升级支持每站横向实测位移 `measured_lateral_mm`：当仅前后直行时沿用精确共线轨迹投影；当包含任意左右横向位移时采用 2D 平面 `SO(2)` Procrustes 求解旋转并精准恢复 `T_C2V`（同样严格不含 `cv2.calibrateHandEye`）；`load_raw_stations_json()` 同步恢复 `step_delta_mm` 与 `measured_lateral_mm`。
  2. [hand_eye_calibration/gui_app.py](hand_eye_calibration/gui_app.py)：
     - 顶栏增加 **`仅连相机`** 复选框（及串口下拉可选 `不使用 (手动)`），并将 `限位模式 / DI` 移入第 3 页点动与互锁组使顶栏清晰展示完整 `COM9`/`COM5` 与控件；在仅连相机模式下不打开任何串口、不影响采图按钮 `captureStationBtn`，并完善 `_on_telemetry_tick()` 对无底盘/无 Z 轴场景的友好状态显示；
     - 第 1 工作页更名为 **`手动标定 (主)`** 并重构顺序：
       - **第 1 组 `1. 手动标定参数（全部可手工录入）`**：`s_ground_mm`、板厚、`square_size_mm`、自定义基准角点 `行 / 列`（实时高亮叠加切换为所选角点）以及基准横偏 `Y0 (mm)` 全部置顶手动填写；
       - **第 2 组 `2. 逐站手动采图与移动距离录入（支持仅连相机/离线重算）`**：支持在采图前选择 **`步长 Δd (退+/进-)`** 或 **`累计退距 (mm)`** 配合可选 **`横偏 Δy`** 录入后点 **`采集当前站 (10帧)`**（也可先留空采完再在表内补填），配备 **5 列双向联动可编辑表格 `["站", "角点", "步长Δd", "累计退距", "横偏Δy"]`**（改 `步长Δd` 自动联动重算后继累计退距；改 `累计退距` 只更新相邻两站 `步长Δd`），并支持随全部第 1 组参数保存/载入 `gp290_raw_stations_v1` JSON 后断网断车离线解算 `calib_mount_a.yaml`；
       - 原 Z 轴点动对刀与 `2.0 mm/s` 贴板悬停改为第 3 组选配辅助，自动 3 站倒车保持第 4 组备选。
  3. **测试与文档更新**（[test_workflows_adapter.py](hand_eye_calibration/tests/test_workflows_adapter.py)、[test_gui_app.py](hand_eye_calibration/tests/test_gui_app.py)、[hand_eye_calibration/README.md](hand_eye_calibration/README.md) & [操作手册](docs/guides/手眼标定与视觉对位贯入试验操作手册.md)）：
     - 新增自定义基准角点+横偏 `Y0`+手输步长 `Δd` 与横向位移 `Δy` 2D 平面 Procrustes 单测，以及 Mock `仅连相机` 模式从全手动参数录入、步长/横偏逐站采图、表内 `步长Δd`/`累计退距` 双向联动编辑、解算 YAML 到 JSON 断车离线恢复全参数闭环单测。
- **验证结果（纯离线仿真与离屏 GUI 验证，未打开 `COM5/COM9` 或驱动实车电机）**：
  - 离屏 `1520×920` 暗色（`仅连相机` 全手动第 1/2 组与 `T_C2V` 诊断）及 `1280×760` 明亮双主题截图实读通过：`HSCROLL=0`，顶栏无遮挡、5 列表格与控件清晰；
  - 5 套回归校验全部通过：`hand_eye_calibration/tests`（`offscreen` + `faulthandler`）**26 项 OK（101.758 s）**、`fusion_control/tests`（`offscreen` + `faulthandler`）**13 项 OK（6.898 s）**、根目录 `tests` **138 项 OK（6.228 s）**、`pen/tests` **18 项 OK（2.066 s）**、`car/scripts/export-sdo-objects.py --check` **PASS（47 对象）**。

## 历史状态：GP290 贴板悬停与回顶速度设为 2.0 mm/s，GUI 默认关闭双向安全互锁（2026-12-19）

- 根据用户要求“**2.GP290，悬停和贴板功能，速度设定为2mm/s 不用双向安全互锁**”，在不重写任何底层串口/Modbus/CAN/RealSense 驱动（`fusion_control/`、`car/`、`pen/`、`chassis_control.py` 均保持不动）前提下完成两项调整：
  1. **GP290 悬停与贴板回顶速度调整为 `2.0 mm/s` 并自适应长行程超时**：
     - [hand_eye_calibration/calibration_workflow.py](hand_eye_calibration/calibration_workflow.py)：`MountAChessboardCalibConfig` 默认 `board_hover_speed_mm_s = 2.0`（原 `25.0`），新增 `board_retract_speed_mm_s = 2.0`；`run_board_alignment_hover()` 悬停下行与贴板完成回顶均以 `2.0 mm/s` 运行；
     - [hand_eye_calibration/adapters.py](hand_eye_calibration/adapters.py)：`PenetrometerAdapter.home_to_top()`、`jog_step_mm()`、`move_to_position_mm()` 支持按 `max(60.0, abs(delta) / max(eff_speed, 0.1) * 1.6 + 20.0)` 自动放大运动超时（避免 `2.0 mm/s` 慢速全程运动超 60 秒误报 `TimeoutError` 与急停）；
     - [hand_eye_calibration/gui_app.py](hand_eye_calibration/gui_app.py)：第 1 页第 2 组新增 `悬停/回顶速度 (mm/s)` 调节框（默认 **`2.0`**，`0.2~10.0 mm/s`），`贴板完成 → 回顶 0.0`（`on_board_retract_clicked`）与 `▼ 悬停 s_ground-1.5`（`on_board_hover_clicked`）均按该设定速度运行。
  2. **双向安全互锁默认关闭（可按需在第 3 页勾选启用）**：
     - [hand_eye_calibration/adapters.py](hand_eye_calibration/adapters.py)：`SafetyInterlockGuard` 新增 `interlock_enabled: bool = True` 与动态 `set_interlock_enabled()`；关闭时放行底盘与 Z 轴自由独立运动、不冻结视觉画面（`vision_frozen = False`）；
     - [hand_eye_calibration/gui_app.py](hand_eye_calibration/gui_app.py)：第 3 页新增 **`启用双向安全互锁（默认关闭，开启后限制底盘/Z 轴联动）`** 复选框（默认**未勾选**），顶栏状态砖默认显示 **`已关闭 (自由控制)`**；未勾选时连机不弹出 `0x0009` DI 阻塞确认（`auto` 自动转为 `encoder_zero_only`），悬停与标定采集前也不强行触发底盘/回顶互锁检查（**实机操作动车前需操作人员目视确认探头位于安全高度**）。
  3. **测试与文档更新**（[test_workflows_adapter.py](hand_eye_calibration/tests/test_workflows_adapter.py)、[test_gui_app.py](hand_eye_calibration/tests/test_gui_app.py)、[hand_eye_calibration/README.md](hand_eye_calibration/README.md) & [操作手册](docs/guides/手眼标定与视觉对位贯入试验操作手册.md)）：
     - 新增 `test_interlock_disabled_allows_free_motion_and_2mm_s_board_hover` 验证无互锁自由运动及 `123.5 mm @ 2.0 mm/s` 无超时全行程；更新 `test_gui_mock_end_to_end_interlock_calibration_and_verify_plunge` 与 `test_gui_connect_failure_cleans_up_opened_ports` 同时覆盖默认关闭状态（`2.0 mm/s` 悬停/回顶 + 无互锁自由驱动 + 跳过 DI 弹窗）及动态开启/关闭互锁；同步更新操作手册安全提醒。
- **验证结果（纯离线仿真与离屏 GUI 验证，未打开 `COM5/COM9` 或驱动实车电机）**：
  - 离屏 `1520×920` 暗色（第 1 页第 2 组 `2.0 mm/s`）与 `1280×760` 明亮（第 3 页互锁默认关闭）双主题截图实读通过：`HSCROLL=0`，文字与控件清晰无裁剪；
  - 5 套回归校验全部通过：`hand_eye_calibration/tests`（`offscreen` + `faulthandler`）**24 项 OK（96.049 s）**、`fusion_control/tests`（`offscreen` + `faulthandler`）**13 项 OK（6.957 s）**、根目录 `tests` **138 项 OK（6.096 s）**、`pen/tests` **18 项 OK（2.014 s）**、`car/scripts/export-sdo-objects.py --check` **PASS（47 对象）**。

## 历史状态：上线手动前后移动采图与后期实测退距离线解算标定流程（2026-12-19）

- 针对用户提出“**底盘实际运动距离与计算运动距离不是精准的，可能手动控制底盘前后运动，然后后期测量告诉标定数据运动多少 mm**”，在不改动 `fusion_control/`、`car/`、`pen/` 或 `chassis_control.py` 前提下，新增完整 **手动采图 + 原始点云 JSON 存读 + 可编辑实测退距表 + 断车离线解算** 主流程：
  1. [hand_eye_calibration/calibration_workflow.py](hand_eye_calibration/calibration_workflow.py)：
     - 升级 `solve_mount_a_chessboard_extrinsics()` 原生支持双距离源模式：`measured_per_station`（逐站使用后期实测 `measured_reverse_mm` 按升序排序对齐任意先后前/后停靠次序，严格忽略不准的轮式里程计，同步输出 `optical_scale_vs_measured` 尺度校核、`scale_consistency_warning` `>15%` 单位/错行告警、相机前向投影正负方向校验 `R_C2V[0,2] > 0`，并在手推车无里程增量时安全回退 `odom_slip_scale=1.0 / default_manual_no_odom`）与历史 `d1_plus_odom`（自动 3 站模式）；
     - 新增 `save_raw_stations_json()` 与 `load_raw_stations_json()`（`gp290_raw_stations_v1`），完整保留各站 10 帧均值三维角点、像素、`s_ground_mm` 与可选 `measured_reverse_mm` 以便现场采完后期在办公室离线解算。
  2. [hand_eye_calibration/gui_app.py](hand_eye_calibration/gui_app.py)：
     - 第 1 页标定区第 3 组替换为推荐入口 **`3. 手动前后移动采图与后期实测距离解算 (推荐)`**：提供快捷 **`▲ 前进 / 刹停 / ▼ 后退`** 按钮、**`采集当前站 (10帧)`**、**`删选中站 / 清空`**、4 列可双击编辑表格 `["站", "角点", "里程(mm)", "实测退距(mm)"]`（严格校验拦截非数字或负值）、**`保存原始数据 JSON / 载入原始数据 JSON`** 以及 **`根据实测退距解算外参并保存 YAML`**（支持在未连接硬件的完全离线状态下读 JSON 填表重算）；原 3 站自动定距倒车保留在第 4 组作为备选，且完结时也会把 3 站数据回填至站表供复查。
  3. [hand_eye_calibration/tests/test_workflows_adapter.py](hand_eye_calibration/tests/test_workflows_adapter.py)、[hand_eye_calibration/tests/test_gui_app.py](hand_eye_calibration/tests/test_gui_app.py)、[hand_eye_calibration/README.md](hand_eye_calibration/README.md) & [操作手册](docs/guides/手眼标定与视觉对位贯入试验操作手册.md)：
     - 新增手推车零里程计+任意前进/后退顺序 `[260 -> 510 -> 370 mm]` 与不准里程计（`0.82x`）回归对比、JSON 往返、正负号/缺项异常护卫单测，以及 GUI 连机多站采集 → 断车清空 → 离线重载 JSON 填表解算全闭环单测；同步将操作手册步骤 4 升级为以方式 A（手动采图+后期实测）为主流程。
- **验证结果（纯离线仿真与离屏 GUI 实渲验证，未打开 `COM5/COM9` 或驱动实车电机）**：
  - 离屏 `1520×920` 暗色与 `1280×760` 明亮双主题截图实读核查通过：`HSCROLL=0`，站表、按钮、参数栏与 `T_C2V` 诊断表全部清晰无裁剪/无缺字方框；
  - 5 套回归校验全部串行通过：`hand_eye_calibration/tests`（`offscreen` + `faulthandler`）**23 项 OK（96.197 s）**、`fusion_control/tests`（串行 `offscreen`）**13 项 OK（7.159 s）**、根目录 `tests` **138 项 OK（6.258 s）**、`pen/tests` **18 项 OK（2.112 s）**、`car/scripts/export-sdo-objects.py --check` **PASS（47 对象）**。

## 历史状态：修复 D455F `0x8007001f` 连机失败与端口泄漏，并移除 CLI 控制程序仅保留 GUI 主程序（2026-12-19）

- 针对实机截图报错 `hr returned: HResult 0x8007001f: "连到系统上的设备没有发挥作用。"` 及用户明确要求“**连接不上，并且删掉cli控制程序**”，在不改动 `fusion_control/`、`car/`、`pen/` 或 `chassis_control.py` 前提下定位双因并修复收口：
  1. **D455F 瞬时 UVC / 对齐容错与重试**（[hardware_interfaces.py](hand_eye_calibration/hardware_interfaces.py) & [imu_heading.py](hand_eye_calibration/imu_heading.py)）：
     - 本机实测接入 `RealSense D455F (SN:419222300927, USB 3.2, FW 5.17.3.10)` 在空载/刚释放后首次调用 `pipeline.start()` / `Motion Module.open()` 时存在 Windows UVC 瞬时 `HResult 0x8007001f`，首帧偶发 `align.process` 处理块报错；
     - 为 `RealSenseRGBDCamera.__init__` 增加最多 4 次指数退避启动重试（第 3 次仍遇 `0x8007001f` 时触发最佳努力 `hardware_reset()`，分辨率支持 `1280×720@30 → 848×480@30 → 640×480@30` 降级兜底）、预热 frameset 收敛至 `10` 帧，并在 `read_aligned_frame()` 中跳过缺流/瞬时处理块异常帧重建对齐器重试；为 `D455fImuHeadingAdapter.open()` 增加最多 3 次退避重试。
  2. **修复 GUI 连机半途失败串口未释放漏斗**（[hand_eye_calibration/gui_app.py](hand_eye_calibration/gui_app.py)）：
     - 在 `connect_devices()` 中每打开一台设备立即绑定到 `self.chassis_backend` / `self.pen_backend` / `self.cam_backend` / `self.imu_backend`，当后续相机打开抛错时 `_cleanup_backends()` 立即安全关闭已打开的 `COM9`/`COM5`，彻底避免二次重试被占用锁死。
  3. **删掉全部 CLI 控制程序，精简为单一 GUI 主程序**：
     - 删除 6 个独立命令行/ChArUco/冗余配置测试文件（`collect_charuco_samples.py`、`solve_extrinsics_mount_a.py`、`online_align_hover_test.py`、`generate_charuco_board.py`、`config.py`、`tests/test_hand_eye_calibration.py`），并移除 [calibration_workflow.py](hand_eye_calibration/calibration_workflow.py) / [visual_penetration_workflow.py](hand_eye_calibration/visual_penetration_workflow.py) 的 `main()` / `_build_arg_parser()` 与冗余 `SyntheticRGBDCamera`/`HardwareUpperLimitInterlock`/`SafeChassisGate` 死代码，仅保留唯一可执行主程序 [hand_eye_calibration/gui_app.py](hand_eye_calibration/gui_app.py)（[run_hand_eye_gui.cmd](run_hand_eye_gui.cmd)）。
  4. **测试与文档更新**（[test_workflows_adapter.py](hand_eye_calibration/tests/test_workflows_adapter.py)、[test_imu_heading.py](hand_eye_calibration/tests/test_imu_heading.py)、[test_gui_app.py](hand_eye_calibration/tests/test_gui_app.py)、[hand_eye_calibration/README.md](hand_eye_calibration/README.md) & [操作手册](docs/guides/手眼标定与视觉对位贯入试验操作手册.md)）：
     - 新增相机 `0x8007001f` 重试与降分辨率兜底、IMU 打开重试、GUI 连机失败端口关闭释放及 CLI 脚本移除断言单测。
- **验证结果（只读实机 D455F 相机+IMU 三轮验证 + 全套离线单测；未打开 `COM5/COM9` 或驱动电机）**：
  - 实机 `RealSense D455F SN:419222300927` 只读连续 3 轮开启 `RGB-D + IMU` 零偏标定与关闭全部成功（**3/3 OK**：`2.75 s / 2.02 s / 2.11 s`，过程真实捕获第 1 轮 IMU 首试失败重试及首帧 `align.process` 重试并自愈恢复）；
  - `hand_eye_calibration/tests`（`offscreen` + `faulthandler`）**21 项 OK（89.224 s）**、根目录 `tests` **138 项 OK（6.186 s）**、`pen/tests` **18 项 OK（1.983 s）**、`fusion_control/tests`（串行 `offscreen`）**13 项 OK（6.891 s）**、`car/scripts/export-sdo-objects.py --check` **PASS（47 对象）**。

## 历史状态：接入 D455F 内置 6 轴 IMU 闭环航向防偏控制（2026-12-19）

- 严格只读复用 [fusion_control/d455f_imu.py](fusion_control/d455f_imu.py) 中的 `RealSenseMotionBackend` 与 `compute_d455f_attitude_deg`（不修改 `fusion_control/`、`car/`、`pen/` 或 `chassis_control.py`），在 `hand_eye_calibration/` 中完成 D455F IMU **航向保持/防偏** 闭环控制接入：
  1. [hand_eye_calibration/imu_heading.py](hand_eye_calibration/imu_heading.py)：
     - 实现静止期重力反作用法向自动标定（`u_C = mean(accel_c)/||mean(accel_c)||`，无需先验 `T_C2V` 即适应装法 A 任意斜视俯角）与陀螺零偏估计 `b_g`，实时将车体系垂直角速度解算为 `wz_V = yaw_sign * ((gyro_c - b_g) . u_C)`；
     - 实现带抗饱和积分（`ki_yaw=0.25`、`max_integral_wz=0.035 rad/s`）、死区不消零积（`0.15°`）、阻尼微分（`kd_yaw=0.08`）、`±0.05 rad/s` 安全限幅及断流（`0.4 s`）/超 `12.0°` 异常自动退回开环直行的 `HeadingHoldController`、`D455fImuHeadingAdapter` 与 `MockImuHeadingAdapter`。
  2. [hand_eye_calibration/adapters.py](hand_eye_calibration/adapters.py)、[hardware_interfaces.py](hand_eye_calibration/hardware_interfaces.py)、[calibration_workflow.py](hand_eye_calibration/calibration_workflow.py) & [visual_penetration_workflow.py](hand_eye_calibration/visual_penetration_workflow.py)：
     - `ChassisAdapter.move_linear_distance_mm()` 自动在 3 站倒车标定与盲区定距阶段接入 IMU 航向锁定（`SemiAutoCalibrationWorkflow` 在首站起车前锁定全局基准航向 `target_yaw_rad` 防止 3 站累积跑偏）；IMU 不可用或被占用时告警并安全降级回纯里程计开环直行；CLI 新增 `--no-imu-heading` 与 `--imu-yaw-sign {1,-1}`；`MockChassisBridge` 可选注入 `yaw_drift_bias_rad_s` 模拟双履带打滑跑偏。
  3. [hand_eye_calibration/gui_app.py](hand_eye_calibration/gui_app.py)：
     - 顶栏状态砖新增第 6 砖 `D455F IMU 航向`（`Δψ · 防偏开/仅监测/未检测到/信号中断`），第 1 页第 3 组新增 `启用 IMU 航向防偏`、`符号 +1/-1` 与 `静止校零`，第 3 页点动钮规范为 `左转 (+wz)` / `右转 (-wz)` 并新增 1 秒方向核验提示；离屏 `1520×920` 暗色与 `1280×760` 明亮双视角实渲读图确认无错位/缺字/溢出。
  4. [hand_eye_calibration/tests/test_imu_heading.py](hand_eye_calibration/tests/test_imu_heading.py) & [test_gui_app.py](hand_eye_calibration/tests/test_gui_app.py) & 文档：
     - 新增斜视 `40°` 投影精度、假 Motion 后端标定/积分/断流、履带跑偏 `yaw_drift_bias=0.012 rad/s` 下开环（`>2°` 告警）vs IMU 闭环（`<0.6°` 无告警）3 站标定对比、失灵退化及 GUI IMU 控件/抑偏单测；同步更新 [手眼标定与视觉对位贯入试验操作手册.md](docs/guides/手眼标定与视觉对位贯入试验操作手册.md) 与 [hand_eye_calibration/README.md](hand_eye_calibration/README.md)。
- **验证结果（纯离线/仿真，未打开 `COM5/COM9` 或实车电机；首次接入实车务必先在第 3 页点一次 `左转 (+wz)` 核对 `+1/-1` 符号）**：
  - `hand_eye_calibration/tests`（`offscreen` + `faulthandler`）**31 项 OK（149.090 s）**、根目录 `tests` **138 项 OK（6.173 s）**、`pen/tests` **18 项 OK（2.018 s）**、`fusion_control/tests` **13 项 OK（7.666 s）**、`car/scripts/export-sdo-objects.py --check` **PASS（47 对象）**。

## 历史状态：新增 `GP290 12*9-20` 哑光棋盘格手眼标定与视觉对位贯入分步试验操作手册（2026-12-19）

- 新增面向现场一步步实操的试验手册 [docs/guides/手眼标定与视觉对位贯入试验操作手册.md](docs/guides/手眼标定与视觉对位贯入试验操作手册.md)，结合 `GP290 12*9-20` 工业哑光漫反射经典棋盘格（非 ChArUco，`11×8` 内角点 / `20.0 mm` 格距 / `200×140 mm` 跨度）特性与 [hand_eye_calibration/gui_app.py](hand_eye_calibration/gui_app.py) 真实界面控件逐一对应编写：
  - 完整覆盖试验前 3 项安全核查（`COM5` IRS42 B 相缺相修复确认、无物理接近开关下的物理顶零目视确认、结构紧固与 `Esc` 急停 / `10.0 mm/s` 限幅说明）、Mock 预演、实机连接与 `0x0009` 弹窗处理、Z 轴塞尺触地对刀（`s_ground_mm` + `board_thickness_mm`）、薄/厚板差异化 `C7` 贴板防压伤悬停操作、3 站倒车与 `d1_mm` 验收表、`Verify` 模式（`-(board_thickness_mm + 2.0)` 防撞板悬停）、`Work` 模式贯入、排障速查表及试验记录单模板。
- 同步更新 [docs/README.md](docs/README.md)、[hand_eye_calibration/README.md](hand_eye_calibration/README.md)、[docs/SESSION_LOG.md](docs/SESSION_LOG.md) 与 [docs/conversations/2026-12-19.md](docs/conversations/2026-12-19.md)。

## 历史状态：上线 PySide6 眼在手上标定与视觉对位贯入桌面交互界面（`gui_app.py` / `run_hand_eye_gui.cmd`）（2026-12-18）

- 在完全不重写底层串口/Modbus/CAN/RealSense 驱动前提下，将 `hand_eye_calibration/` 功能 1~4 封装为独立 PySide6 桌面工作台：
  1. [hand_eye_calibration/adapters.py](hand_eye_calibration/adapters.py)、[hand_eye_calibration/calibration_workflow.py](hand_eye_calibration/calibration_workflow.py) & [hand_eye_calibration/visual_penetration_workflow.py](hand_eye_calibration/visual_penetration_workflow.py)：向后兼容新增 `abort_check`、`on_frame` 与 `on_progress` 回调（使 UI 实时接收急停中断、当前检测框架与 `{V}` 系追踪进度，保持 `calibration_workflow.py` 严格不含 `cv2` 平面标定黑盒调用）。
  2. [hand_eye_calibration/gui_app.py](hand_eye_calibration/gui_app.py) & [run_hand_eye_gui.cmd](run_hand_eye_gui.cmd)：
     - 顶栏集成 `离线仿真 (Mock)`、复用 [fusion_control/port_selector.py](fusion_control/port_selector.py) + [fusion_control/rover_fusion_control.ini](fusion_control/rover_fusion_control.ini) 自动选口、DI 寄存器 `0x0009` 与交互限位弹窗确认、`■ 全局急停 (Esc)` 与明暗双主题切换（`F11` 全屏）；5 联状态砖实时显示底盘静止/行程、Z 轴顶限位、双向安全互锁、视觉冻结守卫与驱动 `10.0 mm/s` 限幅计数；
     - 左侧 3 页工作区：**标定试验 (2&3)**（Z 轴回零/微步点动对刀 `0.5 mm @ 3.0 mm/s`、保存 `s_ground_mm`、贴板 `C7` 悬停与回顶、3 站 `-250/-140/-140 mm` 自动倒车采样/首站钢直尺弹窗/保存 `calib_mount_a.yaml`）、**对位贯入 (4)**（加载 YAML、`verify (-2.0 mm)` / `work (+深度)` 模式切换、非阻塞式 `确认塞尺测完 → 回顶 0.0 mm 并解锁` 按钮与 `{V}` 偏差监测）与**点动与互锁**（受 `GuardedChassisController` 保护的底盘点动与实时审计表）；
     - 右侧使用独立 `_PreviewThread` 在后台运行 `GP290 11×8` 角点检测与深度伪彩变换、主线程 `QPainter` 叠加高亮 `C7` 与 `VISION FROZEN` 状态横幅，下方显示 `4×4 T_C2V`、欧拉角、`max_yaw_drift_deg` 超限告警与 3 站残差表；通过 `_task_active` 状态位与 `finished` 信号彻底消除连续按钮操作竞争。
  3. [hand_eye_calibration/tests/test_gui_app.py](hand_eye_calibration/tests/test_gui_app.py)：新增 3 项离屏 GUI 单测（覆盖 `1520×920`/`1280×760` 深浅主题零横向溢出、Mock 连接→微步破坏互锁拦截底盘→回顶→贴板悬停→3 站自动标定→Verify 悬停确认→回顶全闭环、以及 `Esc` 全局急停中断悬停等待），并经 3 张实渲截图读图核验中文显示完整与无裁切。
- **离线验证与实机提醒**：请以本轮最新测试结果为准（含 `hand_eye_calibration/tests` 全 25 项、`tests` 138 项、`pen/tests` 18 项、`fusion_control/tests` 13 项及 SDO 目录核对）；实机运行 Z 轴动作前务必先确认 `COM5` IRS42 驱动器 **B 相缺相硬件开路问题（`0x000F ≈ 0 mA`）** 已排查恢复。

## 历史状态：解决无参直接运行 `calibration_workflow.py` 报错，复用智能串口识别并对齐 `0x0009 / 8E1` 实机默认配置（2026-12-18）

- 针对用户直接无参运行 `hand_eye_calibration/calibration_workflow.py` 抛出 `ValueError: Real hardware mode requires --chassis-port and --pen-port.` 的问题，在不重写任何底层串口/Modbus/相机驱动前提下完成无参开箱可用性改造：
  1. [hand_eye_calibration/adapters.py](hand_eye_calibration/adapters.py)：新增 `auto_resolve_hardware_ports()`（只读复用 [fusion_control/port_selector.py](fusion_control/port_selector.py) 与 [fusion_control/rover_fusion_control.ini](fusion_control/rover_fusion_control.ini) 串口记忆/设备指纹，无参数自动匹配底盘 `COM9` 与贯入电机 `COM5`，找不到硬件时给出包含现存串口清单与 `--mock` 提示的清晰报错）与 `resolve_interactive_limit_mode()`（保留库级 `PenetrometerAdapter` 默认 `encoder_and_di` 失效闭锁不变，仅在交互终端探到 `--limit-mode auto` 顶部零点 `DI=0` 时暂停提示人工目视确认并询问 `y` 才切换 `encoder_zero_only`，否则立即报错中止）。
  2. [hand_eye_calibration/hardware_interfaces.py](hand_eye_calibration/hardware_interfaces.py) & `hand_eye_calibration/config.py`：
     - `RS485ZAxisAdapter` 默认上限位寄存器由 `0x0010` 修正为 IRS42 官方 DI 输入寄存器 **`0x0009`**，`open()` `"AUTO"` 奇偶校验探测顺序调整为 **`PARITY_EVEN` 优先**并自动调用 `PenetrationMotorController.sync_from_hardware()`（同步 `1500 mA / 5000 细分`），`return_to_top()` 在 `delta==0` 时即刻清除 `_z_moving`；
     - `ChassisBridge` 新增 `wait_for_telemetry()`（开串口后轮询最多 `1.5 s` 等待首帧有效里程计，规避帧 0 过期竞态）；`HoverTestConfig.upper_limit_register` 默认同步为 `0x0009`。
  3. [hand_eye_calibration/calibration_workflow.py](hand_eye_calibration/calibration_workflow.py)、[hand_eye_calibration/visual_penetration_workflow.py](hand_eye_calibration/visual_penetration_workflow.py) & `hand_eye_calibration/online_align_hover_test.py`：移除无参 `--chassis-port / --pen-port` 硬报错并统一接入自动串口识别与遥测就绪等待；`visual_penetration_workflow.py` 的 `--calib` 改为默认 `hand_eye_calibration/data/calib_mount_a.yaml` 并校验文件存在性。
  4. [hand_eye_calibration/tests/test_workflows_adapter.py](hand_eye_calibration/tests/test_workflows_adapter.py) & [hand_eye_calibration/README.md](hand_eye_calibration/README.md)：新增无参解析、自动选口、交互式限位确认及 `RS485ZAxisAdapter` 默认/校验/同步单测，并更新无参启动文档。
- **验证结果（只读枚举 + 全量离线测试，未打开 `COM5/COM9` 串口或驱动电机）**：
  - 本机实口被动枚举 `auto_resolve_hardware_ports()` 准确解析 `chassis_port='COM9'`（`CH9102`）与 `pen_port='COM5'`（`CH344 SERIAL-B`）；
  - 全量离线回归通过：`hand_eye_calibration/tests` **22 项 OK（102.683 s）**、根目录 `tests` **138 项 OK**、`pen/tests` **18 项 OK**、`fusion_control/tests` **13 项 OK**、`car/scripts/export-sdo-objects.py --check` **47 对象 PASS**。
- **实机试车前未完成/提醒事项**：上电执行实机 Z 轴标定运动前，请先确认前序确诊的 `COM5` IRS42 **B 相缺相硬件开路问题（`0x000F ≈ 0 mA`）** 已完成接线/驱动排查修复；现阶段 `calibration_workflow.py` 与 `visual_penetration_workflow.py` 可直接在 IDE 或 PowerShell 无参数运行实机流程，或加 `--mock` 进行离线仿真演练。

## 历史状态：新增轻量硬件 Adapter、双向安全互锁与【相机-车体半自动标定】【视觉引导自动对位贯入】业务模块（2026-12-18）

- 严格遵守**不重写底层串口/Modbus/相机驱动**约束，在 `hand_eye_calibration/` 内通过轻量 Adapter 只读适配现有 [chassis_control.py](chassis_control.py)、[pen/penetration_motor_control/controller.py](pen/penetration_motor_control/controller.py) + [pen/serial_bus/manager.py](pen/serial_bus/manager.py) 与 `RealSenseRGBDCamera`（`rs.align`），新增 3 个核心文件及全套离线测试：
  1. [hand_eye_calibration/adapters.py](hand_eye_calibration/adapters.py)：
     - 封装 `ChassisAdapter`（`move_linear_distance_mm` / `set_velocity_mm_s` / `brake_and_lock` / `get_odom_state` / `is_stationary`）、`PenetrometerAdapter`（`home_to_top` / `jog_step_mm` / `move_to_position_mm` / `read_status` / `emergency_stop`，保留标称速度并自动将实机 `PenetrationMotorController` 调用钳位至其 `3000 RPM = 10.0 mm/s` 上限）与 `CameraAdapter`（输出对齐 `AlignedRGBD` 及 `(fx, fy, cx, cy)`）；
     - 实现 **功能 1**：`SafetyInterlockGuard`、`@require_pen_at_top_safe`、`@require_chassis_stopped_and_freeze_vision` 及受控门面 `GuardedChassisController` / `GuardedPenController`——移动底盘前强检探头行程 `<= 0.5 mm` 且上限位有效；探头离顶下行前强检底盘静止并自动置位 `vision_frozen = True`，回顶确认上限位后方恢复视觉；同步提供 `SyntheticChessboardCamera`。
  2. [hand_eye_calibration/calibration_workflow.py](hand_eye_calibration/calibration_workflow.py)：
     - **功能 2**：Z 轴回零 `0.0 mm`、交互式微步对刀（`0.5 mm @ 3.0 mm/s`）得 `s_ground_mm`、贴板对点悬停（`25.0 mm/s` → `s_ground_mm - 1.5 mm` 对准 `GP290 12*9-20` 棋盘格近排 `C7 (row=0, col=7)`，确认后 `35.0 mm/s` 回零）。
     - **功能 3**：3 站自动直线倒车（`35.0 mm/s`：`-250 / -140 / -140 mm`、刹停静置 `1.0 s`、提示输入钢直尺首站实测 `d1_mm`）、10 帧 `cv2.findChessboardCornersSB` 提取 `(11, 8)` 角点并强制按图像**左→右 / 下→上**重排、`7×7` 中值深度（`150~2000 mm`）反投影均值与 `200.0 × 140.0 mm` 几何真值校验；闭式装法 A 解算（严格不调用 `cv2.calibrateHandEye`）输出含 `board_thickness_mm` 补偿的 `T_C2V`、`odom_slip_scale` 及跨站偏航漂移 `max_yaw_drift_deg`（`> 1.0°` 告警），导出 `calib_mount_a.yaml`。
  3. [hand_eye_calibration/visual_penetration_workflow.py](hand_eye_calibration/visual_penetration_workflow.py)：
     - **功能 4**：加载 `calib_mount_a.yaml`，`±10.0 mm` 异物遮挡拦截、光心射线与 `Z_V=0` 求交得 `(dx_mm, dy_mm)` 并锁存 `{O}` 系锚点；分段调速接近（`dx > 120 mm` 以 `70.0 mm/s` 优先纠偏航向，`dx <= 120 mm` 降为 `20.0 mm/s` 蠕行，盲区失锁自动调用 `move_linear_distance_mm` 走完余量）；`hypot(dx, dy) <= 3.0 mm` 后刹停冻结视觉，执行两段速贯入（`40.0 mm/s` → `s_ground - 10.0 mm`；`15.0 mm/s` → `s_ground + target_depth_mm`，支持 `verify` 默认 `-2.0 mm` 悬停与 `work` 正值贯入采集回调）及 `35.0 mm/s` 回顶解锁。
- **验证结果（纯离线/合成仿真，未连实机硬件）**：
  - [hand_eye_calibration/tests/test_workflows_adapter.py](hand_eye_calibration/tests/test_workflows_adapter.py) 新增 **7 项** 与既有 `test_hand_eye_calibration.py` **11 项** 合计 **18 项全部通过**（含 CLI `--mock` 标定与 verify/work 全链路）；同步通过根目录 `tests`、 `pen/tests`、`fusion_control/tests` 与 `export-sdo-objects.py --check`。
- **未完成事项**：实机联合标定与悬停/贯入试验需待前序归档指出的 `COM5` 贯入电机 B 相缺相硬件问题排查修复，且核实 `COM5` 硬件上限位 DI 寄存器地址后，再携实车 `COM9`、`COM5` 与 D455F 现场联调。

## 历史状态：实机只读确诊贯入电机 B 相缺相（`0x000F ≈ 0 mA`）硬件故障，解释持续随机反向与高速卡死（2026-12-18）

针对用户实机反馈“**还是出现反向运动的问题**”，**严禁驱动电机**，仅对 `COM5`（`19200 8E1`，Slave 1）开展只读寄存器扫表与历史采样统计核查，对照深圳市格睿物联（GRMOT）**IRS42 一体式 485 总线型开环步进驱动器**官方手册（`0x0000=14100, 0x0001=101`）完成根因确诊（证据归档：[pen_com5_b_phase_open_diagnosis_20261218.json](diagnostics/pen_com5_b_phase_open_diagnosis_20261218.json)）：

1. **核心确诊（硬件 B 相缺相 / 开路）**：
   - 官方 IRS42 寄存器定义：`0x000D` 为**当前实际有效电流 RMS（mA）**，`0x000E` 为**当前 A 相电流（s16 mA）**，`0x000F` 为**当前 B 相电流（s16 mA）**；`0x000B/0x000C` 为开环内部步数计数器（无外部编码器物理位置/转向闭环检测）。
   - 全时段实测铁证：
     - 改代码前只读基线（`19:49:20`）：`0x000D=256 mA`、`0x000E=-361 mA`（`|-361|/√2=255.3`）、**`0x000F=-4 mA`**；
     - 上电使能基线（`21:21:59` / `21:22:12`）：`0x000D=193~198 mA`、`0x000E=+273~+281 mA`、**`0x000F=0 mA`**；
     - 全程运动采样统计（`probe + phase1 + phase3` 共 **`2,706` 帧**）：A 相 `0x000E` 在 `-1039..+1236 mA` 正常摆动（`2,103/2,706` 帧 `|I_A| > 200 mA`），而 **B 相 `0x000F` 全程仅 `-17..+6 mA`（`0/2,706` 帧超过 `20 mA`）**；且有 `70/2,706` 帧在 A 相过零时有效电流 `0x000D` 跌至 `0~10 mA`；
     - 用户再次反馈反向后现场只读采样（`21:47:50 ~ 21:53:05`）：`0x000D=360~362 mA`、`0x000E=-511 mA`（`|-511|/√2=361.3`）、**`0x000F=-4~-5 mA`**、`0x0011=31 °C`；故障寄存器 `0x0007=0, 0x0008=0, 0x019A=0, 0x019C=0, 0x019D=0`（历史仅 `0x0194=5 / 0x0195=87(0x57)` 通讯超限记录，驱动器未锁死缺相报警）。
   - **机理解释与上一轮测试边界说明**：两相步进电机失去 B 相后退化为**单相脉振磁场**，起步与受阻瞬间没有确定旋转方向，导致随机正向或反向入步并整段反向运转，同时在 A 相过零点产生零力矩死区，造成 `1 mm/s` 顿挫与 `≥ 2 mm/s` 卡死跳步；因为 IRS42 为开环脉冲计数且驱动器未锁定缺相告警，上一轮 `COM5` 开环冒烟仅核对内部脉冲数 `0x000B/0x000C`，无法发现物理轴真实反转。

2. **软件方向链路复核（零代码修改）**：
   - 核对 [pen/penetration_motor_control/controller.py](pen/penetration_motor_control/controller.py)、[fusion_control/main.py](fusion_control/main.py)、[fusion_control/main_window.py](fusion_control/main_window.py) / [main_window.ui](fusion_control/main_window.ui)、[pen/apps/penetrometer_control_v2/main_window.ui](pen/apps/penetrometer_control_v2/main_window.ui) 与原始 [penetrometer_v1_1.py](file:///C:/Users/www61/OneDrive/JLU/pycharm_code/penetrometer_PK_v1/penetrometer_v1_1.py)，上位机正负方向符号与 `PK_v1` 完全一致；且 `21:53:05` 读回 `0x001E=1500, 0x001F=5000, 0x0030=100, 0x0031=100, 0x0032=100, 0x0033=+300, 0x0034/35=+125,000 (+5.000 mm)`，指令方向与参数完全正确。本轮未改动任何 Python / UI / C 生产代码。

3. **未完成事项（待硬件排查修复后复核）**：
   - 请用户彻底断电检查 IRS42 贯入电机的 `B+ / B-` 相线插头/端子/焊点，并用万用表电阻档对比 `A+–A-` 与 `B+–B-` 两相绕组阻值（排查 B 相开路 vs IRS42 驱动板 B 相 H 桥/电流采样损坏）；修复重新上电后可先只读 `0x000D/0x000E/0x000F` 确认 B 相电流恢复正交对称，再复测方向、速度及按需评估是否添加上位机缺相检测告警。

## 历史状态：`COM5` 实机在线调试与 `1500 mA / 5000 细分 / 100-100-100` 闭环验证完成（2026-12-18）

针对现场反馈“**2mm/s还是卡死**”“**现在1mm/s也启动不顺畅，你在线调试，上下位移可以运动20mm**”，在 `±15 mm`（实际往返 `±2~±6 mm`）硬件安全围栏内对 `COM5`（`19200 8E1`，Slave 1 贯入 + Slave 2 剪切）完成分阶段实机诊断（中间排除了支路掉电后恢复供电）：

1. **实机在线标定核心发现**：
   - **供电与起步共振**：恢复供电前曾出现完全掉电无应答；供电恢复后标定 `0x0030` 为起速（`rpm`）、`0x0031/0x0032` 为加减速时间（`ms`）。上一轮保守参数 `30 / 200 / 200` 会在 `<100 rpm` 低速共振区慢爬约 `160~200 ms`，起步相电流峰值（`mag=1520` / `|r0E|=1236`）显著高于出厂 `100 / 50 / 50`（`mag=1109` / `|r0E|=906`），直接解释了 `1 mm/s` 启动不顺畅。
   - **`0x0038=2` 停不住与模式切换反转失控（Phase 2 复现根因）**：`0x0038=0` 在速度模式（`0x0037=1`）下实测约 `90 ms` 停机并使 `0x0037` 自清零（停机后 `0x0038` 读回恒为 `2`）；但写入 `0x0038=2` 在速度模式下**无法停机**；若在 `0x0037=1` 仍未清零时直接写入 `0x0037=2`（`2f` 实验），驱动器忽略目标脉冲限位而立即以新 `0x0033` 方向持续失控高速运转（`4.54 mm` 处由安全围栏急停截停）。此外位置模式在干净启动下以 `0x0034/0x0035` 符号为准，且 `0x0039=1` 使能时会触发约 `214 ms` 相电流软启动（`r0D/r0E` 从 `37/53` 爬升至 `194/275`）。
   - **在线降细分与加流特性（Phase 3 & V1~V4）**：`0x001F` 在线修改 `5000 / 4000 / 1600` 均**免断电即时生效**（`2.0 mm` 均准确 `1.050~1.052 s` 完成），`5000` 细分将 `2~3 mm/s` 脉冲频宽从 `100~150 kHz` 减半至 `50~75 kHz`（且保留 `0.04 μm/pulse`）；`0x001E` 在线加流 `1200 -> 1500 mA` 可显著提升有效相电流均值（`+36%`），整程驱动温度稳定 `31 °C`。
   - **开环反馈边界**：驱动器当前工作于开环脉冲控制（`0x000B/0x000C` 仅统计内部生成脉冲，`0x000A` 恒 `0`），无外部位置编码器反馈；`COM5` 桌面/空载下 `1.0~3.0 mm/s` 脉冲均 `100%` 到达，真机高阻力插土场景下的防跳步余量需结合后续实际负载观测进一步微调。

2. **生产代码与配置正式修复**：
   - [pen/penetration_motor_control/controller.py](pen/penetration_motor_control/controller.py)：默认参数更新为 **`DEFAULT_CURRENT_MA=1500`、`DEFAULT_SUBDIVISION=5000`（`PULSES_PER_MM=25000.0`）、`DEFAULT_START_SPEED=100`、`DEFAULT_ACC_TIME=100`、`DEFAULT_DEC_TIME=100`、`DEFAULT_REVERSE_SETTLE_S=0.08`、`DEFAULT_ENABLE_SETTLE_S=0.25`、`DEFAULT_STOP_POLL_INTERVAL_S=0.02`**；新增 `sync_from_hardware()`、`0x0039` 使能状态追踪去重、基于 `_read_live_servo_mode()`（`0x0037==0` 轮询）的换向/切模式真停稳拦截、`stop_motor(2)` 自动安全映射为 `0`、`servo_mode=2` 时 `0x0033` 符号与目标脉冲对齐。
   - [fusion_control/main.py](fusion_control/main.py) & [pen/apps/penetrometer_control_v2/main.py](pen/apps/penetrometer_control_v2/main.py)：连接串口初始化贯入控制器后自动调用 `sync_from_hardware()`，若此时处于零脉冲则即刻同步硬件 `1500 mA / 5000` 细分；推荐静默窗更新为 `max(0.20, min(1.0, acc_time/1000 + 0.12))`。
   - [fusion_control/main_window.ui](fusion_control/main_window.ui) / [fusion_control/main_window.py](fusion_control/main_window.py) / [fusion_control/rover_fusion_control.ini](fusion_control/rover_fusion_control.ini) & [pen/apps/penetrometer_control_v2/main_window.ui](pen/apps/penetrometer_control_v2/main_window.ui) / [pen/apps/penetrometer_control_v2/main_window.py](pen/apps/penetrometer_control_v2/main_window.py)：更新默认值为 `1500 mA / 5000 / 100 / 100 / 100 / 80 ms`，并在 INI 加入 `pen_drive/profile_version = 2` 自动迁移（仅当旧 INI 完整匹配 v1 默认 `1200/10000/30/200/200/250` 时无感迁至 v2，自定义参数完整保留）。
   - [test_drivers_and_protection.py](pen/tests/test_drivers_and_protection.py)、[test_ui_compact_and_ext.py](pen/tests/test_ui_compact_and_ext.py) 与 [test_fusion_control.py](fusion_control/tests/test_fusion_control.py)：新增实时 `0x0037==0` 轮询、`0x0039` 使能去重、`0x0038=2` 映射、`0x0033` 对齐、`sync_from_hardware()` 与 INI v1→v2 迁移/自定义保留单元测试。

3. **验证结果**：
   - **`COM5` 实机生产代码闭环冒烟测试通过（`±4 mm` 安全围栏，2026-12-18）**：调用真实 `SharedSerialBus` + `PenetrationMotorController` 执行 `sync_from_hardware()` 后，依次完成 `1.0 / 2.0 / 2.5 / 3.0 mm/s` 往返 `±4 mm`（均精确回零、温度 `31 °C`），以及“持续上行 `0.8 s` → 快速换向持续下行 `0.8 s`（`0.266 s`）→ 立即切换定距上行 `2.0 mm`（`0.269 s`，落地 `-1.9948 mm`）→ 软件回零”全流程零反转漂移，结束 `pulses=0, r37=0, hw=[1500, 5000]`。
   - **全量离线回归通过**（详见下列 `SESSION_LOG` 最新记录）：`pen/tests` **18 项 OK（2.111 s）**、`fusion_control/tests` **13 项 OK（7.598 s）**、`hand_eye_calibration/tests` **11 项 OK（8.514 s）**、`car/scripts/export-sdo-objects.py --check` **47 对象 PASS**、根目录 `tests` **138 项 OK（6.346 s）**。
   - **未完成事项**：当前实机调试均在当前机构台架/空载条件下的 `±6 mm` 内完成，后续在真实插土负荷下高速贯入（`≥ 2.5 mm/s`）时，请结合抽屉按需试调 `1600/1800 mA` 或 `4000` 细分并继续联调整机视觉与底盘。

## 历史状态：贯入电机防失步反相与 >2 mm/s 跳步优化 + 可调“驱动调优”抽屉上线（2026-12-18）

针对现场反馈“**贯入电机有时候会方向对换（速度偏高或启动卡顿抖动之后突然反向转）**”及“**贯入速度超过 2 mm/s 容易电机卡死跳步**”，在不改动串口默认校验位（`19200 8E1`）与默认开环电流/细分（`1200 mA / 10000`）前提下，完成驱动、后台线程与双 GUI 调优功能落地：

- [pen/penetration_motor_control/controller.py](pen/penetration_motor_control/controller.py)：
  - 新增实例可配参数与 `configure_drive()` / `get_drive_config()`；保留 `DEFAULT_CURRENT_MA=1200` 与 `DEFAULT_SUBDIVISION=10000`，将起停默认斜坡调整为保守值（`DEFAULT_START_SPEED=30`、`DEFAULT_ACC_TIME=200`、`DEFAULT_DEC_TIME=200`、`DEFAULT_REVERSE_SETTLE_S=0.25`、`DEFAULT_FRAME_GAP_S=0.005`）；
  - `pulses_to_mm()` / `mm_to_pulses()` / `get_position_mm()` 与运动指令支持联动当前 `subdivision` 换算（默认缺省仍兼容旧调用），新增 `calc_pulse_freq_hz()` 与 `recommended_accel_quiet_window_s()`；
  - 新增 `0x001E/0x001F` 去重写入、`_ensure_ready_for_motion()` 换向或切换定距/持续模式（`1 ⇄ 2`）先发 `0x0038=0` 并等待减速停稳、低速 `start_speed <= |max_speed|` 自动钳位、正速度/距离校验，并严格维持 `stop_motor()` 零阻塞 `sleep`。
- [fusion_control/main.py](fusion_control/main.py) & [pen/apps/penetrometer_control_v2/main.py](pen/apps/penetrometer_control_v2/main.py)：
  - `PenMotorWorker` / `MotorWorker` 新增启动注入 `pen_drive_config` 与 `pen_set_drive_config` 在线更新队列，并在贯入运动启动后维持动态加速静默保护窗（暂停起步段双从站 `25 Hz` 轮询，急停/正常停止立即清零恢复），`AppController._send_pen_motion()` 在速度 `> 2.0 mm/s` 时追加非阻塞高速与参数日志。
- [fusion_control/main_window.ui](fusion_control/main_window.ui) / [fusion_control/main_window.py](fusion_control/main_window.py) & [pen/apps/penetrometer_control_v2/main_window.ui](pen/apps/penetrometer_control_v2/main_window.ui) / [pen/apps/penetrometer_control_v2/main_window.py](pen/apps/penetrometer_control_v2/main_window.py)：
  - 保持 `penSpeedSpin` 调速上限 `10.00 mm/s`（`singleStep=0.25`）以支持高速现场测试；在 `penGroup` 下新增默认折叠的 **驱动调优 ▼ / ▲** 抽屉（可调 `电流(mA)`、`细分`、`起速(rpm)`、`停稳(ms)`、`加速时间`、`减速时间` 与 `恢复默认`，持久化到 `pen_drive/*` INI）及右侧实时 `rpm · kHz · mA`（超 `2.0 mm/s` 或 `100 kHz` 高亮 `[高速]`）。
- **验证结果（全部为离线仿真与离屏 GUI 验证，当前无串口硬件接入，尚未连接实机电机试动）**：
  - `pen/tests` **17 项通过（1.640 s）**（新增驱动去重/换向停稳/低速钳位/细分联动测试，以及抽屉多分辨率零溢出/INI/重置测试）；
  - `fusion_control/tests` **13 项通过（7.316 s）**（新增融合窗口抽屉零溢出、队列同步、`>2.0 mm/s` `[高速]` 提示与日志测试）；
  - `hand_eye_calibration/tests` **11 项通过（8.475 s）**；`car/scripts/export-sdo-objects.py --check` **47 对象 PASS**；根目录 `tests` **138 项通过（6.256 s）**；
  - `QT_QPA_PLATFORM=offscreen` 下对 `FusionMainWindow` 暗色全窗（`1920×1080`）及暗/明双主题 `penGroup` 局部特写截图完成读图检查，字符完整无缺字方框与裁切；更新相关文档无断链。
- **未完成事项**：待实验室上电接入实机贯入机构（`COM5`），按“先用默认保守斜坡复测低速防反转 → 超 `2.0 mm/s` 测试优先降至 `5000/4000` 细分并拉长加速时间 → 按电机铭牌确认是否上调开环电流，同时核查电机相线与 24V 供电”流程完成实机试动调优。

## 历史状态：方案 A 融合总控正式落地（左侧日志下置 + D455F 居中三段 + 右侧贯剪/50Hz/三图上下 + 底部 SDO）（2026-12-18）

按用户选定 **方案 A** 完成 `fusion_control/` 生产界面、控件样式、曲线平衡、单元测试与文档更新：

- [fusion_control/vision_panel.py](fusion_control/vision_panel.py)：`VisionMeasurementPanel` 改为 `QWidget` 外壳，内置纵向 `visionBodySplitter`（`74:26` / `[520, 178]`）——上方 `visionGroup` 承接单行工具栏 + 折叠 `params_drawer` + 单路放大 `16:9` 同帧分割与三维尺寸画布（`result_view`，直接开启 `allow_roi=True`，隐藏 `rgb_view` 与 `view_mode_btn`），下方 `rockResultGroup` 承接 9 列石块测量表（`visionRockTable`，`24 px` 行高）。
- [fusion_control/main_window.ui](fusion_control/main_window.ui) & [fusion_control/main_window.py](fusion_control/main_window.py)：
  - **左栏（`leftColumnSplitter` 纵向 `74:26`、`404~445 px`）**：上置 `controlScrollArea` 操控区，下置 `logGroup`（`运行日志与安全提示`，`1920×1080` 下操控区免滚动且日志达 `256 px`）；
  - **中栏（`upperWorkSplitter` 57%）**：自上而下依次为双行 `monitorGroup`（第 1 行 7 物理量砖块、第 2 行 `IMU` 状态灯/开关 + 三联 IMU 砖块 + `F清零/T清零/全部清零`）→ `visionGroup`（16:9 分割流）→ `rockResultGroup`（识别结果表）；
  - **右栏（`upperWorkSplitter` 43%）**：`curvePairSplitter` 改为纵向排列（默认上下 `贯入+剪切` `1:1`，支持 `50 Hz 波形` 与 `三图同屏` `[240, 240, 310]` 上中下纵向配比），修复 `sampleStatsLabel` 统计裁切与 `1280×760` 横向溢出；
  - **底部（`rightMainSplitter` 下 19%）**：`bottomSdoPageBtn` 更名为 `"四轮 10 Hz SDO"`，跨越中+右宽放置 9 列四轮 SDO 表（并保留 `24B 帧 / 扩展 SDO` 与 `收起底盘区`）。
- [fusion_control/tests/test_fusion_control.py](fusion_control/tests/test_fusion_control.py)：更新布局断言为 `test_option_a_centered_vision_left_log_right_vertical_curves_and_bottom_sdo`，覆盖 4 分辨率对齐、`HEADERS OK / BUTTONS OK`、`三图同屏` 纵向序、`底盘区` 折叠/展开及旧 `dual` INI 兼容。
- **验证结果**：
  - 实渲截图（[fusion_option_a_live.png](file:///C:/Users/www61/.gemini/antigravity/brain/6c45fd8d-c151-4028-89e5-753abef1edd2/fusion_option_a_live.png) 等，全分辨率 `HEADERS OK / BUTTONS OK`）：
    - `1920×1080`：`log=418×256`、`mon=844×98`、`vision=844×506`（`seg_vp=773.3×435.0 (1.778)`）、`rock=844×173`、`curves=634×785`、`sdo=1482×179`；
    - `1680×960`：`log=418×225`、`vision=707×416`（`seg_vp=613.3×345.0`）、`curves=531×665`、`sdo=1242×179`；
    - `1536×864`：`log=418×200`、`vision=625×325`（`seg_vp=451.6×254.0`）、`curves=469×569`、`sdo=1098×179`；
    - `1280×760`：顶栏与右侧工作区无溢出。
  - 同步完成全量离线回归：`fusion_control/tests` **12 项通过**、`pen/tests` **14 项通过**、`hand_eye_calibration/tests` **11 项通过**、`car/scripts/export-sdo-objects.py --check` **47 对象 PASS**、根目录 `tests` **138 项通过**；更新文档 0 断链。
- **未完成事项**：待在实验室实机连接 D455F（视觉+IMU）、底盘（`COM9`）、机构（`COM5`）与传感器（`COM8`）通过 `run_fusion_gui.cmd` 开展整机实操联调及按需重新打包 exe。

## 历史状态：已生成「左下方日志 + D455F 居中三段 + 右侧贯剪/50Hz/三图上下排列 + 底部 SDO」1920×1080 界面效果图（纯预览，未改源码）（2026-12-17）

- 按用户需求（`运行日志与安全提示放在左侧下面`、`D455f居中显示（上实时物理量/中视频流/下识别结果）`、`右侧放贯剪/50hz/三图同屏且贯入剪切上下排列`、`底盘sdo仍然放在最下面`、`先设计界面，给我看效果图`），在 Artifact 目录新建 [render_centered_vision_layouts.py](file:///C:/Users/www61/.gemini/antigravity/brain/6c45fd8d-c151-4028-89e5-753abef1edd2/scratch/render_centered_vision_layouts.py) 并输出 `PySide6` 离屏实渲效果图与对比报告 [centered_vision_layout_options.md](file:///C:/Users/www61/.gemini/antigravity/brain/6c45fd8d-c151-4028-89e5-753abef1edd2/centered_vision_layout_options.md)：
  - **方案 A（推荐）**（[centered_layout_option_a.png](file:///C:/Users/www61/.gemini/antigravity/brain/6c45fd8d-c151-4028-89e5-753abef1edd2/centered_layout_option_a.png)）：左栏 `418 px` 通高（`操控面板 418×759` 免滚动 `fit=True` + 下方 `运行日志与安全提示 418×263`）；中右协同区上层 `[中栏 D455F 三段 846 px（2 行物理量+IMU 846×112 → 16:9 分割流 846×531 / seg_vp 805.3×453.0 → 9 列结果表 846×178） | 右栏 636×831（贯剪上下/50 Hz/三图同屏一键切换）]`，底层跨越中右放置 `底盘四轮 10 Hz SDO`（`1486×161 px`）。
  - **方案 B（底盘全宽通栏置最底）**（[centered_layout_option_b.png](file:///C:/Users/www61/.gemini/antigravity/brain/6c45fd8d-c151-4028-89e5-753abef1edd2/centered_layout_option_b.png)）：底层 SDO 横跨整宽 `1908×159 px`，左栏高度受压缩至 `QScrollArea` 轻微滚动（`运行日志与安全提示 418×168 px`）。
  - **附图（右侧曲线切换态）**（[centered_layout_right_modes.png](file:///C:/Users/www61/.gemini/antigravity/brain/6c45fd8d-c151-4028-89e5-753abef1edd2/centered_layout_right_modes.png)）：对比 `三图同屏`（贯入 / 剪切 / 50 Hz 上中下纵向排列）与 `50 Hz 波形`（双子图）。
- **验证与约束**：全部 3 张 PNG 均经程序化字体/表头/按键裁切检查（`HEADERS OK / BUTTONS OK`）及人工读图确认无错位或文字遮挡；**本轮仅作效果图设计，未修改 `fusion_control/`、`pen/`、`car/`、`hand_eye_calibration/` 或 `tests/` 任何生产代码**，等待用户拍板选择方案 A 或 B 后正式落地。

## 历史状态：新增眼在手上（装法 A）三阶段手眼标定与悬停试扎套件（`hand_eye_calibration/`）（2026-12-17）

- 新增独立子目录 `hand_eye_calibration/`（全量 UTF-8 编码、单位 `mm`，未改动 `car/`、`pen/`、`fusion_control/` 及旧 `Desktop\Hao`），覆盖平地差速四轮探测车 + 固定斜视 D455F 相机（装法 A）+ RS-485 单 Z 轴贯入杆的全流程标定与在线闭环验证（[hand_eye_calibration/README.md](hand_eye_calibration/README.md)）：
  1. **公共配置、几何工具与硬件安全适配器**：
     - `hand_eye_calibration/config.py` & `hand_eye_calibration/generate_charuco_board.py`：封装 `CharucoBoardConfig`（默认 `5×7`、`40 mm` 方格、`30 mm` 码、`DICT_4X4_50`）、`SamplingConfig`、`CalibrationConfig`、`HoverTestConfig` 及 `300 DPI` 1:1 标定板生成（外边距标注 `ID=0` 与 `100 mm` 校尺）。
     - [hand_eye_calibration/geometry_utils.py](hand_eye_calibration/geometry_utils.py)：兼容 OpenCV 4.x 与 5.0.0 `CharucoDetector` 输出形状（`(N, 2)/(N,)` 归一化、绘制重塑）、`cv2.cornerSubPix` 边界与漂移保护、`5×5` ROI 中值深度（严格过滤 `150.0 ~ 2000.0 mm` 与 `NaN/0`）、SO(3)/SE(3) 校验与射线-地面（`Z_V = 0`）求交。
     - [hand_eye_calibration/hardware_interfaces.py](hand_eye_calibration/hardware_interfaces.py)：封装 RealSense `rs.align(rs.stream.color)` 对齐采集、只读复用 [chassis_control.py](chassis_control.py)（`115200 8N1` 速度定量 `0.001` 与二维里程计积分）及 [pen/penetration_motor_control](pen/penetration_motor_control/controller.py) + [pen/serial_bus](pen/serial_bus/manager.py) RS-485 Z 轴控制，建立失效闭锁 `HardwareUpperLimitInterlock` + `SafeChassisGate` 与高保真 `SyntheticRGBDCamera` / `MockChassisBridge` / `MockZAxisAdapter` 离线仿真替身。
  2. **阶段 1 — RGB-D ChArUco 静态多帧降噪采样**：`hand_eye_calibration/collect_charuco_samples.py` 实现按键连拍 10 帧剔除时间跳变取三维坐标均值，每次保存成对 `stop_XXX.json` 与 `stop_XXX.npz`（含 `stop_idx`、`reverse_odom_mm`、`charuco_ids`、`pts_cam_mm (N, 3)`）并同步更新 `session_manifest.json`。
  3. **阶段 2 — 装法 A 外参离线解算与残差诊断**：`hand_eye_calibration/solve_extrinsics_mount_a.py` **严禁调用 `cv2.calibrateHandEye`**（避免平地小车缺少俯仰/横滚旋转导致三维 `AX=XB` 秩亏退化），依次执行多站角点联合 SVD 地面法向 `+Z_V` 拟合、同名 `charuco_id` 跨站位移地面投影提取 `+X_V`、右手系 SO(3) 行列式（`+1`）与正交性检查、光学位移 vs 轮式里程计比例回归 `odometry_scale`、`ID=0` 点扎原点平移定标，并输出每站及逐角点 3D 重投影残差分布表、CSV 明细与全局最大离群点 `(stop_idx, charuco_id)`。
  4. **阶段 3 — 在线对位、安全互锁与悬停试扎**：`hand_eye_calibration/online_align_hover_test.py` 实现有限状态机闭环：恒定外参 `T_C2V` + 射线-地面（`Z_V=0`）求交、5×5 ROI 深度 `Z-Height Anomaly Guard`（连续超阈值拦截异物/石块并停车）、近盲区阈值 `Odom Anchor Latching`（带非异常短时丢帧的最近有效锚点过渡）、`SafeChassisGate` 硬件上限位互锁（未回顶严禁底盘发速）、`Vision Freeze Before Plunge`（底盘抱闸后冻结视觉防扎针入画干扰）与两段式悬停下扎（快进至离地 `10 mm` → 低速工进至 `s_ground - 2.0 mm` 悬停待测 → 回顶确认上限位）。
- **验证结果（离线/合成环境，未接实机硬件）**：
  - `hand_eye_calibration/tests/test_hand_eye_calibration.py` **11 项通过**：涵盖 `150~2000 mm` 边界深度过滤、10 帧降噪采样与 `.json/.npz` 存储、AST 禁用 `calibrateHandEye` 断言、零噪声/含噪及无停靠站 0 盲区外参高精度恢复与里程计尺度回归、25 mm 离群点精确检出、射线求交与 `Z-Height Anomaly Guard` 拦停、失效闭锁硬件上限位互锁、扎前视觉冻结与两段式 `s_ground - 2.0 mm` 悬停验证、闭环全状态机及端到端 CLI `--mock` 子进程管道测试。
- **未完成事项**：待在实验室连接实机 RealSense D455F、底盘（`COM9`）与贯入机构 RS-485（`COM5`，确认上限位寄存器地址/极性及 `s_ground_mm` 实测行程）完成实车多站标定采样与 `2.0 mm` 塞尺悬停验针。

## 历史状态：D455F 界面改为仅显示右侧同帧分割与三维尺寸大图，并扩大视觉区域高度（2026-12-17）

- [fusion_control/vision_panel.py](fusion_control/vision_panel.py)：默认视图切换为 `VIEW_MODE_SEG_ONLY`（标题 `D455F v2 · 同帧石块分割与三维尺寸测量 (16:9 大视图)`），隐藏左侧原始 `rgb_view` 与工具栏 `view_mode_btn`（仍保留 `rgb_view` 实例兼容外部调用），直接在 `result_view` 上启用 `allow_roi=True`、`selected.connect(self._on_roi_selected)` 与 `setMinimumSize(280, 158)`，使 `框选基准` / `自动基准` 与待机停止态均直接作用于分割画面，并将 `body_splitter` 比例调为 `10:8`（`[790, 670]`）。
- [fusion_control/main_window.ui](fusion_control/main_window.ui) & [fusion_control/main_window.py](fusion_control/main_window.py)：调整 `rightMainSplitter` 纵向占比为 `(44, 37, 19)` / `[445, 365, 185]`，设置 `visionTopHost` 最小高 `220 px`、`curvesPanelFrame` 最小高 `170 px`、`motorTable` 行高 `25 px`（最小高 `126 px`），并在 `_load_settings()` 强制调用 `set_view_mode("seg")` 防止旧配置回退双画面；同步更新 [fusion_control/main.py](fusion_control/main.py) 基准框选提示语与 [fusion_control/rover_fusion_control.ini](fusion_control/rover_fusion_control.ini)（`view_mode=seg`）。
- [fusion_control/tests/test_fusion_control.py](fusion_control/tests/test_fusion_control.py)：更新为 `test_layout1_top_right_enlarged_seg_vision_and_lower_monitor`，校验单分割视图启动、`rgb_view` 隐藏、`result_view` 直接框选、`dual` INI 重载仍保持 `"seg"`、高/中/低分辨率无裁切无溢出，并同步更新 [fusion_control/README.md](fusion_control/README.md) 与 [docs/guides/FUSION_CONTROL_AGENT_GUIDE.md](docs/guides/FUSION_CONTROL_AGENT_GUIDE.md)。
- **验证结果**：
  - 全量离线回归通过：`fusion_control/tests` **12 项通过（6.244 s）**；`pen/tests` **14 项通过（1.176 s）**；`car/scripts/export-sdo-objects.py --check` **47 对象 PASS**；根目录 `tests` **138 项通过（6.244 s）**。
  - 多分辨率离屏实渲尺寸实测（全分辨率 `HEADERS OK / BUTTONS OK`，无裁切无溢出）：
    - `1920×1080`（[fusion_layout1_live.png](C:/Users/www61/.gemini/antigravity/brain/6c45fd8d-c151-4028-89e5-753abef1edd2/fusion_layout1_live.png)）：`vision=1488×429`（高度较上一轮 `348 px` 明显扩大）、`seg_vp=632.9×356.0`（`1.778` 严格 16:9）、`rock_tbl=675×360`；
    - `1680×960`：`vision=1248×363`、`seg_vp=515.6×290.0`（`1.778`）、`rock_tbl=564×294`；
    - `1536×864`：`vision=1104×290`、`seg_vp=385.8×217.0`（`1.778`）、`rock_tbl=498×221`；
    - `1280×760`：零溢出。
- **未完成事项**：待在实验室实机屏幕上通过 `run_fusion_gui.cmd` 同时联调 D455F 视觉 + IMU、底盘（`COM9`）、机构（`COM5`）与传感器（`COM8`），并按需重新打包 exe。

## 历史状态：融合主界面集成 D455F 实时 IMU 数据（加速度 / 角速度 / 倾角）与 F8 上下文联动（2026-12-15）

- 新增 [fusion_control/d455f_imu.py](fusion_control/d455f_imu.py)：封装 `RealSenseMotionBackend` 与 `D455fImuWorker(QThread)`，仅打开 RealSense `Motion Module` 原生队列（实机 `SN:419222300927` 跑在 `accel 100 Hz / gyro 200 Hz`），既可独立启动，也可与 D455F RGB-D YOLO 识别并发运行而不冲突；按 D455F 光学坐标系（`+X右/+Y下/+Z前`）结合重力 EMA 解算实时 `Pitch / Roll` 倾角并约 `20 Hz` 刷新界面。
- 更新 [fusion_control/main_window.ui](fusion_control/main_window.ui)、[fusion_control/main_window.py](fusion_control/main_window.py)、[fusion_control/main.py](fusion_control/main.py) 与 [fusion_control/rover_fusion_control.spec](fusion_control/rover_fusion_control.spec)：
  - 在 `monitorGroup` 第 2 行新增 `imuBarLayout`（状态灯 + `连IMU/断IMU` 按钮 + `D455F 加速度 (m/s²)`、`D455F 角速度 (rad/s)`、`D455F 倾角 (Pitch / Roll) + Hz` 三张砖块卡），暗/明双主题同步着色；
  - `AppController.toggle_vision()` 在启动真实视觉识别时自动尝试启动 `imu_worker`，`collect_rover_context_snapshot()` 新增 `d455f_imu` 字段供 `F8` 保存，`request_shutdown()` / `has_active_workers()` 纳入优雅关闭；打包清单同步补入 `d455f_imu.py`。
- **验证结果**：
  - `fusion_control/tests` **12 项通过（5.784 s）**（含新增 `test_d455f_imu_worker_readouts_f8_snapshot_and_shutdown`）；`pen/tests` **14 项通过（1.176 s）**；`car/scripts/export-sdo-objects.py --check` **47 对象 PASS**；根目录 `tests` **138 项通过（6.378 s）**。
  - 真机验证 `RealSense D455F`（`SN:419222300927`）：并发流实验 `rgb=9, dep=10, accel=55, gyro=98 (0.6s)` 与 `D455fImuWorker` 实机直连（`100/200Hz`、`errors=[]`、优雅退出 `disconnected=True`）均成功；并在 `1920×1080`、[fusion_layout1_live.png](C:/Users/www61/.gemini/antigravity/brain/6c45fd8d-c151-4028-89e5-753abef1edd2/fusion_layout1_live.png) 与 `1536×864` 离屏截图审计 `HEADERS OK / BUTTONS OK`。
- **未完成事项**：待在实验室实机屏幕上通过 `run_fusion_gui.cmd` 同时联调 D455F 视觉 + IMU、底盘（`COM9`）、机构（`COM5`）与传感器（`COM8`），并按需重新打包 exe。

## 历史状态：新增面向 Agent 的融合总控完整技术说明与全链接索引（`docs/guides/FUSION_CONTROL_AGENT_GUIDE.md`）（2026-12-14）

- 新增 [docs/guides/FUSION_CONTROL_AGENT_GUIDE.md](docs/guides/FUSION_CONTROL_AGENT_GUIDE.md)：围绕 [fusion_control/main.py](fusion_control/main.py) 详细整理四通道并发线程模型、安全联锁（三路串口冲突、`OverloadProtection`、`parkInterlockBtn`、`Space/Esc` 急停与 `F8` 联动快照隔离）、方案 1 界面模块细节，以及覆盖 `fusion_control/`、根目录底盘协议、`pen/`、`docs/`/`protocol/`、`car/` 与外部 `d455f_v1` 的全路径可点击索引（相对链接 + 绝对路径），便于其他 Agent 一次读取接入。
- 已在 [docs/README.md](docs/README.md) 与 [fusion_control/README.md](fusion_control/README.md) 注册入口，并经脚本校验全部引用的相对与绝对路径有效（`0` 断链）。
- 纯文档新增与校验，未改动任何 Python / C / UI 运行源码（功能与上一轮方案 1 验证基线一致）。

## 历史状态：方案 1 默认改为「贯入+剪切」双曲线，并修复高 DPI/缩放下表头、按钮与 50 Hz Y 轴裁切重叠（2026-12-13）

根据用户实机截图标注与“默认显示贯入剪切图片、检查字体大小保证显示齐全”要求，完成以下精准优化与多分辨率全量核验：

- [fusion_control/main_window.ui](fusion_control/main_window.ui) & [fusion_control/main_window.py](fusion_control/main_window.py)：
  - **默认显示 `贯入+剪切` 双曲线**：调整 `plotTabBarLayout` 顺序及 `_init_state()` 初始调用 `set_plot_view_mode("coop")`，启动即 `50%:50%` 展示贯入与剪切曲线，`50 Hz 波形` / `三图同屏` 保持一键切换；
  - **消除 50 Hz 子图 Y 轴碰撞与重叠**：三张 `Figure` 改用 `layout="constrained"` + `get_layout_engine().set(...)` 动态防碰撞边距，50 Hz 波形上下子图使用短标签（`力 F\n(N)` / `扭矩 T\n(N·m)`）与 `MaxNLocator(nbins=3)` 刻度限制；
  - **顶栏/清零按钮与表头防裁切**：`485/4716` 放宽至 `46/54 px`，顶栏文字按钮改 `setMinimumWidth + Minimum` 弹性自适应（`全局急停(Space)` 最小 `118 px`），清零/收起按钮与 SDO 表格字号适配 `1920×1080`、`1680×960` 与 `1536×864`（125% 缩放）。
- [fusion_control/vision_panel.py](fusion_control/vision_panel.py)：`visionRockTable` 单位列改双行居中表头（`长\n(mm)`、`宽\n(mm)`、`高\n(mm)`、`面积\n(cm²)`），表头固定 `34 px` 高、配 `11 px` 清晰字号与最小宽度 `330 px`（`body_splitter` `9:5`），消除 `长(mm)`/`面积cm²` 字符贴边与裁切。
- **验证结果**：
  - `fusion_control/tests` **11 项通过（5.648 s）**（含 `1920×1080` / `1680×960` / `1536×864` 表头与顶栏按钮字宽零裁切程序化断言）；`pen/tests` **14 项通过（1.093 s）**；`car/scripts/export-sdo-objects.py --check` **47 对象 PASS**；根目录 `tests` **138 项通过（6.247 s）**。
  - 在 `QT_QPA_PLATFORM=offscreen` 下完成 `1920×1080`（[fusion_layout1_live.png](C:/Users/www61/.gemini/antigravity/brain/6c45fd8d-c151-4028-89e5-753abef1edd2/fusion_layout1_live.png)）、`1680×960`、`1536×864` 与 `50 Hz 波形` 实渲读图核验，所有表头、按键与坐标轴均 `HEADERS OK / BUTTONS OK` 无裁切或重叠。
- **未完成事项**：连接真实底盘（`COM9`）、机构（`COM5`）、传感器（`COM8`）与 D455F 相机开展整机实操联调及按需打包。

## 历史状态：方案 1 双栏全宽四层总控落地完成（2026-12-13）

按用户选定的 **方案 1** 完成 `fusion_control/` 工程代码落地与全量验证，全部硬件/联锁/F8 快照/`Space` 急停逻辑完整保留：

- [fusion_control/vision_panel.py](fusion_control/vision_panel.py)：工具栏整合为紧凑单行（`开始识别 / 近距 / 稀疏≈ / 框选基准 / 自动基准 / 左右双画面 / 参数 ▼ / 保存当前组 (F8)` ＋ 遥测/基准标签），下方用水平 `QSplitter` 并排放置 **左右 `16:9` 双视觉画布（左 RGB+ROI | 右同帧分割）** 与 **9 列石块测量表（`visionRockTable`）**。
- [fusion_control/main_window.ui](fusion_control/main_window.ui) & [fusion_control/main_window.py](fusion_control/main_window.py)：保留单行均分顶栏与左控面板，右侧重排为自上而下四层——`visionTopHost`（右上 D455F）→ `monitorGroup`（7 项物理量砖块 + 暖琥珀 `F/T` 突显 + 清零键紧贴其下）→ `三图同屏`（`贯入` / `剪切` / `50 Hz 波形` 三图并排，支持切换视图与扩展页注册）→ 底部 `四轮 10 Hz SDO 表 + 运行日志` 水平并排（可切 `24B 帧 / 扩展 SDO` 及一键收起）；左栏方向盘与档位按键加宽防截断。
- **验证结果**：
  - `fusion_control/tests` **11 项通过（6.223 s）**；`pen/tests` **14 项通过（1.198 s）**；`car/scripts/export-sdo-objects.py --check` **47 对象 PASS**；根目录 `tests` **138 项通过（6.164 s）**。
  - `QT_QPA_PLATFORM=offscreen` 下对真实 `FusionMainWindow` 在 `1920×1080`（[fusion_layout1_live.png](C:/Users/www61/.gemini/antigravity/brain/6c45fd8d-c151-4028-89e5-753abef1edd2/fusion_layout1_live.png)）与 `1280×760` 抓取并视觉核验通过：`combos=(312,313,312)`、`vision=1488×348`、双 `16:9` 画布各 `488.9×275.0 (1.778)`、`rock_tbl=463×279`、`motor_cols=[119×8, 74]`，无重叠与缺字方框。
- **未完成事项**：连接真实底盘（`COM9`）、机构（`COM5`）、传感器（`COM8`）与 D455F 相机开展整机实操联调及按需打包。

## 历史状态：已生成「D455F 右上双路 16:9 左右排布 + 下方物理量监测」3 套 `1920×1080` 效果图（2026-12-13）

根据用户新需求（D455F 显示在右上、两个 `16:9` 视频流左右排布、物理量检测在 D455F 下方上下排列），在 Artifact 目录生成并视觉核验了 3 套 `1920×1080` PySide6 排布效果图（[right_vision_layout_options.md](C:/Users/www61/.gemini/antigravity/brain/6c45fd8d-c151-4028-89e5-753abef1edd2/right_vision_layout_options.md)）：

- **方案 1（推荐）**（`right_vision_layout_1.png`）：左控 + 右侧四层通栏。右上 D455F 横向集成 `[RGB+ROI 16:9 | 同帧分割 16:9 | 9列石块表]`，正下方紧接 7 项物理量监测与清零条，再下方三联实时曲线（贯入/剪切/50 Hz 时域波形）同屏免切换，底部为超宽 9 列四轮 SDO 表 + 日志。
- **方案 2**（`right_vision_layout_2.png`）：左控 + 右上超大画幅双路 `16:9` D455F ＋ 通栏石块表，正下方物理量监测与清零条，底部左曲线选项卡（贯入/剪切 vs 50 Hz 波形）、右四轮 SDO 表 + 日志。
- **方案 3**（`right_vision_layout_3.png`）：三栏分区（左控 | 中贯入/剪切曲线与底部四轮 SDO 表 | 右上 D455F 双路 `16:9` + 石块表 | 右下物理量监测清零与 50 Hz 时域波形）。
- **本轮约束**：纯预览出图阶段，**未改动** `fusion_control/`、`pen/`、`car/` 或 `d455f_v1/` 任何源码；等待用户从方案 1 / 2 / 3 中拍板后再落地修改 [fusion_control/main_window.ui](fusion_control/main_window.ui)、[fusion_control/main_window.py](fusion_control/main_window.py) 与 [fusion_control/vision_panel.py](fusion_control/vision_panel.py) 并补测回归。

## 历史状态：方案 A 单页界面全面紧凑化与可读性优化（顶栏加宽均分、中栏收窄、右栏四轮表放大）（2026-12-10）

根据用户反馈优化了 `fusion_control/` 方案 A 单页界面排布比例与文字可读性，并完成 `1920×1080` 实渲自检与全量回归：

1. **顶部单行高密度串口通栏**（`fusion_control/main_window.ui`、`main_window.py`）：
   - 将两行顶栏合并为 1 行高约 `38 px` 的紧致总线栏，取消空白弹簧、用 `VLine` 分隔，并将冗余状态文本迁至兼容隐藏节点；
   - 三路串口下拉框设为 `Ignored + 1:1:1` 均等拉伸（`1920×1080` 下三框实测宽均 `312~313 px`，弹出列表最小宽 `340 px`），完整显示 `COM9 / COM5 / COM8` 硬件名称。
2. **中栏 D455F 收窄贴合与双行工具栏**（`fusion_control/vision_panel.py`、`main_window.py`）：
   - 视觉顶部控件改为紧凑双行头（低频参数保持折叠），中栏限宽 `410~525 px`（`1920×1080` 下实测 `497 px`，约为旧版的 65%），上下 `16:9` 画面满幅贴合；`visionRockTable` 首末列改为内容自适应，消除“稀疏深度估算”截断。
3. **右栏大幅拓宽与四轮 SDO 监测表清晰度升级**（`fusion_control/main_window.ui`、`main_window.py`、`steering_wheel.py`）：
   - 右栏放宽至 `~1003 px`（`mainSplitter` 拉伸比 `0:2:5`）；右上改用 7 张边框物理量砖块卡 + 清零按键组；
   - 将 `monitorStatusLabel` 并入 `bottomTabBar`，去除 `motorTable` 高度上限与第 8 列固定宽限制，改为 `0..7` 列均分拉伸（实测 `114~115 px/列`）+ `13 px` 粗体字体 + `30 px` 行高居中显示＋状态着色；“24B帧 / 日志”页改为左右 `diagSplitter` 并排；方向按钮与档位符号改用微软雅黑全支持字符（`◎原地` / `⊕推拉` / `←左旋` / `右旋→` / `▼▲`）。
4. **验证**：全量离线回归全部通过——`fusion_control/tests` 11 项（5.980 s，新增顶栏串口宽度/中右栏比例/SDO 列宽/1280 顶栏不溢出断言）、`pen/tests` 14 项（1.241 s）、`car/scripts/export-sdo-objects.py --check` 47 对象一致、根目录 `tests` 138 项（6.271 s）；已通过 `1920×1080` 实渲截图（`fusion_scheme_a_v2_polished.png`）确认全部字体、列宽与比例清晰无误。尚未接实机 D455F 与实车底盘运行联调。

## 上一轮状态：D455F v2 视觉已正式融合进方案 A 单页三栏总控（上下 16:9 双视图 ＋ F8 联动快照）（2026-12-09）

已按用户确认的 4 项方案细节（① 方案 A 三栏指挥舱；② `Space/Esc` 唯一保留为全局急停、视觉保存用 `F8`；③ RGB 与分割图上下垂直排列、严格保持 `16:9`；④ `F8` 保存点云时联动写入整车/贯入/传感器快照），完成 `fusion_control/` 的工程融合与离线验证（未修改 `d455f_v1`、`car/`、`pen/` 既有源码）：

1. **零侵入惰性视觉桥接**（`fusion_control/vision_bridge.py`）：
   - 新增 `VisionBridgeController`，仅在点击“开始识别”时惰性导入 `C:\Users\www61\OneDrive\JLU\pycharm_code\d455f_v1` 的 `MeasurementSession` / `MeasurementWriter`（无相机/无 GPU 环境不影响底盘与贯入仪运行及测试）；
   - `save_current_group()` 同步打包当前底盘 SDO、贯入位移/剪切角及传感器实时/峰值力与扭矩至 `config["rover_context"]`，并在保存完成后于 `samples/` 同级 `rover_snapshots/<sample>_rover_context.json` 输出独立快照，不破坏原样本 13 文件的 `sha256.json` 校验。
2. **上下排列 16:9 视觉面板与方案 A 三栏 UI**（`fusion_control/vision_panel.py`、`fusion_control/main_window.ui`、`fusion_control/main_window.py`、`fusion_control/main.py`、`fusion_control/rover_fusion_control.spec`）：
   - 顶部紧凑两行通栏集中四路硬件状态、`一键全连`、`驻车联锁/超限保护` 与 `全局急停 (Space / Esc)`；
   - 左栏专注驾驶方向盘/十字键与贯入/剪切操控；中栏挂载 `VisionMeasurementPanel`（支持折叠`参数 ▾`抽屉、`上下双画面 / 仅分割大图 / 仅RGB大图` 16:9 切换、上方 RGB 鼠标框选地面 ROI、下方同帧分割尺寸与 9 列石块测量表）；右栏集成物理量清零、贯入/剪切/50 Hz 曲线及四轮 10 Hz SDO/24B 诊断日志；
   - `F8` 快捷键唯一绑定视觉保存（`Space/Esc` 急停不触发存图且不中断相机预览），关闭窗口异步等待 D455F 恢复深度表、释放相机及排空保存队列后再退出。
3. **验证**：全量离线回归全通过——`fusion_control/tests` 11 项通过（6.140 s，含三栏/上下 16:9 几何检查与虚拟视觉/F8 联动/Space 急停隔离测试）、`pen/tests` 14 项通过（1.304 s）、`car/scripts/export-sdo-objects.py --check` 47 对象一致、根目录 `tests` 138 项通过（6.347 s）；并已截取真实窗口 `1920×1080` 离屏渲染图读图确认排版正常。尚未连接实机 D455F 相机与 CUDA0 执行在线出流实拍验证。

## 上一轮状态：RS485 传感器实机连通核验（COM8 19200 8N1）、多波特率自适应与断线重连增强（2026-12-09）

用户反馈 RS485 传感器无读数后经排查为物理线缆松动并重接于 `COM8`（`USB-Enhanced-SERIAL-C CH344`）。在只读核验中，`COM8` 实机 `19200 8N1 / Slave 1 / 0x01C2`（4 字有符号 32 位大端 × `0.005`）连续读取 10/10 成功（单帧响应约 `40 ms`）；随后发现未清零状态下实机扭矩原始值可达 `~65241`（`326 N·m`），会触发原 `max_torque_raw=20000` 限幅误判。本轮已完成如下增强与同步：

1. **驱动自适应探测与放宽未清零阈值**（`pen/sensor_2/communication.py`、`pen/sensor_2/controller.py`）：
   - 保持实机匹配的默认波特率 `BAUDRATE = 19200`（`8N1`），新增 `baudrate` 构造参数与 `autodetect_baudrate(candidates=(19200, 115200, 57600, 9600))`，连接时优先 1 次试读锁定波特率，切换不同波特率传感器亦可自动识别；
   - `SensorController` 默认 `max_force_raw` / `max_torque_raw` 放宽至 `2_000_000`（`±10000 N` / `±10000 N·m`），保证未清零较大初始零漂可直接显示并执行清零，仍拦截 `0x7FFFFFFF` 类故障异常字。
2. **采集线程断线诊断与重插自动重连**（`fusion_control/main.py`、`pen/apps/penetrometer_control_v2/main.py`、`main_window.ui`）：
   - 连接时探测 `autodetect_baudrate()`；若线缆松动/断电暂无应答，立即在日志与状态栏给出明确提示而非静默 `--`，并在连续超时后每 15 周期自动重探测、线缆接回后自动恢复 `connected` 状态；
   - 将两侧 `.ui` 中的模式按钮文案与状态栏提示统一对齐当前 `19200` 默认参数，并更新 `pen/tests` 单元测试与相关 README。
3. **验证**：全量离线回归通过——`pen/tests` 14 项通过（1.148 s）、`fusion_control/tests` 9 项通过（4.585 s）、`car/scripts/export-sdo-objects.py --check` 47 对象一致、根目录 `tests` 138 项通过（6.194 s）；并实机只读连读 `COM8` 5 次全部成功（`AUTODETECT: baud=19200, ok=True`，`F=0.815 N, T=325.630~326.235 N·m`）。

## 上一轮记录：修复贯入电机全程跳步问题（已于本轮回调）（2026-12-09）

根据用户确认（运动全程跳步、无法运动，且贯入驱动参数未切换过，即旧版 `penetrometer_PK_v1` 为 `19200 8N1` 无空闲轮询），在 `pen/`、`fusion_control/` 与 `pen/apps/penetrometer_control_v2/` 完成 3 层修复：

1. **按从站自动探测并切换串口校验位（`8N1` / `8E1`）**（`pen/serial_bus/manager.py`、`pen/penetration_motor_control/communication.py`、`pen/cut_motor_control/communication.py`）：
   - `SharedSerialBus.open_port` 默认改为 `PARITY_NONE (8N1)`；
   - `PenetrationMotorCommunication`（默认 `8N1`，优先 `N→E`）与 `CutMotorCommunication`（默认 `8E1`，优先 `E→N`）新增 `autodetect_parity()` 与 `_apply_bus_format()`，连接时通过 CRC-16 实读自动锁定双方真实校验位并在同口切换前清缓冲静默 `5 ms`，消除驱动器 UART Framing Error 中断。
2. **优化贯入驱动启动寄存器写入序列**（`pen/penetration_motor_control/controller.py`）：
   - 通过 `_ensure_driver_params()` 仅在首次运动或电流/细分参数变更时写 `0x001E/0x001F`（写后稳定 `15 ms`），避免每次运动重复重置内部细分表/斩波器；
   - `0x0030` 运动参数、`0x0039` 使能、`0x0037` 启动之间插入 `6 ms` 帧间保护间隔；`stop_motor` 维持 `0 ms` 零延时急停。
3. **非采集运动期零轮询 + 采集期 `250 ms` 加速静默保护窗与 `10 Hz` 单从站隔离**（`fusion_control/main.py` `PenMotorWorker`、`pen/apps/penetrometer_control_v2/main.py` `MotorWorker`）：
   - 连接时探测校验位并单读一次初值，之后空闲及未开采集的运动全程 **RS485 总线 0 轮询**（仅运动/停机结束后延迟单次读回刷新）；
   - 开启采集后对每个运动起始前 `250 ms`（覆盖 `50 ms` 加速段）强制静默禁读，且仅按 `10 Hz` 单读已开启采集的从站，不再交叉轮询另一从站；同时保留用户对 `pen/sensor_2/communication.py` (`BAUDRATE = 19200`) 的调整。
4. **验证**：全量离线回归通过——`pen/tests` 15 项通过（1.080 s）、`fusion_control/tests` 10 项通过（5.793 s）、`car/scripts/export-sdo-objects.py --check` 47 对象一致、根目录 `tests` 138 项通过（6.283 s）；均为离线/虚拟设备回归，待现场实机试动贯入电机确认跳步消除。

## 上一轮记录：贯入电机跳步问题只读根因排查（2026-12-09）

针对用户反馈“当前贯入电机出现跳步、上一版本未出现”，已只读对比旧版（`penetrometer_v1_1.py` / `penetrometer_PK_v1`）与当前 V2/融合版（`pen/`、`fusion_control/`），锁定以下 3 项软件改动原因（本轮未修改运行代码，待用户确认硬件现象及校验位后实施修复）：

1. **核心主因（25 Hz 无条件双从站 RS485 轮询抢占步进脉冲中断）**：当前版在 `fusion_control/main.py`（475–481 行）及 `pen/apps/penetrometer_control_v2/main.py`（400–406 行）连上串口即以 `40 ms`（25 Hz）不间断背靠背轮询 `Slave 1 (0x000B)` 与 `Slave 2 (0x002C)`；而旧版连接后 0 后台轮询、未点采集时总线静默、采集时亦不交叉轮询 `Slave 2`。开环细分步进驱动器（`10000` 细分）高速脉冲（`10~20 µs`）受高频 UART/Modbus 中断与 `Slave 2` 退避周期（每 2 s 超时切换）冲击，易出现规律性顿挫/跳步。
2. **串口校验位差异（`8E1` vs `8N1`）**：`penetrometer_PK_v1/penetration_motor_control/communication.py` 第 13 行为 `serial.PARITY_NONE`（旧版实际先设剪切 `8E1` 后被贯入覆盖为 `8N1`），当前 `pen/serial_bus/manager.py` 第 39 行与 `pen/penetration_motor_control/communication.py` 第 35 行固定使用 `serial.PARITY_EVEN`（`8E1`）；若驱动器内部设为 `8N1`，每 40 ms 持续错校验位帧会引发频繁 UART Framing Error 中断。
3. **启动重复写入电流与细分寄存器**：`pen/penetration_motor_control/controller.py` 第 92–102 / 122–131 行每次发运动命令都连写 4 帧（含重复重写 `0x001E/0x001F` 开环电流/细分，且与 25 Hz 读轮询无帧间静默），部分驱动器写入该参数时会重置细分相位或 DAC 电流斩波，引发起步瞬间跳步。

## 上一轮记录：传感器连接方式切换（RS485 115200 ⇄ USB-4716）（2026-12-09）

参考 `penetrometer_PK_v1/penetrometer_v1_2.py` 的 `115200 8N1 Modbus-RTU` 传感器接入方案，完成 `pen/sensor_2/` 升级并在 `fusion_control/` 融合总控界面与 `pen/apps/penetrometer_control_v2/` 独立界面同步接入传感器连接方式切换：

1. **RS485 传感器驱动升级**（`pen/sensor_2/communication.py`、`pen/sensor_2/controller.py`）：
   - `SensorCommunication` 严格配置 `baudrate=115200`、`bytesize=8`、`parity=NONE`、`stopbits=1`、`timeout=0.2`、`MODE_RTU`、`clear_buffers_before_each_transaction=True`，并内置 `threading.RLock` 保护读写并发；
   - `SensorController` 解码寄存器 `0x01C2`（4 字有符号 32 位大端 × `0.005`），通过 `0x005E` 分别下发 `[0x0001]` / `[0x0002]` / `[0x00FF]` 清零，对齐 `read_calibrated()` / `zero_force()` / `zero_torque()` / `zero_all()` 接口并保留旧方法兼容。
2. **界面一键切换与三路串口管理**（`fusion_control/` 与 `pen/apps/penetrometer_control_v2/`）：
   - 设备连接卡片增加 `RS485 串口 (115200)` ⇄ `USB-4716 采集卡` 互斥切换及 `sensorPortCombo` / `USB-4716` 联动显隐，支持 `.ini` 模式与串口记忆持久化；
   - `fusion_control/port_selector.py`（及 `pen` V2）新增 `SERIAL-C` / `COM8` 历史传感器通道自动识别，强制拦截底盘、机构与 RS485 传感器同口冲突，采集线程清零通过非阻塞队列串行下发。
3. **验证**：离线回归全量通过——`pen/tests` 14 项通过（1.198 s，含禁用接近开关检查与 RS485 驱动/切换测试）、`fusion_control/tests` 9 项通过（4.613 s）、`car/scripts/export-sdo-objects.py --check` 47 对象一致、根目录 `tests` 138 项通过（6.543 s）；未连接真实物理串口、电机或 USB-4716 执行实机联调，也未执行 PyInstaller 重新打包。

## 上一轮记录：底盘“左拖拽方向盘 + 右十字排列”布局优化（2026-12-07）

本轮按用户要求同步重构 `fusion_control/` 融合总控与独立 `chassis_control_gui.py` 的底盘操控布局：

1. **左拖右十字并排排布**（`fusion_control/main_window.ui`、`fusion_control/main_window.py`、`fusion_control/steering_wheel.py`、`chassis_control_gui.py`）：
   - **左侧**放置拖拽式交互汽车方向盘（紧凑化档位按钮 `D前进`/`R倒车`/`⟳原地`/`✥推拉` 与画布最小尺寸以保障融合左栏 `1280×760` 下无水平溢出）；
   - **右侧**放置 3×3 十字方向键区（`前进` 在上、`后退` 在下、`左旋` 在左、`右旋` 在右、`停止` 居中）。
2. **验证**：新增 `test_chassis_left_wheel_right_cross_dpad_geometry` 几何排布断言并跑通全量离线回归——`fusion_control/tests` 8 项通过（4.240 s）、`pen/tests` 12 项通过（0.693 s）、`car/scripts/export-sdo-objects.py --check` 47 对象一致、根目录 `tests` 138 项通过（6.266 s）；均在 `offscreen` 离线虚拟串口下验证，未连接实车发送真实运动指令。

## 上一轮记录：历史串口自动匹配与交互式汽车方向盘控制（2026-12-07）

本轮围绕串口自动化识别与直觉驾驶体验，升级 `fusion_control/`、根目录 `chassis_control.py` / `chassis_control_gui.py` 及 `pen/apps/penetrometer_control_v2/`：

1. **基于历史实测档案与会话记忆自动选择串口**（`fusion_control/port_selector.py`）：
   - 依据 `diagnostics/archive/2026-12-05/serial/ch9102_com9_after_fix.json` 实测指纹，底盘优先匹配 `COM9`（`CH9102` `VID:PID=1A86:55D4` `SER=5A37020565`），贯入/剪切机构优先匹配 `COM5`（`CH344 SERIAL-B` `VID:PID=1A86:55D5`），蓝牙虚拟口（`COM3/COM4` `BTHENUM`）排在末尾且绝不作为默认端口；
   - 支持 INI 会话记忆（`ports/last_chassis_port`、`ports/last_pen_port` 及各自 HWID），连接或手工选择后自动持久化；同步更新 `chassis_control_gui.py` 与 `pen` V2 独立入口。
2. **交互式汽车方向盘控制**（`fusion_control/steering_wheel.py` + `chassis_control.ControlSession.update_target`）：
   - 在 `fusion_control` 与 `chassis_control_gui.py` 集成带 `D 前进`、`R 倒车`、`⟳ 原地`、`✥ 推拉` 四模式的交互式方向盘；
   - `R 倒车` 与 `✥ 推拉` 倒车区间按实车直觉映射（左打盘左轮慢右轮快、车尾向左倒）；拖动转向保持原 `deadline` 单次时长上限不延长，松手/失焦/急停立即回正 `0°` 并发送 10 帧零速停车，忽略滚轮防止误触，遵守驻车联锁拦截。
3. **验证**：离线回归全量通过——`fusion_control/tests` 7 项通过（4.055 s）、`pen/tests` 12 项通过（0.713 s）、SDO 47 对象目录一致、根目录 `tests` 138 项通过（6.334 s）；未连接实车发送真实运动指令。

## 上一轮记录：新建 `fusion_control/` 融合车辆与贯入仪总控界面（2026-12-07）

本轮按用户要求新建 `fusion_control/` 目录及根目录快捷入口 `run_fusion_gui.cmd`，完整整合底盘控制/10 Hz SDO 监测与 `pen/` 贯入剪切测控 V2（保留原 `chassis_control_gui.py`、`car/` 固件和 `pen/apps/penetrometer_control_v2/` 独立运行与回归能力不变）：

1. **三通道并发架构与零驱动重复**：
   - `ChassisSerialWorker`（`115200 8N1`，直接复用根目录 `chassis_control.ControlSession`、`chassis_diagnostic`、`can_sdo_feedback`）；
   - `PenMotorWorker`（`19200 8E1` RS485，直接复用 `pen/serial_bus.SharedSerialBus`、`penetration_motor_control`、`cut_motor_control`）；
   - `DaqSensorWorker`（50 Hz 研华 `USB-4716`，直接复用 `pen/daq_sensor`、`pen/vendor/Automation`）与 `fusion_control/plot_renderer.py`（动态导入 `pen` V2 高性能保峰绘图渲染器）。
2. **跨子系统安全联锁与紧凑可扩展界面**：
   - 强制拦截底盘与机构串口共用同一物理 COM 口；
   - 默认开启“作业驻车联锁”（贯入/剪切作业或采集中禁止底盘移动，可一键切换）；
   - 红色 `全局急停` 与 `Space`/`Esc` 同步停止底盘（10 帧零速）、贯入+剪切（`-100` 优先级急停）及采集；
   - 对齐 `sensor_6_control_v5` 暗色/明亮双主题与紧凑双栏布局，右栏集成底盘 4×9 SDO 监测表（支持收起）、贯入/剪切双曲线、50 Hz 传感器实时波形及扩展 SDO 诊断与日志页，支持 `rover_fusion_control.ini` 持久化与 `register_extension_tab()` 扩展页注册；附 `rover_fusion_control.spec` 打包配置与 `fusion_control/README.md`。
3. **验证**：全量离线回归通过——`fusion_control/tests` 5 项通过、`pen/tests` 12 项通过、SDO 47 对象一致性校验通过、根目录 `tests` 138 项通过；未连接真实车辆、电机或 USB-4716 执行实机动作。

## 上一轮记录：`pen/` 贯入与剪切测控软件 V2 重构（2026-12-07）

本轮按用户要求对独立子工程 `pen/` 完成以下改造（主工程 `car/` 固件及根目录底盘上位机未改动）：

1. **彻底移除接近开关**：删除 `pen/proximity_switch/` 及全部旧版 `gui_v1*`、`gui_v2*`、`penetrometer_v1_1.py`、`text*.py` 残留；贯入电机回零改为依据自身编码器位置反向软件回零。
2. **仿照 `robotic_arm_v1/apps/sensor_6_control_v5` 重构紧凑可扩展界面并解决卡顿**：新建 `pen/apps/penetrometer_control_v2/`（`main.py`、`main_window.py`、`main_window.ui`、`plot_renderer.py`、`penetrometer_control_v2.spec`），实现暗色/明亮双主题、紧凑双栏布局、INI 参数记忆、线程安全 RS485 共享总线 `serial_bus/`、后台 `MotorWorker`/`SensorWorker` 线程、采集线程级超限保护、像素包络/极值保峰与 `blit`+`draw_idle` 合并渲染、独立双通道传感器清零以及 `MainWindow.register_extension_tab()` 扩展页接口。
3. **目录分类与文档更新**：按 `apps/`、`serial_bus/`、`penetration_motor_control/`、`cut_motor_control/`、`daq_sensor/`、`sensor_2/`、`vendor/Automation/`、`data/`、`demo/`、`picture/`、`tests/` 重组，并形成 `pen/README.md`、`pen/项目文件夹说明.md`、`pen/apps/penetrometer_control_v2/README.md`、`pen/daq_sensor/README.md`。
4. **验证**：在 `pen/` 运行 `unittest discover -s tests -v`，12 项离线回归测试全部通过（零接近开关残留、独立清零、共享串口锁、急停优先级、万点保峰降采样、离屏双主题紧凑布局无溢出、扩展页注册与 XLSX 导出）；未连接真实电机/USB-4716 实机运行。

## 上一轮记录：工程目录与当前任务梳理（2026-12-07）

本轮只读梳理了当前工程根目录文档（`AGENTS.md`、`README.md`、`docs/`）、`car/` STM32F407 固件与 CMake 配置、根目录 Python 上位机（含当前打开的 `chassis_control_gui.py`、`chassis_control.py`、`can_sdo_feedback.py`）、`scripts/organize_files.py` 及 `pen/` 独立贯入仪子目录。Git 工作区当前仅 `.vscode/settings.json` 存在本地 Conda 环境配置改动、`pen/` 未纳入主仓库跟踪；本轮未修改运行源码，未重新构建或烧录固件，等待用户指定下一步具体开发或实机校准任务。以下保留截至 2026-12-05 的最新实机与构建基线。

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
