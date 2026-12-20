# 眼在手上（装法 A）手眼标定与视觉对位贯入系统 (`hand_eye_calibration/`)

针对 **平地差速四轮探测车 + 固定斜视 RealSense D455F 相机（装法 A）+ RS-485 单 Z 轴贯入杆** 的桌面交互标定与闭环视觉对位贯入套件（已精简为单一图形界面主程序入口，原早期命令行脚本已全部移除）。

> **一步步照着做（推荐现场试验直接打开）**：[手眼标定与视觉对位贯入试验操作手册](../docs/guides/手眼标定与视觉对位贯入试验操作手册.md)（专用于 `GP290 12*9-20` 工业哑光经典棋盘格板）。

---

## 一、目录结构

| 文件 | 作用 |
|---|---|
| `gui_app.py` | **唯一可执行主程序（PySide6 桌面交互工作台）**：**顶栏拆分两颗独立连接按钮 `连接底盘/Z轴`（`COM9`/`COM5`）与 `连接相机`（RealSense D455F+IMU）**，支持只连底盘/Z 轴做第 3 页定速定距、只连相机做全手动标定，以及任意顺序独立连断互不干扰（相机 `0x8007001f` 重试失败不断开已连串口）；第 1 组**手动标定全参数录入**（`s_ground_mm` / 板厚 / 格长 / 基准角点行列 / 横偏 `Y0`）、第 2 组**逐站步长 `Δd` / 累计退距 / 横偏 `Δy` 录入与 5 列表格双向联动编辑+JSON 离线重算**、**第 2 页标定板 4 步显式纵向对位面板（`1. 识别标定板`+行列号叠绘 `c0..c10`/`r0..r7` → `2. 选中该角点`/画面吸附选点/`清除选点` → `3. 计算 XYZ 与位移` 双算法 `射线交板面/RGB-D 3D` 展示 `{C}/{V}` 坐标与行进位移 → `4. 下发底盘位移指令并移动 (仅 X 向)`+`■ 刹停`+进度条+`数据源/耗时`反馈；仅 X 向直行不作 IMU 纠偏、不动 Z 轴，支持 `1~100 mm/s` 与 `±5000 mm` 及方向极性/比例校准）**、**第 3 页（`定距与点动`）专用定速定距控制面板（独立前进/后退速度 `1.0~100.0 mm/s`、总位移 `1.0~5000.0 mm`、速度/位移快捷预设、`■ 刹停`、`回原点 (X→0)`、进度条、预计时间与当前里程数据源 `SDO 0.1rpm` / `SDO 余轮降级(缺轮)` / `标帧 1mm/s` 回显及顶栏 `·缺轮` 告警；固定 `wz=0` 不启用 IMU 矫正）**、自动串口识别、明暗双主题、`2.0 mm/s` 贴板悬停与回顶、双向互锁与 IMU 航向防偏均默认关闭（IMU 默认仅监测）及 `T_C2V` 残差诊断表 |
| `adapters.py` | 轻量硬件适配器与可选双向安全互锁/视觉冻结装饰器（`ChassisAdapter` 支持 `cmd_vx_sign`/`odom_vx_sign`/`distance_scale` 极性与比例校准、透传 `odom_source` 及里程方向异常自动急停护卫、`PenetrometerAdapter`、`CameraAdapter`、`SafetyInterlockGuard(interlock_enabled=...)`、`@require_pen_at_top_safe`、`@require_chassis_stopped_and_freeze_vision`、行程自适应超时与 `SyntheticChessboardCamera`） |
| `calibration_workflow.py` | 业务库模块（功能 2 & 3）：Z 轴 `0.5 mm` 微步对刀与 **`2.0 mm/s` `s_ground - 1.5 mm` 贴板悬停/慢速回顶** + `GP290` 棋盘格标定（**支持自定义格长/基准角点/初始横偏 `Y0`、逐站实测前后退距 + 横向位移 `Δy` 的 2D `SO(2)` Procrustes 平面求解、防中途里程清零失真的相关性回归与极性反转标记 `odom_polarity_inverted`、`gp290_raw_stations_v1` JSON 存读**，以及三站自动倒车标定）与 `calib_mount_a.yaml` 导出（严格禁止调用 `cv2.calibrateHandEye`） |
| `visual_penetration_workflow.py` | 业务库模块（功能 4）：加载 `calib_mount_a.yaml`、**标定板 4 步选点对位 API（`detect_calibration_board_in_frame` 88 角点识别与 `{V}` 视野范围汇总、`select_board_target` 角点/像素选点与 `25 px` 吸附、`compute_board_target_in_vehicle` 支持 `ray_plane`/`rgbd_3d` 解算、`compute_target_xyz_and_chassis_displacement` 输出 `{C}/{V}` 3D XYZ 与纯纵向 `chassis_displacement_mm`）及 `LongitudinalTargetPositioningWorkflow`（纯 X 向定距前移 / 视觉X闭环+盲区定距，带 `target_mm`/`remaining_mm`/`traveled_mm`/`cmd_vx_mm_s`/`elapsed_s`/`odom_source` 进度与结果回报，不横偏、不动 Z 轴）**、`±10 mm` 异物遮挡拦截、分段调速（`70 -> 20 mm/s`）与盲区定距补齐、`40 / 15 mm/s` 两段速悬停/作业贯入与 `35 mm/s` 回顶解锁 |
| `imu_heading.py` | D455F 内置 6 轴 IMU 航向保持/防偏控制器：只读复用 [d455f_imu.py](../fusion_control/d455f_imu.py) `RealSenseMotionBackend`（带 `0x8007001f` 打开重试）、静止重力法向与陀螺零偏自标定、斜视陀螺向 `+Z_V` 投影、PI+D 航向闭环、断流/超 `12°` 退化开环守卫与 `MockImuHeadingAdapter` |
| `hardware_interfaces.py` | D455F 对齐采集 (`rs.align`，内置多档分辨率兜底与 `0x8007001f` 自动重试/硬件复位)、底盘 `115200 8N1` 里程计适配器（含 **4 轮 SDO `VELOCITY` `0.1 rpm` 高精度积分**（按 `D = 0.15 m`、`gear_ratio = 8.0`，四轮平均分辨率 `~0.0245 mm/s`，消除 `5 mm/s` 下标准帧 `short 1 mm/s` 截断 `+20 mm` 过冲；**单轮 CAN 离线且下位机 24B 帧归零时自动降级为左右平衡余轮 `sdo_velocity_partial` 并透传 `stale_wheels`**；无有效余轮或极性冲突自动回退 24B `vx_m_s`）与长行程连续指令续期修复）、RS-485 Z 轴封装与离线仿真替身 |
| `geometry_utils.py` | 亚像素角点细化、`5×5 / 7×7` ROI 中值深度（`150~2000 mm`）、SO(3)/SE(3) 校验与射线-水平面（支持地面 `Z_V=0` 及标定板面 `Z_V=board_thickness_mm`）交点计算 |
| `tests/test_workflows_adapter.py` | Adapter 封装、**4 轮 SDO `0.1 rpm` 低速（`5 mm/s` / `1 mm/s`）高精积分、单轮离线余轮降级 `sdo_velocity_partial` 恢复总位移与安全回退单测**、**标定板识别/目标选点/XYZ 转底盘纵向位移与仅 X 向移动 4 步闭环单测**、连续速度续期、极性/比例与反转急停护卫、功能 1~4 双向互锁、无互锁+`2.0 mm/s` 慢速悬停、全手动参数与 JSON 持久化、RealSense `0x8007001f` 重试兜底单测 |
| `tests/test_imu_heading.py` | D455F 斜视 `40°` 重力法向投影、假 Motion 后端标定/积分/断流与瞬时 `0x8007001f` 打开重试、履带跑偏 IMU 闭环抑偏对比与失灵退化单测 |
| `tests/test_gui_app.py` | PySide6 桌面交互界面（`offscreen` 双主题、无裁剪布局、硬件与相机独立分连/任一先后断开/相机 `0x8007001f` 不误断串口、仅连相机全手动步长/累计/横偏联动校准、**标定板 4 步选点与双算法 XYZ 解算+进度条定距对位**、画面点击吸附选点+纯 X 向对位+第 3 页定距移动、IMU 航向控制、连接失败不漏串口、Verify 悬停确认、E-STOP 急停）单测 |

---

## 二、主程序启动方法

```powershell
# 直接双击根目录快捷脚本 run_hand_eye_gui.cmd，或在终端执行：
& C:\Users\www61\anaconda3\envs\common\python.exe hand_eye_calibration/gui_app.py

# 无硬件先用离线仿真 Mock 演练整套标定与 Verify/Work 贯入流程：
& C:\Users\www61\anaconda3\envs\common\python.exe hand_eye_calibration/gui_app.py --mock
```

- 界面顶栏提供两颗完全独立的连接按钮：**`连接底盘/Z轴`**（`COM9` / `COM5` 串口或 Mock 底盘+Z 轴）与 **`连接相机`**（RealSense D455F RGB-D + 内置 IMU 或 Mock 合成标定板相机），支持只连底盘/Z 轴做第 3 页定速定距、只连相机做全手动标定，或随时单独断开/重连相机而不断开已连接的底盘/Z 轴；
- 界面默认自动复用 [fusion_control/port_selector.py](../fusion_control/port_selector.py) + [fusion_control/rover_fusion_control.ini](../fusion_control/rover_fusion_control.ini) 识别底盘（`COM9`）与 RS-485 贯入电机（`COM5`）；
- 点击 **`连接相机`** 打开 RealSense D455F 时如遇 Windows UVC 瞬时 `HResult 0x8007001f` 报错会自动重试（最多 4 次含硬件复位恢复），失败仅清理相机资源而不会断开已打开的 `COM9`/`COM5` 底盘与 Z 轴连接；同理 `COM9`/`COM5` 半途连接失败会自动释放已打开串口；
- 标定与对位过程中可按需启用 **D455F IMU 航向防偏**（**界面现默认关闭 `启用 IMU 航向防偏 (默认关)` 仅作实时偏航监测；第 2 页选点定距及第 3 页 `定距与点动` 定速定距面板均固定关闭 IMU 纠偏，严格纯直线 `wz = 0` 行走以免偏飘**）；若需要仅在全自动倒车/全自动贯入阶段开启 IMU 闭环，须先在 **定距与点动** 页点一次 **`左转 (+wz)`** 确认 `符号 +1 / -1`。

> **为何禁用 `cv2.calibrateHandEye`**：平地四轮底盘仅有平面内平移与偏航，缺少俯仰（Pitch）/横滚（Roll）激励，导致传统三维 `AX=XB` 方程矩阵秩亏退化。`calibration_workflow.py` 采用 SVD 多站地面法向拟合 + 跨站共线后退轨迹投影 + 光学校准尺度回归 + `C7` 基准偏移定标的闭式几何解法。

---

## 三、离线测试

```powershell
$env:QT_QPA_PLATFORM='offscreen'
& C:\Users\www61\anaconda3\envs\common\python.exe -X faulthandler -m unittest discover -s hand_eye_calibration/tests -v
```
