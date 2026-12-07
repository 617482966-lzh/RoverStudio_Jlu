# 串口控制与 SDO 电机监测界面

更新日期：2026-12-05。当前固件位于 `car/`；先阅读 `CODEX_HANDOFF.md` 和 `docs/protocols/CAN_SDO反馈协议.md`。

运行 `run_chassis_gui.cmd`，或使用 common 环境执行 `python chassis_control_gui.py`。界面复用同一串口进行命令发送和被动接收，不为监测另开串口，也不从 PC 发送 SDO 请求；SDO 查询由主控 CAN 任务完成。

保留现有按住按钮、命令租约、松开/失焦/超时停止与断开前零速逻辑。新增只读四轮监测表，显示位置计数、实际 rpm、电流 A、驱动电压 V、温度、状态字、报警及数据有效性。原始与配置字段保存在 ControlSession 的 motor_monitoring 缓存，供二次开发。

界面会区分未收到、不支持、主控样本过期及 PC 接收过期；不会用目标速度充当实际测量。10 Hz 是主控查询/发布目标，不能从界面刷新率推定每个 SDO 对象都成功以10Hz采样。离线预览 `diagnostics/previews/2026-12-05/sdo_monitor_preview.png` 为模拟样本，不是实车数据。

公共 TelemetryParser 已处理新 E4 无损压缩和旧24字节/E1/E2/E3混流，原 feed 返回底盘字典的API保持；sdo_frames 提供解压后的SDO动态/对象数据。监测界面不改变底层PDO控制协议。

验证：Python全量138项通过，含23项SDO接收/混流/过期/界面联动检查，以及42项SDO/E4协议测试；offscreen预览已检查。界面区分无回传、仅底盘帧、未解码监测、未就绪、不支持、过期和有效零值。预览sdo_compact_monitor_preview.png仍为模拟；2026-12-05修复版已实际下载，用户已确认车辆能动，SWD已读出四节点真实静态数据。现场GUI逐列显示、采样率和单位校准可继续核对，不与模拟截图混淆。
