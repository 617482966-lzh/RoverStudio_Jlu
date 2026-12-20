# 项目会话与开发记录

后续每轮任务在本文件追加记录，同时更新根目录 `CODEX_HANDOFF.md`。这是当前会话可见请求和工作结果的项目记录，原始完整聊天及未提供的其他会话不在此自动导出。

## 2026-12-04：前序固件工作摘要

- 用户要求排查串口/遥控切换死机，采用 FreeRTOS，将车辆 CAN 代码拆为独立文件，建立 CMake 并实际构建。
- 完成输入队列、控制权管理、CAN RTOS 任务、独立车辆协议模块、CMake/GCC 移植和 ST-LINK 下载任务。随后修复 CAN IRQ 优先级引发断言而使 USB PS2/OLED 一同停止的问题。
- 用户要求提供串口协议、保存交接 MD；已保留 11 字节运动控制和 24 字节反馈协议，建立 `CODEX_HANDOFF.md`。
- 用户报告回传全零；修复整帧被转向初始位置门控的问题，只保留阿克曼速度计算保护。
- 用户提供 YZ-AIM CANopen 手册，要求参考 PDO 解析速度等信息。增加四节点实际位置/速度解码、52 字节 E1 扩展、独立上位机解码；当时固件 200 项、上位机新增 31 项软件检查通过。
- 上述修改原位于 Desktop\Hao，没有在该会话中实际烧录验证。上位机 GUI 的既有独立进展保留于交接文档，不与固件实测混淆。

## 2026-12-05：统一目录，PDO 控制 + SDO 监控

用户需求：

> 实时更新 md，将所有相关代码放在 C:\Users\www61\OneDrive\JLU\pycharm_code\RoverStudio_Jlu 中，方便二次开发，此后的对话数据也放在其中。修改代码，底层控制还是 PDO，但是其他数据通过 SDO 传输反馈，频率 10 Hz；尽可能获取所有电机信息，例如电流、实时速度位移等。

执行记录（已完成代码与软件验证）：

- 对比两份固件，旧 car 无独有的有效源码；已将旧 car 完整归档到 `diagnostics/firmware_legacy_20261205/`。
- 已将最新版源代码、手册、引脚图、构建/下载脚本和完整运行工具链迁入新的 `car/`，未搬旧 build/OBJ/HEX 缓存；后续只在此开发。
- 按手册定义 12 项动态 SDO 对象和 35 项慢速对象；SDO 只发读取请求，PDO 控制保持原路径。
- 完成四节点独立非阻塞 SDO 调度、10 Hz 数据发布、三路 UART DMA 整包发送。12 个动态对象目标 10 Hz，35 个慢对象轮询；超时、不支持和缓存年龄显式记录。
- 控制仍通过 PDO；四驱反馈源改为 SDO 实测位置/速度，保留原 24 字节与 E1，并增加 E2 动态快照、E3 单对象详细快照。
- 上位机已接入 SDO 混流解码与同串口被动读取，GUI 新增四轮位置/转速/电流/电压/温度/状态/报警/有效性表，保留运动租约与停止逻辑。
- 三种迁移后 ARM 构建通过；固件 11 套脚本 301 项独立检查通过（禁用 SDO 用例另重复 5 次），Python 全量 113 项通过。GUI 预览使用离线模拟样本并已视觉检查。
- 构建、测试日志及 SHA256 摘要存入 diagnostics；旧源码备份历史也迁入 `diagnostics/source_history_20261205/`。
- 已建立根 `AGENTS.md` 的后续文档/会话追加约定，更新 `CODEX_HANDOFF.md`、README 和 SDO 协议，保留历史交接归档。
- 未烧录新固件、未打开真实串口、未发送真实运动命令；实机数据、实际采样率及单位方向仍待验证。

## 2026-12-05：监测报文无损压缩

用户要求：自行把数据压缩进回传上位机报文中；附图显示四轮节点和测量值为 `--`，状态为等待 SDO。

已完成：保留原24字节底盘帧，将E2动态和E3对象详情合并为E4无损压缩帧，省去重复E1默认发送。RLE8有收益才压缩；原始位、CRC、宽度、有效性、时间与错误码均保留。最大组合从408降到367字节；真实C稀疏样本E4为100字节，组合124字节，较408减少约69.6%。该比例是软件样本结果，实际随数据变化。

- 固件PackCompact与原始回退完成；默认只发24+E4。上位机自动解压并展开原E2/E3字典，旧格式兼容。
- GUI已区分无RX、只收到底盘、未解码到监测、收到监测但电机数据未就绪、不支持、过期及有效0；提示SDO查询由主控完成。
- Debug/Release/CAN关闭构建通过，11套固件脚本314项独立检查、Python全量138项通过。真实生产C编码向量与Python逐字段对拍通过；E4到GUI链路已用离线模拟验证。
- 原生反馈路径测试的mock补入SDK原有u16类型，以适应新增压缩API声明；没有更改实际数据采集或控制语义。
- 用户随后发送“继续”，本轮继续完成全量验证与文档保存，原任务范围保持。
- 当前协议、SHA256摘要、日志和黄金向量已保存；本会话没有烧录、打开真实串口或发送电机命令，截图不能单独确认板端SDO是否成功。

## 2026-12-05：串口指令已发但车辆不动（已恢复）

用户原文：“车接受指令不动了，修复问题”。用户补充：串口上位机按住按钮时 TX 帧数增长，并配合持续发送一次前进指令。

已通过 ST-LINK HOTPLUG 只读获取证据：

- 板内执行代码对应旧 Desktop\Hao Debug 版本，和该BIN仅8字节对齐填充差异；不是当前car新SDO/E4版本。当前ELF符号地址不能直接套用到旧板，后续分析已使用旧ELF匹配地址。
- 用户发送时，UART3控制源生效，Move_X与四轮Target均为0.01m/s，Check=0、Zero_radius_Turn=0，最近有效帧距采样约62ms。输入链路没有被SDO缺失阻止。
- CAN邮箱为0x404、DLC8、0F0003F5FFFFFF00（速度-11rpm）。这是主控已装入的非零报文，不等于电机已经执行。
- CAN发送失败累计值有历史记录，但随后两次采样未增长、当前ESR=0，不能宣称当前总线持续错误。
- 已将开发板完整512KiB Flash只读备份到 diagnostics/motion-board-full-before-fix.bin，读取过程没有复位、擦除或发送运动命令。

修复工作：匹配手册将RPDO3有效长度改为7；修复latest批次每次重置游标导致后续节点饥饿的调度问题；增加完整串口→运动学→PDO命令路径测试。旧Desktop工作区的构建/下载/调试配置已重定向到新car，旧源文件保持。

SDO精简回复兼容已完成：只有满足CS声明有效字节数的回复才接受，不足头部/数据/abort均拒绝；原8字节填充回复仍兼容。实板读到速度等对象宽度为2，未单独记录线上SDO回复DLC，不能混淆两者。

完成结果：

- 13套固件原生脚本388项独立检查、Python全量138项、Debug/Release/CAN关闭三种ARM构建均通过。新增公平性22项、完整命令路径30项，SDO检查增加至76项。
- 通过指定ST-LINK将修复Debug HEX实际下载、校验并复位运行；日志`diagnostics/motion-flash.log`。已核对新复位向量与当前ELF一致，SystemFault.reason=0。
- 真实SDO缓存四节点1/3/2/4的12项动态量均有效；静止时速度0、电流0.004A，状态字均0x0437、报警0，电压约21.94~22.48V，温度26~29℃。原始快照为`motion-sdo-live.json`。
- 用户再次操作上位机后明确答复：“车辆已经能动了”。助手没有发送运动指令；运动恢复由用户现场确认。未将静止快照说成测得非零转速，也未声称已做完整采样率校准。
- CODEX_HANDOFF、协议、README和会话记录已同步；验证摘要`motion_validation_summary.json`包含备份、当前固件和源码的SHA256。

## 2026-12-05：运动时无回传（已恢复）

用户原文：“运动过程中，没有回馈数据”；截图RX184字节，底盘/SDO均0帧。实板SWD读取三路DMA提交5404、完成0、错误5404，SDO仍正常采集。

- 修正新增UART DMA实现：启用FIFO模式，先禁止UART DMAT、配置并使能stream，再允许UART请求；错误中断记录last_error_flags。没有改PDO控制、SDO周期或E4格式。
- 新固件已下载/校验/复位。首次检查三路提交108/完成107/错误0；随后均提交/完成1059、错误0，SystemFault=0。
- 用户确认原文：“已经有持续反馈，电机数据能显示”。该结果为现场用户确认，未冒充GUI模拟截图。
- 13套固件回归390项、Python138项及Debug/Release/CAN关闭构建通过。日志feedback-*，摘要feedback_validation_summary.json，升级前板端程序备份feedback-before-flash.bin。

## 2026-12-05：当前可读数据清单

用户要求：“当前可以读取整车的哪些数据？给我一个表”。核对整车报文、SDO对象目录和上位机单位换算，新增根目录`当前可读数据清单.md`，列出整车7类反馈、每电机12项动态和35项慢速对象、界面显示范围与查询/发布周期。说明主控电压12.6 V限幅及编码器电池并非动力电池SOC等限制。本轮仅整理文档，未修改/编译/烧录固件，未进行新增实机测量或运行回归。

## 2026-12-05：整理文件与自动归档

用户原文：“整理文件夹以及文件，自动归档文件”。分类移动66个文件：当前协议/指南/数据参考进入docs子目录，旧PDO方案和串口历史说明进入docs/archive，运动/反馈证据按日期与主题放到diagnostics/runs，历史日志进入archive，预览图独立保存。已有大型固件归档和pen独立工程保持原位置。

新增默认只预览的`scripts/organize_files.py`及一键`organize_files.cmd`，支持显式执行、已知名称自动分类、碰撞预检拒绝覆盖、目录约束、归档清单及SHA-256核验。未删除文件或更改应用/固件逻辑。历史证据内容保持，当前文档路径更新，旧路径映射见`diagnostics/manifests/organization-20261205-150340-770463.json`。

验证：66项归档清单校验通过，重复预览0项；上位机138项离线测试、SDO47对象目录校验通过；Debug CMake配置/增量构建通过（ninja无需编译）。未烧录或发送运动指令。后续可运行归档脚本分类新产生的已知诊断文件；未安装计划任务。

## 2026-12-07：阅读工程目录与梳理当前任务

用户需求：

> 阅读当前文件夹，理解当前任务

处理结果：

- 只读梳理根目录文档（`AGENTS.md`、`CODEX_HANDOFF.md`、`README.md`、`docs/` 导航与协议/参考清单）、`car/` STM32F407 固件结构（PDO DLC7 控制、47 项只读 SDO 调度、10 Hz 24B+E4 无损压缩三路 UART DMA 回传）、Python 上位机（`chassis_control_gui.py`、`chassis_control.py`、`can_sdo_feedback.py`）、`scripts/organize_files.py` 及 `pen/` 独立贯入仪工程。
- 核查 Git 工作区状态：仅 `.vscode/settings.json` 存在本地 Conda 环境配置改动，`pen/` 为未跟踪目录；已按 `AGENTS.md` 同步更新 `CODEX_HANDOFF.md`、`docs/SESSION_LOG.md`、`docs/conversations/2026-12-07.md` 与 `docs/README.md`。

验证：本轮仅做代码与文档只读核对及会话记录同步，未修改业务源码，未运行构建、烧录或串口操作。

未完成事项：实机采样完成率与 CAN/DMA 持续负载评估、速度/电流/电压/编码器位置与轮周减速比物理单位校准、单电机断线隔离与看门狗核验，以及用户后续指定的上位机/固件二次开发任务。

## 2026-12-07：`pen/` 贯入与剪切测控软件去接近开关、V2 紧凑防卡顿界面与目录分类改造

用户需求：

> 针对该软件进行修改
> 1、该硬件上没有接近A开关相关，所以删除所有接近开关相关的程序
> 2、调整界面，界面设置仿照“C:\Users\www61\OneDrive\JLU\pycharm_code\robotic_arm_v1\apps\sensor_6_control_v5”的界面修改，自行优化卡顿等问题，当前界面尽可能紧凑，后续要增加其他功能
> 3、文件夹管理方式也要更新，向“C:\Users\www61\OneDrive\JLU\pycharm_code\robotic_arm_v1\apps\sensor_6_control_v5”看齐，根据不同类型文件以及依赖项分类
> 4、形成md

处理结果：

- 彻底删除 `pen/proximity_switch/`、旧入口 `pen/penetrometer_v1_1.py` 及所有 `gui_v1*`、`gui_v2*`、`text*.py` 残留；贯入电机回零改为依据自身编码器计数（`0x000B/0x000C`）反向软件回零。
- 按 `robotic_arm_v1` 分层规范重构 `pen/` 目录：`apps/penetrometer_control_v2/`、`serial_bus/`、`penetration_motor_control/`、`cut_motor_control/`、`daq_sensor/`、`sensor_2/`、`vendor/Automation/`、`data/`、`demo/`、`picture/`、`tests/`，并补齐 `requirements.txt`、`requirements-build.txt` 与 `.gitignore`。
- 对标 `sensor_6_control_v5` 完成 V2 紧凑界面与防卡顿架构：`MainWindow`（暗色/明亮双主题、INI 记忆、`register_extension_tab()` 扩展页接口）、`SharedSerialBus` 共享串口锁、`MotorWorker`（急停优先级队列 + 离线从站退避）、`SensorWorker`（50 Hz + 采集线程超限保护 + 独立双通道清零）、`plot_renderer.py`（像素包络/块极值保峰压缩 + `blit` + 100 ms `draw_idle` + 隐藏页跳过）及流式 XLSX 导出。
- 编写 `pen/README.md`、`pen/项目文件夹说明.md`、`pen/apps/penetrometer_control_v2/README.md` 与 `pen/daq_sensor/README.md`；主工程 `car/` 固件及底盘上位机保持未动。

验证：在 `pen/` 目录使用 `common` 环境离屏运行 `python -m unittest discover -s tests -v`，4 个测试文件共 12 项测试全部通过（`OK`）。未连接真实贯入/剪切电机及 USB-4716 硬件进行实机测试，也未执行 PyInstaller 打包。

未完成事项：真实电机与 USB-4716 实机联调、按需执行 PyInstaller 打包及后续功能页扩展。

## 2026-12-07：新建 `fusion_control/` 融合控制界面（车辆 + 贯入仪）

用户需求：

> 1、新建一个文件夹，用于融合最终的控制
> 2、整合chassis_control_gui.py控制车辆功能与pen的功能，融合新的控制界面，由此可以控制车辆和贯入仪

处理结果：

- 新建 `fusion_control/` 目录（`__init__.py`、`main.py`、`main_window.py`、`main_window.ui`、`plot_renderer.py`、`rover_fusion_control.spec`、`run_fusion_gui.cmd`、`picture/`、`tests/test_fusion_control.py`、`README.md`）及根目录 `run_fusion_gui.cmd`，并在根目录 `README.md` 补充启动说明。
- 直接复用根目录 `chassis_control.ControlSession` / `can_sdo_feedback` 与 `pen/` 的 `SharedSerialBus` / `penetration_motor_control` / `cut_motor_control` / `daq_sensor` / `plot_renderer`，以三路独立后台线程并发运行。
- 实现双串口同口冲突拦截、默认开启的作业驻车联锁、全局急停联动（`Space`/`Esc`/按钮同步停止底盘与贯入剪切并停止采集）、采样线程级超限保护、暗色/明亮双主题、底盘 SDO 4×9 监测表 + 5 项扩展 SDO 诊断表、贯入/剪切保峰双曲线、50 Hz 传感器时间波形、流式 XLSX 导出、INI 参数记忆与 `register_extension_tab()` 扩展接口。
- 原 `car/` 固件、根目录 `chassis_control_gui.py` 及 `pen/apps/penetrometer_control_v2/` 独立运行与测试均完整保留。

验证：全量离线回归通过——`fusion_control/tests` 5 项通过、`pen/tests` 12 项通过、`car/scripts/export-sdo-objects.py --check` 47 对象一致、根目录 `tests` 138 项通过。未连接真实车辆底盘、贯入剪切电机或 USB-4716 执行实机验证，也未执行 PyInstaller 打包。

未完成事项：真实三路硬件联机联调与现场试动验证、按需 PyInstaller 打包及后续扩展功能模块接入。

## 2026-12-07：基于历史记录自动选择串口 & 车辆控制界面加入汽车方向盘

用户需求：

> 1、根据之前的记录，自动选择串口
> 2、车辆控制界面，加入类似于方向盘的设计，符合人类操作直觉

处理结果：

- 新建 `fusion_control/port_selector.py`，依据历史诊断记录 `ch9102_com9_after_fix.json`（底盘 `COM9`/`CH9102`/`1A86:55D4`/`SER=5A37020565`，机构 `COM5`/`CH344 SERIAL-B`/`1A86:55D5`）与 INI 会话记忆建立多级自动选口逻辑，排除蓝牙虚拟口（`BTHENUM`）默认抢占；接入 `fusion_control`、根目录 `chassis_control_gui.py` 与 `pen/apps/penetrometer_control_v2/`。
- 在 `chassis_control.ControlSession` 新增 `update_target(vx, wz, duration=None)`，支持连续比例转向同时严格保留单次运动时长上限 `deadline` 不被拖动延长。
- 新建 `fusion_control/steering_wheel.py`（`SteeringWheelWidget`），支持 `D 前进`、`R 倒车`（实车左打左倒直觉）、`⟳ 原地` 与 `✥ 推拉` 四种模式、松手/失焦自动回正并发送零速帧、滚轮防误触、双主题适配与微调按钮双向姿态联动；同步集成至 `fusion_control` 主界面与独立 `chassis_control_gui.py`，并更新 `rover_fusion_control.spec` 与相关说明文档。

验证：全量离线回归通过——`fusion_control/tests` 7 项通过、`pen/tests` 12 项通过、`car/scripts/export-sdo-objects.py --check` 47 对象一致、根目录 `tests` 138 项通过。未连接真实车辆或贯入仪执行实车运动验证。

未完成事项：真实底盘与贯入剪切机构现场试车/方向盘手感微调与按需打包。

## 2026-12-07：底盘控制区改为“左拖拽方向盘 + 右十字方向键排列”

用户需求：

> 前进后退上下排布，左旋右旋左右排布，他们呈十字排列
> 拖拽界面放在左边，十字排列放在右边

处理结果：

- 紧凑化 `fusion_control/steering_wheel.py` 档位按键文本与画布最小尺寸，确保左侧方向盘与右侧 3×3 十字键并排时在 `1280×760` 左栏宽度内无水平溢出。
- 重排 `fusion_control/main_window.ui` / `fusion_control/main_window.py` 及独立 `chassis_control_gui.py` 的底盘操控布局：左侧为交互式拖拽方向盘，右侧为 3×3 十字方向键（上 `(0,1)` 前进、下 `(2,1)` 后退、左 `(1,0)` 左旋、右 `(1,2)` 右旋、中心 `(1,1)` 停止），保持原 `self.buttons` 顺序及全部控制/安全联锁逻辑不变。
- 在 `fusion_control/tests/test_fusion_control.py` 新增 `test_chassis_left_wheel_right_cross_dpad_geometry`，离屏校验证书坐标下融合界面与独立界面的左右分布和十字对齐关系，同步更新 `fusion_control/README.md`、`docs/guides/CHASSIS_GUI_README.md`、`CODEX_HANDOFF.md` 与 `docs/conversations/2026-12-07.md`。

验证：全量离线回归通过——`fusion_control/tests` 8 项通过（4.240 s）、`pen/tests` 12 项通过（0.693 s）、`car/scripts/export-sdo-objects.py --check` 47 对象一致、根目录 `tests` 138 项通过（6.266 s）。未连接真实车辆执行实车运行验证。

未完成事项：真实底盘与贯入剪切机构现场试车、方向盘手感和十字按键比例现场实观确认、按需打包。

## 2026-12-09：升级 RS485 传感器驱动并支持界面切换连接方式

用户需求：

> C:\Users\www61\OneDrive\JLU\pycharm_code\penetrometer_PK_v1
> 读取penetrometer_v1_2.py的传感器连接方式，这版本使用485连接：    def setup_communication(self):
>         """设置通信参数"""
>         self.instrument.serial.baudrate = 115200  ## 波特率
>         self.instrument.serial.bytesize = 8   # 数据位
>         self.instrument.serial.parity = serial.PARITY_NONE     # 校验位
>         self.instrument.serial.stopbits = 1   # 停止位
>         self.instrument.serial.timeout = 0.2         # 超时时间
>         self.instrument.mode = minimalmodbus.MODE_RTU       # 使用RTU模式
>         self.instrument.clear_buffers_before_each_transaction = True         # 每次发送前清空缓冲区
>
> 界面可以切换传感器连接方式

处理结果：

- 参考 `penetrometer_PK_v1/penetrometer_v1_2.py` 与 `sensor_2/`，升级本仓库 `pen/sensor_2/communication.py`、`pen/sensor_2/controller.py`、`pen/sensor_2/__init__.py` 为 `115200 / 8N1 / timeout=0.2 / MODE_RTU / clear_buffers_before_each_transaction=True`，增加 `threading.RLock`、统一 `read_calibrated()` / `zero_force()` / `zero_torque()` / `zero_all()` 接口与越界校验，同时兼容旧方法名。
- 扩展 `fusion_control/port_selector.py` 识别 `CH344 SERIAL-C`（`COM8`）传感器串口；在 `fusion_control/`（`main_window.ui`、`main_window.py`、`main.py`）和 `pen/apps/penetrometer_control_v2/`（`main_window.ui`、`main_window.py`、`main.py`）同步增加 `RS485 串口 (115200)` ⇄ `USB-4716 采集卡` 一键切换、`.ini` 持久化、三路串口互斥防冲突检查及非阻塞清零队列，并同步更新两份 `.spec` 的 `hiddenimports`。
- 在 `pen/tests/` 与 `fusion_control/tests/` 补充 RS485 参数/解码/清零/模式切换/三路冲突/虚拟线程采样与超限停机测试，并更新相关 README、`CODEX_HANDOFF.md` 与 `docs/conversations/2026-12-09.md`。

验证：全量离线回归通过——`pen/tests` 14 项通过（1.198 s）、`fusion_control/tests` 9 项通过（4.613 s）、`car/scripts/export-sdo-objects.py --check` 47 对象一致、根目录 `tests` 138 项通过（6.543 s）。未连接真实 RS485 传感器、USB-4716 或车辆底盘执行实机采集。

未完成事项：真实 RS485 传感器（`115200 8N1`）与 USB-4716 现场实机切换验证、底盘实车联调及按需 PyInstaller 打包。

## 2026-12-09：贯入电机跳步问题原因排查（只读对比，未改动控制代码）

用户需求：

> 现在贯入电机出现跳步问题，上一版本没有出现，查找原因

处理结果：

- 逐文件对比上一版本（`penetrometer_v1_1.py` 及 `C:\Users\www61\OneDrive\JLU\pycharm_code\penetrometer_PK_v1` 的驱动与 Git 提交历史）与当前版本（`fusion_control/main.py`、`pen/apps/penetrometer_control_v2/main.py`、`pen/penetration_motor_control/`、`pen/serial_bus/manager.py`），定位 3 项直接相关改动：
  1. **核心主因**：新版只要打开机构串口即无条件以 `MOTOR_POLL_INTERVAL_S = 0.04 s`（25 Hz）循环背靠背读取 `Slave 1 (0x000B)` 与 `Slave 2 (0x002C)`，且每 2 s 对未上电/慢响应从站触发超时退避重试；而上一版本连接后无后台轮询、仅贯入运行且未开采集时总线完全静默，即使开启采集也仅单读 `Slave 1`。高频 UART/Modbus 收发切换及帧中断会干扰开环步进一体机 MCU 的 `10~20 µs` 脉冲定时器，造成运行跳步。
  2. **校验位差异**：`penetrometer_PK_v1/penetration_motor_control/communication.py` 使用 `serial.PARITY_NONE`（旧版共享串口最终实际以 `8N1` 运行），而当前 `pen/serial_bus/manager.py` 与 `pen/penetration_motor_control/communication.py` 固定使用 `serial.PARITY_EVEN`（`8E1`）；若现场驱动器为 `8N1`，持续轮询会不断触发驱动器硬件帧错误中断。
  3. **重复写电流/细分与零帧间延时**：`pen/penetration_motor_control/controller.py` 每次启动运动均重复写 `0x001E/0x001F`（开环电流 `1200 mA`、细分 `10000`），且 4 帧写命令与后续 25 Hz 读轮询背靠背执行，易在起步/换向时导致驱动器相位或电流斩波复位跳步。
- 提出对应修复方案（按需低频单从站轮询 / 对齐校验位 `8N1`/`8E1` / 初始化单次配置电流细分并加帧间微延时），等待用户确认现场跳步特征与驱动器校验位后实施。

验证：本轮为纯只读源码与历史提交对比排查，未改动运行控制代码。

未完成事项：待用户确认现场跳步现象（全程规律顿挫 vs 起步瞬间跳步）及驱动器校验位（`8N1` vs `8E1`）后修改电机通信与轮询策略并实机复测。

## 2026-12-09：修复贯入电机全程跳步（校验位自适应 + 启动去重间隔 + 非采集零轮询）

用户需求：

> 1、运动全程跳步，无法运动
> 2、贯入电机没有切换过参数

处理结果：

- 更新 `pen/serial_bus/manager.py`（默认 `PARITY_NONE`）、`pen/penetration_motor_control/communication.py` 与 `pen/cut_motor_control/communication.py`：实现 `_apply_bus_format()` 与 `autodetect_parity()`，连接时自动探测锁定贯入（优先 `8N1→8E1`）和剪切（优先 `8E1→8N1`）真实校验位，解决固定 `8E1` 对旧 `8N1` 驱动器引发高频帧错误中断的问题。
- 优化 `pen/penetration_motor_control/controller.py`：`0x001E/0x001F` 开环电流/细分仅在首次或变化时写入并等待 `15 ms`，运动参数/锁轴/启动 3 帧间加 `6 ms` 保护间隔；急停 `stop_motor()` 维持零延时。
- 重构 `fusion_control/main.py`（`PenMotorWorker`）与 `pen/apps/penetrometer_control_v2/main.py`（`MotorWorker`）：移除连接后无条件 `25 Hz` 双从站连续轮询；默认与非采集运动期总线上 0 周期性轮询（运动结束单次刷新）；仅在开启对应采集时先经历 `250 ms` 加速静默保护窗后以 `10 Hz` 单从站隔离读取；保留用户对 `pen/sensor_2/communication.py` (`BAUDRATE = 19200`) 的本地设置。
- 在 `pen/tests/test_drivers_and_protection.py` 与 `fusion_control/tests/test_fusion_control.py` 新增校验位自适应、启动去重及非采集零轮询/采集单从站隔离测试，同步更新相关 README、`CODEX_HANDOFF.md` 与 `docs/conversations/2026-12-09.md`。

验证：全量离线回归通过——`pen/tests` 15 项通过（1.080 s）、`fusion_control/tests` 10 项通过（5.793 s）、`car/scripts/export-sdo-objects.py --check` 47 对象一致、根目录 `tests` 138 项通过（6.283 s）；尚未连接现场实机贯入电机运行验证。

未完成事项：请用户实机连接 `COM5` 测试贯入定距/持续升降并反馈效果，及按需执行 PyInstaller 打包。

## 2026-12-09：确认物理卡死并回调电机串口/轮询补丁，保持全部性能优化

用户需求：

> 刚刚是物理卡死，不是程序问题，回调，保持优化

处理结果：

- 回调上一轮针对跳步所做的电机通信与轮询补丁：
  - 将 `pen/serial_bus/manager.py`、`pen/penetration_motor_control/communication.py`、`pen/cut_motor_control/communication.py` 恢复为 `19200 / 8E1 (PARITY_EVEN)` + `RLock`（移除 `autodetect_parity()` 与 `5 ms` 切换等待）；
  - 将 `pen/penetration_motor_control/controller.py` 恢复为零 `sleep` 寄存器写入（移除 `15 ms`/`6 ms` 延时与参数去重）；
  - 将 `fusion_control/main.py`（`PenMotorWorker`）与 `pen/apps/penetrometer_control_v2/main.py`（`MotorWorker`）恢复为 `25 Hz`（`0.04 s`）实时编码器轮询 + `-100` 急停优先队列 + `2.0 s` 离线退避（移除非采集零轮询和 `250 ms` 静默窗）。
- 完整保持既有优化与新特性：保留传感器连接方式切换（`RS485 串口` ⇄ `USB-4716 采集卡`）、非阻塞清零队列、三路串口冲突拦截、历史串口识别、左方向盘右十字排布、驻车联锁及用户在 `pen/sensor_2/communication.py` 中的 `BAUDRATE = 19200` 修改，并同步回调单元测试与 README 说明，更新 `CODEX_HANDOFF.md` 与 `docs/conversations/2026-12-09.md`。

验证：全量离线回归通过——`pen/tests` 14 项通过（1.291 s）、`fusion_control/tests` 9 项通过（5.089 s）、`car/scripts/export-sdo-objects.py --check` 47 对象一致、根目录 `tests` 138 项通过（6.547 s）。

未完成事项：清理机械卡阻后实机复测贯入/剪切与传感器双模式联调，以及按需 PyInstaller 打包。


## 2026-12-09：RS485 传感器无读数排查（线松重接 COM8）与 19200 自适应/限幅加固

用户需求：

> 现在485传感器没有数了
> 似乎是线松了
> 接的COM8

处理结果：

- 只读扫描 `COM8`/`COM6`/`COM7` 后确认初始状态完全无字节响应，用户排查系物理线缆松动并重接至 `COM8`（`CH344 SERIAL-C`）；重接后只读探测锁定现场传感器真实参数为 `19200 8N1 / Slave 1 / 0x01C2`（4 字有符号 32 位大端 × `0.005`，单帧响应约 `40 ms`，10/10 连读成功）。
- 加固 `pen/sensor_2/communication.py` 与 `pen/sensor_2/controller.py`：保持默认 `BAUDRATE = 19200`，新增 `baudrate` 可选参数与 `autodetect_baudrate((19200, 115200, 57600, 9600))` 自动锁定功能；并将 `max_force_raw` / `max_torque_raw` 默认限幅放宽至 `2_000_000`，解决未清零时较大初始扭矩原始值（实测 `~65241` / `326 N·m`）触发 `ValueError` 阻塞显示的问题。
- 更新 `fusion_control/main.py`（`DaqSensorWorker`）、`pen/apps/penetrometer_control_v2/main.py`（`SensorWorker`）及两侧 `main_window.ui`：连接时执行多波特率探测，线缆松动暂无应答时在状态栏和日志明示提示并在重插后自动重连恢复；将模式按钮与状态栏文案对齐 `19200`，更新 `pen/tests/test_drivers_and_protection.py` 与相关 README、`CODEX_HANDOFF.md`、`docs/conversations/2026-12-09.md`。

验证：
- 离线回归全量通过：`pen/tests` 14 项通过（1.148 s）、`fusion_control/tests` 9 项通过（4.585 s）、`car/scripts/export-sdo-objects.py --check` 47 对象一致、根目录 `tests` 138 项通过（6.194 s）。
- 实机只读连读 `COM8` 5 次全部成功（`AUTODETECT: baud=19200, ok=True`，`F=0.815 N, T=325.630~326.235 N·m`）；尚未在 GUI 内实点击“F清零/T清零”与贯入/剪切联动试采。

未完成事项：在 `fusion_control` 界面连接 `COM8` 点击 `T清零` / `全清零` 消除传感器初始偏置，并开展贯入/剪切与传感器联合实机测试；按需执行 PyInstaller 打包。

## 2026-12-09：D455F v2 视觉融合单页界面规划（仅原型规划，未修改业务代码）

用户需求：

> C:\Users\www61\OneDrive\JLU\pycharm_code\d455f_v1\programs\v2\measurement
>
> 现在我要融合视觉，你先规划一下界面，给我看看，确定方案，最好一个页面显示

处理结果：

- 只读分析 `d455f_v1/programs/v2/measurement/live_rock_measurement_gui.py`、`d455f/v2/gui.py` 与 `docs/LIVE_ROCK_MEASUREMENT_V2_GUIDE.md`，完整提取视觉侧高频动作（开始/停止释放、近距模式、稀疏估计`≈`、框选/自动基准、`F8` 保存）、双 16:9 视频流、9 列石块尺寸表及低频参数（模型、置信度、IR 投射器、保存路径）。
- 遵循单页显示原则生成交互式布局原型 HTML 工件（`fusion_vision_ui_plan.html`），提供 **方案 A（三栏一屏指挥舱，推荐）** 与 **方案 B（双栏三层一屏演进版）** 对比切换、低频参数折叠抽屉、双画面/单大图切换及安全快捷键互斥方案（`Space/Esc` 固定全局急停，视觉保存改用 `F8`）。
- 本轮未修改 `fusion_control/`、`pen/`、`car/` 及 `d455f_v1/` 任何运行源码，并同步更新 `CODEX_HANDOFF.md` 与 `docs/conversations/2026-12-09.md`。

验证：纯只读源码调研与交互式 UI 原型规划，未改动工程程序代码，未重新运行硬件或单元测试。

未完成事项：等待用户审阅交互式界面原型并拍板布局方案（方案 A/B 及细节交互偏好）后，再实施 `fusion_control` 视觉融合编码与离线/实机回归测试。

## 2026-12-09：生成三套单页视觉融合方案 PySide6 示例界面图与内联对比组件（待用户选择，未改工程源码）

用户需求：

> 你先把每种方案的示例界面展示给我看，我来选择

处理结果：

- 在临时目录编写 `PySide6` 离屏渲染脚本 `render_ui_schemes.py`（复用项目暗色主题、`SteeringWheelWidget`、`Matplotlib` 曲线及模拟 D455F RGB/分割与石块尺寸表），在 `1920×1080` 下生成 3 张真实比例效果图并逐张读图核验通过：
  - 方案 A：`scheme_a_cockpit.png`（三栏一屏指挥舱）；
  - 方案 B：`scheme_b_twocol.png`（左控右显三层演进版）；
  - 方案 C：`scheme_c_groundstation.png`（上观下控地面站版）。
- 生成轮播图册工件 `vision_fusion_ui_examples.md` 与对话内联版式切换预览 `scheme_inline_preview.html`，供用户直接对比选择。
- 本轮未修改 `fusion_control/`、`pen/`、`car/` 及 `d455f_v1/` 任何源码，同步更新 `CODEX_HANDOFF.md` 与 `docs/conversations/2026-12-09.md`。

验证：3 张 `1920×1080` PySide6 PNG 渲染图全部输出并经视觉核验清晰无截断；未改动工程运行代码。

未完成事项：待用户从方案 A / B / C 中选定目标界面并确认快捷键（`Space/Esc` 急停、`F8` 存图）等细节后，实施 `fusion_control` 视觉融合编码与回归测试。

## 2026-12-09：完成方案 A 三栏单页融合总控开发（集成 D455F 上下 16:9 双视觉与 F8 联动快照）

用户需求：

> 1方案A
> 2可以
> 3视觉图片按照上下排列，当前按照16：9
> 4可以

处理结果：

- 新增 [vision_bridge.py](fusion_control/vision_bridge.py) 与 [vision_panel.py](fusion_control/vision_panel.py)：实现面向 `C:\Users\www61\OneDrive\JLU\pycharm_code\d455f_v1`（`d455f.v2`）的惰性桥接控制器、严格 `16:9` 视口画布（支持鼠标框选地面基准 ROI）、上下垂直排布双画面容器（可切换 `上下双画面 / 仅分割大图 / 仅RGB大图`）、默认折叠低频参数抽屉及 9 列石块实时测量表。
- 重构 [main_window.ui](fusion_control/main_window.ui)、[main_window.py](fusion_control/main_window.py)、[main.py](fusion_control/main.py) 与 [rover_fusion_control.spec](fusion_control/rover_fusion_control.spec) 为 **方案 A 三栏指挥舱**：
  - 顶部两行紧凑连接/安全通栏 ＋ 左栏驾驶/贯入/剪切 ＋ 中栏 D455F 视觉测控 ＋ 右栏实时物理量清零/力学曲线/四轮 SDO/诊断日志；
  - 严格实行快捷键安全隔离：`Space / Esc` 仅触发全局急停（不影响正在预览的相机），`F8` 与保存按钮专门负责提交同帧点云保存并同步采集 `collect_rover_context_snapshot()`，于 `samples/` 同级 `rover_snapshots/<sample>_rover_context.json` 输出车—探—视联动快照，同时将上下文随 `config` 写入原样本 `metadata.json` 且不破坏 `sha256.json` 校验。
- 在 [test_fusion_control.py](fusion_control/tests/test_fusion_control.py) 新增布局几何（三栏顺序 + 上下 16:9 比例）与虚拟视觉/F8 快照/Space 急停隔离测试，同步更新 `fusion_control/README.md`、`CODEX_HANDOFF.md` 与 `docs/conversations/2026-12-09.md`。

验证：
- 全量离线回归全部通过：`fusion_control/tests` 11 项通过（6.140 s）、`pen/tests` 14 项通过（1.304 s）、`car/scripts/export-sdo-objects.py --check` 47 对象一致、根目录 `tests` 138 项通过（6.347 s）。
- 在 `QT_QPA_PLATFORM=offscreen` 下实际启动 `FusionMainWindow` 抓取 `1920×1080` 渲染图完成视觉核验，各栏位与上下 16:9 画幅均无遮挡或溢出；尚未连接真实 D455F 相机与现场小车开展全系统实机联调。

未完成事项：连接 D455F 深度相机、底盘（`COM9`）、机构（`COM5`）及传感器（`COM8`）实测点击「开始识别」「框选基准」「F8 保存当前组」以及四路联动工作；按需执行 PyInstaller 打包。

## 2026-12-10：优化方案 A 融合总控界面排布（顶栏密集均分串口、收窄 D455F、加宽放大右栏四轮 SDO 表）

用户需求：

> 中间D455F界面太宽
> 右侧底盘四轮检测显示的表格太窄，看不清楚文字
> 最上一层的串口选项栏太窄，没有密集排布
> 整体界面排列方式优化

处理结果：

- 重排 [main_window.ui](fusion_control/main_window.ui) 与 [main_window.py](fusion_control/main_window.py)：
  - 顶栏合并为单行高密度总线栏（取消空白弹簧、加竖线分隔，三路串口下拉框以 `Ignored + 1:1:1` 均等拉伸至 `312~313 px` 宽，弹出列表最小 `340 px`）；
  - 中栏 `visionCenterHost` 限制在 `410~525 px`（`1920×1080` 实测 `497 px`），[vision_panel.py](fusion_control/vision_panel.py) 改紧凑双行工具栏与 `rock_table` 首末列内容自适应，使上下 `16:9` 画面横向满幅并完整显示“稀疏深度估算”等状态；
  - 右栏拓宽至 `1003 px`（`mainSplitter` `0:2:5`）；右上改 7 张带框实时物理量砖块 ＋ 清零键；`monitorStatusLabel` 并入底栏标签行，取消 `motorTable` 175 px 固定末列与 172 px 高度封顶，8 列均分（每列 `114~115 px`）配 `13 px` 粗体居中数值与状态着色；“24B帧 / 日志”页改为水平分栏；并将 [steering_wheel.py](fusion_control/steering_wheel.py) 与十字键符号统一为全平台支持字符。
- 在 [test_fusion_control.py](fusion_control/tests/test_fusion_control.py) 增加顶栏串口宽度、中右栏比例、`motor_table` 列宽与 `1280×760` 顶栏不溢出断言，更新 `fusion_control/README.md`、`CODEX_HANDOFF.md` 与 `docs/conversations/2026-12-10.md`。

验证：
- 全量离线回归通过：`fusion_control/tests` 11 项通过（5.980 s）、`pen/tests` 14 项通过（1.241 s）、`car/scripts/export-sdo-objects.py --check` 47 对象一致、根目录 `tests` 138 项通过（6.271 s）。
- 在 `QT_QPA_PLATFORM=offscreen` 下抓取 `1920×1080` 实际窗口效果图 `fusion_scheme_a_v2_polished.png` 并读图核验通过（`combos=(312, 313, 312)`、`left=400 / center=497 / right=1003`、`motor_cols=[115, 114×7, 72]`）。

未完成事项：请用户实机启动 `run_fusion_gui.cmd` 检验真实 `1080p` 显示屏观感，并开展底盘/机构/传感器/D455F 四路实机联调与按需 PyInstaller 打包。


## 2026-12-13：生成「D455F 右上双路 16:9 + 下方物理量监测」3 套排布方案效果图（待选型，未改源码）

用户需求：

> D455F显示在右上，物理量检测在D455F下面，他们上下排列，D455f的两个视频流左右排布，先给我排列图片看

处理结果：

- 编写离屏 PySide6 渲染脚本 `scratch/render_right_vision_layouts.py`（显式加载 `msyh.ttc`/`msyhbd.ttc` 与 `SteeringWheelWidget`、`Matplotlib` 曲线及模拟双路 `16:9` D455F 画面），保留上一轮已确认的单行均分顶栏（三路串口下拉等分宽度）与粗体居中 9 列四轮 SDO 表，按「右上 D455F（双路 `16:9` 左右排布）＋ 其正下方物理量监测（上下排列）」渲染生成 3 张 `1920×1080` 方案对比图与轮播文档：
  - 方案 1（`right_vision_layout_1.png`，推荐）：左控 + 右侧四层通栏（右上 D455F `[RGB 16:9 | 分割 16:9 | 石块表]`、下方物理量清零条、贯入/剪切/50 Hz 三图并排、底部宽四轮 SDO 表 + 日志）；
  - 方案 2（`right_vision_layout_2.png`）：左控 + 右上大画幅双路 `16:9` + 通栏石块表、下方物理量清零条、底部左曲线选项卡 + 右四轮 SDO 表/日志；
  - 方案 3（`right_vision_layout_3.png`）：三栏（左控 | 中贯入剪切曲线 + 四轮 SDO 表 | 右上 D455F 双路 `16:9` + 石块表 | 右下两排物理量清零 + 50 Hz 时域波形 + 日志）；
  - 工件图册：`right_vision_layout_options.md`。
- 本轮严格未改动 `fusion_control/`、`pen/`、`car/` 及 `d455f_v1/` 任何工程源码，同步更新 `CODEX_HANDOFF.md` 与 `docs/conversations/2026-12-13.md`。

验证：3 张 `1920×1080` PNG 渲染图全部生成并逐张视觉核验通过，中文与方向/档位符号无缺字方框、无重叠、无文字截断；未改动工程代码。

未完成事项：待用户从方案 1 / 2 / 3 中确认目标排布方案后，修改 `fusion_control/` 界面与单元测试并执行离线及实机回归验证。

## 2026-12-13（第 2 轮）：落地实施「方案 1」双栏全宽四层融合界面并完成全量回归与实渲核验

用户需求：

> 方案1

处理结果：

- 更新 `fusion_control/vision_panel.py`：工具栏收束为紧凑单行（`开始识别 / 近距 / 稀疏≈ / 框选基准 / 自动基准 / 左右双画面 / 参数 ▼ / 保存当前组 (F8)` ＋ 状态标签），主视区改为水平 `QSplitter` 并排放置左右排列的双严格 `16:9` 画布（左侧 RGB + ROI 框选，右侧同帧分割与三维尺寸）及右侧 9 列石块测量表，去掉原 `138 px` 高度上限使表格与双画面同高对齐。
- 重构 `fusion_control/main_window.ui` 与 `fusion_control/main_window.py`：保留已优化的单行等分串口顶栏与左侧操控面板（微调方向盘比例与档位按钮样式防止字形裁切），右侧改用垂直 `rightMainSplitter` 分三段形成四层工作区——右上 D455F → 正下方紧贴 `实时物理量监测与传感器清零`（7 项两行对比砖块卡 ＋ 暖琥珀 `F/T` 突显 ＋ 清零按键）→ 中部默认 `三图同屏`（`贯入` / `剪切` / `50 Hz 波形` 同屏免切换并保留视图/扩展页切换）→ 底部 `四轮 10 Hz SDO 表 + 运行日志` 水平并排（可切换 `24B 帧 / 扩展 SDO` 与一键收起）。
- 更新 `fusion_control/tests/test_fusion_control.py`（`test_layout1_top_right_side_by_side_16_by_9_vision_and_lower_monitor`）与 `fusion_control/README.md`，验证 `1920×1080` 与 `1280×760` 下位置约束、严格 `16:9` 比例、三图同屏切换、`motorTable` 列宽与不溢出断言，并更新 `CODEX_HANDOFF.md` 与 `docs/conversations/2026-12-13.md`。

验证：

- 全量离线回归通过：`fusion_control/tests` 11 项通过（6.223 s）、`pen/tests` 14 项通过（1.198 s）、`car/scripts/export-sdo-objects.py --check` 47 对象一致、根目录 `tests` 138 项通过（6.164 s）。
- 离屏启动真实 `FusionMainWindow` 分别抓取 `1920×1080`（`fusion_layout1_live.png`：`combos=(312,313,312)`、`vision=1488×348`、`rgb_vp=488.9×275.0(1.778)`、`seg_vp=488.9×275.0(1.778)`、`rock_tbl=463×279`、`motor_cols=[119×8, 74]`）与 `1280×760`（`combos=(99,99,99)`、`vision=848×208`、`240×135(1.778)`），经读图核验清晰居中无缺字方框与截断。尚未连接实车底盘/机构/传感器与 D455F 相机做硬件现场联调。

未完成事项：连接真实 `COM9`/`COM5`/`COM8` 及 D455F 相机执行现场联调，并按需执行 PyInstaller 打包。

## 2026-12-13（第 3 轮）：默认切换为「贯入+剪切」双曲线，并修复字号/表头/按钮/50 Hz Y 轴裁切与重叠

用户需求：

> 默认显示贯入剪切图片
> 检车字体大小，显示齐全
> （附图展示了 50 Hz 物理量时域波形子图 Y 轴刻度和标签偏挤、以及右上 `visionRockTable` 表头 `长(mm)`/`宽(mm)`/`高(mm)`/`面积cm²` 左右贴边裁切）

处理结果：

- 更新 `fusion_control/vision_panel.py`：将 `visionRockTable` 单位列改用双行居中表头（`长\n(mm)`、`宽\n(mm)`、`高\n(mm)`、`面积\n(cm²)`），设置表头固定高 `34 px`、`minimumSectionSize(24)`、表格最小宽 `330 px`（`body_splitter` `9:5`），消除表头字符贴边裁切。
- 更新 `fusion_control/main_window.ui` 与 `fusion_control/main_window.py`：
  - 将 `plotTabBar` 默认选中项改为 `贯入+剪切`（`set_plot_view_mode("coop")`），`50 Hz 波形` 与 `三图同屏` 保持一键切换；
  - 将 3 张 Matplotlib `Figure` 改为 `layout="constrained"` + `get_layout_engine().set(...)` 动态留白，50 Hz 上下子图采用紧凑双行轴标签（`力 F\n(N)` / `扭矩 T\n(N·m)`）与 `MaxNLocator(nbins=3)` 限制，消除空曲线 `-0.05..0.05` 时上下子图标签/刻度重叠；
  - 优化 `visionRockTable` / 表头与状态标签字号至 `11 px`；放宽 `485`/`4716` 按钮至 `46/54 px`，并将顶栏功能按钮改为 `setMinimumWidth + Minimum` 弹性宽（`全局急停(Space)` ≥ `118 px`），确保 `1920×1080`、`1680×960` 与 `1536×864`（125% 缩放）全文字齐全。
- 在 `fusion_control/tests/test_fusion_control.py` 更新默认 `"coop"` 断言及 `QFontMetrics` 表头/顶栏按钮零裁切程序化检查，同步更新 `fusion_control/README.md`、`CODEX_HANDOFF.md` 与 `docs/conversations/2026-12-13.md`。

验证：

- 全量离线回归通过：`fusion_control/tests` 11 项通过（5.648 s）、`pen/tests` 14 项通过（1.093 s）、`car/scripts/export-sdo-objects.py --check` 47 对象一致、根目录 `tests` 138 项通过（6.247 s）。
- 实窗口离屏渲染并核验 `1920×1080`、`1680×960`、`1536×864`（均报 `visionRockTable: HEADERS OK`、`motorTable: HEADERS OK`、`topButtons: BUTTONS OK`）及 `50 Hz 波形` 空刻度视图，字形齐全无重叠裁切。未连实机开展现场联调。

未完成事项：连接实机设备（底盘/机构/传感器/D455F）现场联调及按需打包。

## 2026-12-14：编写 `fusion_control/main.py` 与车—探—视融合总控技术文档与全路径索引

用户需求：

> 给我当前文件的md，以及其他链接，我要用其他agent读取当前功能，并给我文档路径

处理结果：

- 新增 `docs/guides/FUSION_CONTROL_AGENT_GUIDE.md`：完整记录 `fusion_control/main.py` 并发架构（`ChassisSerialWorker`、`PenMotorWorker`、`DaqSensorWorker`、`OverloadProtection`、`AppController`、`VisionBridgeController`）、启动路径隔离、`PenMotorWorker` 指令表、方案 1 四层 UI（默认 `贯入+剪切` 双曲线）及 5 大分类关联文件相对链接与绝对路径。
- 在 `docs/README.md` 与 `fusion_control/README.md` 补充入口链接；更新 `CODEX_HANDOFF.md` 与 `docs/conversations/2026-12-14.md`。

验证：运行 Python 路径检查脚本校验 `docs/guides/FUSION_CONTROL_AGENT_GUIDE.md`、`docs/README.md` 与 `fusion_control/README.md` 中所有相对 Markdown 链接与绝对 Windows 路径均存在（`0` 断链）。本轮未修改运行代码，沿用上一轮全量回归基线。

未完成事项：按需将 `docs/guides/FUSION_CONTROL_AGENT_GUIDE.md` 交由其他 Agent 查阅或继续开展现场四路实机联调。

## 2026-12-15：在主界面集成 D455F 实时 IMU 数据（加速度 / 角速度 / 倾角）

用户需求：

> 在主界面加上d455f的imu数据

处理结果：

- 实机核验 `RealSense D455F`（`SN:419222300927`）`Motion Module`（`accel 100/200/400Hz`、`gyro 200/400Hz`）并确认其可在独立于或并发于 `RGB Camera + Stereo Module`（`1280×720`）的状态下同时稳定出流。
- 新增 `fusion_control/d455f_imu.py`：实现 `RealSenseMotionBackend`、`D455fImuWorker(QThread)` 与光学坐标系（`+X右/+Y下/+Z前`）倾角解算函数 `compute_d455f_attitude_deg()`（重力 EMA 平滑 + `~20 Hz` 推送 + 断线告警 + `backend_factory` 可测注入）。
- 更新 `fusion_control/main_window.ui`、`fusion_control/main_window.py`、`fusion_control/main.py` 与 `fusion_control/rover_fusion_control.spec`：在 `monitorGroup` 第 2 行新增 `imuBarLayout`（状态灯、`连IMU/断IMU` 按钮及三张实时遥测砖块：`D455F 加速度 (m/s²)`、`D455F 角速度 (rad/s)`、`D455F 倾角 (Pitch / Roll)`），接入真实识别自动伴随启动、`F8` `d455f_imu` 上下文快照及窗口安全关机等待；同步在 `fusion_control/tests/test_fusion_control.py` 新增 `test_d455f_imu_worker_readouts_f8_snapshot_and_shutdown`，更新 `fusion_control/README.md`、`docs/guides/FUSION_CONTROL_AGENT_GUIDE.md`、`CODEX_HANDOFF.md` 与 `docs/conversations/2026-12-15.md`。

验证：

- 离线全量回归通过：`fusion_control/tests` 12 项通过（5.784 s）、`pen/tests` 14 项通过（1.176 s）、`car/scripts/export-sdo-objects.py --check` 47 对象 PASS、根目录 `tests` 138 项通过（6.378 s）。
- 实机 D455F IMU 验证通过：`RealSense D455F SN:419222300927 IMU (100/200Hz)` 无报错接收 `imu_ready` 并干净断开；`1920×1080` 与 `1536×864` 离屏窗口实渲读图确认 IMU 新行与现有曲线、表头无任何重叠或裁切（`HEADERS OK / BUTTONS OK`）。

未完成事项：尚未在真实 GUI 窗口同时接入底盘/机构/传感器与 D455F 跑完整车联动与 PyInstaller 打包。

## 2026-12-17：D455F 显示界面改为仅显示右侧同帧分割与三维尺寸大图，并扩大视觉高度

用户需求：

> D455f显示界面只显示右侧分割与尺寸，并将高度扩大

处理结果：

- 更新 `fusion_control/vision_panel.py`：默认视图设为 `VIEW_MODE_SEG_ONLY`，标题更新为 `D455F v2 · 同帧石块分割与三维尺寸测量 (16:9 大视图)`，隐藏左侧原始 `rgb_view` 与工具栏 `view_mode_btn`（仍保留 `rgb_view` 实例兼容外部调用），直接在 `result_view` 启用 `allow_roi=True`、`selected.connect(self._on_roi_selected)` 与 `setMinimumSize(280, 158)`，使 `框选基准` / `自动基准` 与待机停流态直接作用于分割画面，并将 `body_splitter` 调为 `10:8`（`[790, 670]`）。
- 更新 `fusion_control/main_window.ui`、`fusion_control/main_window.py`、`fusion_control/main.py` 与 `fusion_control/rover_fusion_control.ini`：将 `rightMainSplitter` 纵向占比设为 `(44, 37, 19)` / `[445, 365, 185]`，`visionTopHost` 最小高 `220 px`、`curvesPanelFrame` 最小高 `170 px`、`motorTable` 行高 `25 px`（最小高 `126 px`），在 `_load_settings()` 中强制调用 `set_view_mode("seg")` 防止旧配置回退双画面；同步更新基准框选提示语为引导用户在分割测量画面框选。
- 更新 `fusion_control/tests/test_fusion_control.py`（`test_layout1_top_right_enlarged_seg_vision_and_lower_monitor`）及 `fusion_control/README.md`、`docs/guides/FUSION_CONTROL_AGENT_GUIDE.md`、`docs/README.md`、`CODEX_HANDOFF.md` 与 `docs/conversations/2026-12-17.md`。

验证：

- 离线全量回归通过：`fusion_control/tests` 12 项通过（6.244 s）、`pen/tests` 14 项通过（1.176 s）、`car/scripts/export-sdo-objects.py --check` 47 对象 PASS、根目录 `tests` 138 项通过（6.244 s）。
- 多分辨率离屏实渲与人工读图核验通过（全分辨率 `HEADERS OK / BUTTONS OK`，无裁切或溢出）：`1920×1080` 下 `vision=1488×429`、`seg_vp=632.9×356.0 (1.778)`、`rock_tbl=675×360`；`1680×960` 下 `vision=1248×363`、`seg_vp=515.6×290.0 (1.778)`、`rock_tbl=564×294`；`1536×864` 下 `vision=1104×290`、`seg_vp=385.8×217.0 (1.778)`、`rock_tbl=498×221`；`1280×760` 零溢出。

未完成事项：待连接实机底盘（`COM9`）、机构（`COM5`）、传感器（`COM8`）与 D455F 现场联调及按需打包。

## 2026-12-17（第 2 轮）：新建 `hand_eye_calibration/` 眼在手上（装法 A）三阶段标定与悬停试扎套件

用户需求：

> 单独创建子文件夹，我要进行手眼标定，眼在手上
> 1. 采集与角点三维采样脚本撰写关键词任务目标：编写 Python RGB-D ChArUco 静态多帧降噪采样工具……
> 2. 装法 A 外参离线解算与残差诊断脚本撰写关键词任务目标：编写移动底盘固定斜视 3D 相机外参 T_C2V 离线标定与误差诊断脚本……（禁止调用 cv2.calibrateHandEye）
> 3. 在线对位、安全互锁与悬停试验脚本撰写关键词任务目标：编写“随车视觉追踪 + 盲区里程计锁存 + RS-485 单 Z 轴悬停试扎”闭环试验程序……

处理结果：

- 新建独立子文件夹 `hand_eye_calibration/`（UTF-8 编码、全流程 `mm`、不修改既有 `car/`、`pen/`、`fusion_control/` 与旧 `Desktop\Hao`）：
  - `config.py` / `generate_charuco_board.py` / `README.md`：定义 ChArUco 标定板、多帧采样、标定与悬停试验配置，并提供 `300 DPI` 1:1 标定板（含 `ID=0` 外侧标注与 `100 mm` 校尺）与现场 SOP 说明；
  - `geometry_utils.py` & `hardware_interfaces.py`：兼容 OpenCV 4.x/5.0.0 `CharucoDetector` 输出形态与 `drawDetectedCornersCharuco` 重塑、实现 `cv2.cornerSubPix` 细化、`5×5` ROI 中值深度及 `150~2000 mm` 无效深度过滤、SO(3)/SE(3) 校验及射线-地面（`Z_V=0`）求交；复用 `chassis_control.py` 与 `pen/penetration_motor_control` + `pen/serial_bus`，构建失效闭锁 `HardwareUpperLimitInterlock` / `SafeChassisGate` 及离线合成相机/底盘/Z 轴仿真替身；
  - `collect_charuco_samples.py`：实现对齐 RGB-D 静态连拍 10 帧剔除时间跳变取三维坐标均值，每次按键触发成对输出 `stop_XXX.json` 与 `stop_XXX.npz`（`stop_idx`、`reverse_odom_mm`、`charuco_ids`、`pts_cam_mm (N, 3)`）；
  - `solve_extrinsics_mount_a.py`：严格不调用 `cv2.calibrateHandEye`，实现多站联合 SVD 地面法向 `+Z_V` 拟合、跨站同名角点倒车位移地面投影提取 `+X_V`、右手系 SO(3) 行列式检验、光学校准里程计尺度回归与 `ID=0` 点扎原点平移解算，输出 `extrinsics_T_C2V.json`、`calibration_diagnostics.json`、`residuals_per_corner.csv` 及各站 3D 重投影残差分布表与全局最大离群点编号；
  - `online_align_hover_test.py`：实现 `AlignHoverRunner` 闭环状态机——恒定外参 `T_C2V` + 射线-地面交点、`Z-Height Anomaly Guard` 异物高度偏差拦截、`Odom Anchor Latching` 盲区锁存跟进（支持非异常短时视觉丢帧的锚点过渡）、`SafeChassisGate` 硬件上限位互锁、`Vision Freeze Before Plunge` 与两段式悬停下扎（快进至离地 `10 mm` → 工进低速至 `s_ground - 2.0 mm` 悬停待测 → 回顶确认上限位）。
- 同步更新 `README.md`、`docs/README.md`、`CODEX_HANDOFF.md` 与 `docs/conversations/2026-12-17.md`。

验证：

- 离线单测与端到端仿真验证：`hand_eye_calibration/tests` **11 项通过**（`test_hand_eye_calibration.py`，涵盖 10 帧采样与边界过滤、AST 禁用 `calibrateHandEye` 断言、零噪声/含噪/盲区 `T_C2V` 与里程计尺度恢复、离群点检出、异常高度防护、硬件上限位失效闭锁互锁、扎前视觉冻结、两段式 `s_ground - 2.0 mm` 悬停与完整 `--mock` CLI 冒烟流水线）；现有工程离线回归均同步验证通过（`tests` 138 项、`pen/tests` 14 项、`fusion_control/tests` 12 项（`QT_QPA_PLATFORM=offscreen`）、`export-sdo-objects.py --check` 47 对象一致）。

未完成事项：尚未接入真实 D455F 相机、底盘（`COM9`）与贯入 RS-485（`COM5`）开展实车采样标定、上限位 DI 寄存器联调及 `s_ground - 2.0 mm` 实机塞尺悬停测量。

## 2026-12-17（第 3 轮）：设计并渲染「左下方日志 + D455F 居中三段 + 右侧贯剪/50Hz/三图 + 底部 SDO」1920×1080 界面效果图

用户需求：

> 1、运行日志与安全提示放在左侧下面
> 2、D455f居中显示，实时物理量放在上面，视频流放在中间，识别结果放在下面
> 3、界面右侧放贯剪，50hz，三图同屏，贯入剪切图上下排列
> 4、底盘sdo仍然放在最下面
> 先设计界面，给我看效果图

处理结果：

- 纯 UI 预览设计阶段（未改动 `fusion_control/`、`pen/`、`car/`、`hand_eye_calibration/` 或 `tests/` 任何生产源码），在 Artifact `scratch/render_centered_vision_layouts.py` 使用真实 `PySide6`、`SteeringWheelWidget` 与 `Matplotlib (layout="constrained")` 生成 3 张高保真效果图并整理对比报告 `centered_vision_layout_options.md`：
  - **方案 A（推荐）**（`centered_layout_option_a.png`，`1920×1080`）：左栏 `418 px` 通高（`操控面板 418×759 px`、`fit=True` 无滚动 ＋ 下方 `运行日志与安全提示 418×263 px`），中右协同区上层 `[中栏 846 px（实时物理量+D455F IMU 2行 846×112 → 16:9 分割流 846×531 / seg_vp 805.3×453.0 → 9列结果表 846×178） | 右栏 636×831（贯入/剪切上下排列，支持切换 50 Hz / 三图同屏）]`，下层跨越中右 `底盘四轮 SDO`（`1486×161 px`）；
  - **方案 B（全宽底盘通栏）**（`centered_layout_option_b.png`，`1920×1080`）：底层 `底盘四轮 SDO` 横跨全宽 `1908×159 px`，左栏为适应总高度将操控区放入 `QScrollArea` 轻微滚动，下方日志高 `168 px`；
  - **右侧曲线切换态对比**（`centered_layout_right_modes.png`，`1300×840`）：并排展示右侧切换为 `三图同屏`（上中下三图纵向排列）与 `50 Hz 波形`（双子图）。

验证：运行离屏脚本审计所有表头与按键均返回 `HEADERS OK` / `BUTTONS OK`，且通过读图工具完成 3 张 PNG 的逐像素核验，确认 `地面基准 ROI (RMS 1.2mm)`、`180.0 °`、方向盘及各坐标轴均无重叠或裁切。

未完成事项：等待用户选定方案 A 或方案 B（或微调比例）后，再正式修改 `fusion_control/main_window.ui`、`fusion_control/main_window.py`、`fusion_control/vision_panel.py` 与 `fusion_control/tests/` 并跑全量回归。

## 2026-12-18：正式落地「方案 A」三栏融合总控界面（左下方日志 + D455F 居中三段 + 右侧贯剪/50Hz/三图 + 底部 SDO）

用户需求：

> 使用方案A

处理结果：

- 更新 `fusion_control/vision_panel.py`：`VisionMeasurementPanel` 改为 `QWidget` 外壳并重构为纵向 `visionBodySplitter`（`74:26` / `[520, 178]`），上箱 `visionGroup` 承接单行高频工具栏 + 折叠 `params_drawer` + 单路严格 `16:9` 同帧分割画布（`result_view`，直接支持 `allow_roi=True`，隐藏 `rgb_view` 与 `view_mode_btn`），下箱 `rockResultGroup` 承接 9 列石块测量表（`visionRockTable`，`24 px` 行高）。
- 更新 `fusion_control/main_window.ui` 与 `fusion_control/main_window.py`：
  - 新增 `leftColumnSplitter`（纵向 `74:26`、`404~445 px`）将 `controlScrollArea` 放上、将 `logGroup`（`运行日志与安全提示`）从底部迁至左侧下方；
  - 在 `rightMainSplitter`（`81:19`）上半部新增水平 `upperWorkSplitter`（`57:43`），左半 `centerVisionPanel` 按「双行 `monitorGroup`（第 1 行 7 遥测砖块、第 2 行 IMU + `F/T/全部清零`） → `visionGroup`（16:9 分割流） → `rockResultGroup`（识别结果表）」居中三段排布，右半 `curvesPanelFrame` 将 `curvePairSplitter` 改为纵向排列（默认上下 `贯入+剪切`，支持切换 `50 Hz 波形` 与 `三图同屏` `[240, 240, 310]`），并修复 `sampleStatsLabel` 统计文本右对齐防裁切及 `imuAccelNameLabel..imuAttitudeVal` 紧凑防溢出；
  - 下半部 `bottomPanelFrame` 将 `bottomSdoPageBtn` 更名为 `四轮 10 Hz SDO` 并跨越中+右工作区全宽显示 9 列 `motorTable`（保留 `24B 帧 / 扩展 SDO` 与 `收起底盘区`）。
- 更新 `fusion_control/tests/test_fusion_control.py` 中的 `test_option_a_centered_vision_left_log_right_vertical_curves_and_bottom_sdo` 断言，以及 `fusion_control/README.md`、`docs/guides/FUSION_CONTROL_AGENT_GUIDE.md`、`docs/README.md`、`CODEX_HANDOFF.md` 与 `docs/conversations/2026-12-18.md`。

验证：

- 实渲多分辨率截图（`verify_layout1_live.py` 经逐图读图核验，全分辨率 `HEADERS OK / BUTTONS OK`）：
  - `1920×1080`：`log=418×256`、`mon=844×98`、`vision=844×506`（`seg_vp=773.3×435.0 (1.778)`）、`rock=844×173`、`curves=634×785`、`sdo=1482×179`；
  - `1680×960`：`log=418×225`、`vision=707×416`（`seg_vp=613.3×345.0`）、`curves=531×665`、`sdo=1242×179`；
  - `1536×864`：`log=418×200`、`vision=625×325`（`seg_vp=451.6×254.0`）、`curves=469×569`、`sdo=1098×179`；
  - `1280×760`：顶栏与右侧工作区均无溢出。
- 全量离线回归通过：`fusion_control/tests` 12 项、`pen/tests` 14 项、`hand_eye_calibration/tests` 11 项、`car/scripts/export-sdo-objects.py --check` 47 对象 PASS、根目录 `tests` 138 项；更新文档路径校验 0 断链。

未完成事项：待连接实机 D455F（视觉+IMU）、底盘（`COM9`）、机构（`COM5`）与传感器（`COM8`）通过 `run_fusion_gui.cmd` 进行整机联调及按需打包 exe。

## 2026-12-18：按方案 A 正式落地融合总控新版界面（左下日志 + D455F 居中三段 + 右侧贯剪/50Hz/三图上下 + 底部 SDO）

用户需求：

> 使用方案A

处理结果：

- 更新 `fusion_control/vision_panel.py`：`VisionMeasurementPanel` 转为 `QWidget` + 垂直 `visionBodySplitter`（`74:26`），上方 `visionGroup`（单行紧凑工具栏 + 折叠参数抽屉 + 单路 `16:9` 分割大图 `result_view`，直接开启 `allow_roi=True`；隐藏原始 `rgb_view` 与 `view_mode_btn`），下方 `rockResultGroup` 独立容纳 9 列石块尺寸表 `visionRockTable`（`34 px` 双行居中表头）。
- 更新 `fusion_control/main_window.ui` 与 `fusion_control/main_window.py`：
  - 左栏改用垂直 `leftColumnSplitter`（`404~445 px`，`74:26`）：上置 `controlScrollArea`（底盘/贯入/剪切控制），下置 `logGroup`（`运行日志与安全提示`）；
  - 右侧工作区用 `rightMainSplitter`（`81:19`）与上层水平 `upperWorkSplitter`（`57:43`）拆分为中栏 `centerVisionPanel`（上 `monitorGroup` 2 行 7 遥测 + 3 联 D455F IMU + `F/T/全部清零` → 中 `visionGroup` 16:9 分割流 → 下 `rockResultGroup` 9 列尺寸表）与右栏 `curvesPanelFrame`（顶部 `[贯入+剪切]` / `[50 Hz 波形]` / `[三图同屏]` 按钮固定紧凑防止挤压 `sampleStatsLabel`；`curvePairSplitter` 改为 `Vertical` 实现上下排列与纵向三图同屏）；
  - 底层 `bottomPanelFrame`（`四轮 10 Hz SDO` / `24B 帧 / 扩展 SDO`）跨越中+右宽放置 `sdoMonitorGroup` 并保留一键 `收起底盘区`。
- 更新 `fusion_control/tests/test_fusion_control.py`（`test_option_a_centered_vision_left_log_right_vertical_curves_and_bottom_sdo`）、`fusion_control/README.md`、`docs/guides/FUSION_CONTROL_AGENT_GUIDE.md`、`docs/README.md`、`CODEX_HANDOFF.md` 与 `docs/conversations/2026-12-18.md`。

验证：

- `verify_layout1_live.py` 多分辨率实渲与 `read_file` 人工读图核验通过（全分辨率 `HEADERS OK / BUTTONS OK`，无裁切溢出）：
  - `1920×1080`：`log=418×256`、`mon=844×98`、`vision=844×506`（`seg_vp=773.3×435.0`，`1.778` 16:9）、`rock=844×173`、`curves=634×785`、`sdo=1482×179`；
  - `1680×960`：`log=418×225`、`vision=707×416`（`seg_vp=613.3×345.0`）、`rock=707×143`、`curves=531×665`、`sdo=1242×179`；
  - `1536×864`：`log=418×200`、`vision=625×325`（`seg_vp=451.6×254.0`）、`rock=625×138`、`curves=469×569`、`sdo=1098×179`；
  - `1280×760`：零溢出；`fusion_option_a_all_curves.png` 与 `fusion_option_a_sensor_wave.png` 实渲确认 `三图同屏` 与 `50 Hz 波形` 坐标轴清晰无重叠。
- 离线回归全面验证通过（详细耗时见本轮测试执行记录：`fusion_control/tests` 12 项、`pen/tests` 14 项、`hand_eye_calibration/tests` 11 项、`export-sdo-objects.py --check` 47 对象、根目录 `tests` 138 项，以及 5 份更新文档 0 断链校验）。

未完成事项：待连接实机 D455F、底盘（`COM9`）、机构（`COM5`）与传感器（`COM8`）现场完整联调，并按需重新打包 exe。

## 2026-12-18：贯入电机高速卡顿反转与 >2 mm/s 跳步优化及可调“驱动调优”抽屉上线

用户需求：

> 贯入电机有时候会方向对换
> 贯入速度超过2mm/s容易电机卡死跳步
> （问答澄清确认：方向对换出现在速度偏高或启动卡顿抖动之后突然反向转；需保留超 2 mm/s 高速测试能力并开放电流/加减速/细分高级参数供现场调优；暂维持默认开环电流 1200 mA 与细分 10000 不变）

处理结果：

- 加固 `pen/penetration_motor_control/controller.py`：保留 `DEFAULT_CURRENT_MA=1200` / `DEFAULT_SUBDIVISION=10000`，调整默认起停斜坡为 `start_speed=30`、`acc_time=200`、`dec_time=200`、`reverse_settle_s=0.25`、`frame_gap_s=0.005`；新增 `configure_drive()` / `get_drive_config()` 与细分联动脉冲换算/脉冲频率计算；实现 `0x001E/0x001F` 去重下发、换向或切换位置/速度模式前先发 `0x0038=0` 停稳等待、低速 `start_speed <= |max_speed|` 钳位、正参数校验，并严格保持 `stop_motor()` 零延时。
- 更新 `fusion_control/main.py` 与 `pen/apps/penetrometer_control_v2/main.py`：后台线程支持启动传入 `pen_drive_config` 与队列指令 `pen_set_drive_config`，在贯入启动后自动插入动态加速静默保护窗避开起步敏感期（`pen_stop` / `emergency_all` 立即清零），并在融合端 `_send_pen_motion()` 对 `> 2.0 mm/s` 指令记入实时参数日志。
- 更新 `fusion_control/main_window.{ui,py}` 与 `pen/apps/penetrometer_control_v2/main_window.{ui,py}`：保持 `penSpeedSpin` 调速范围 `0.01~10.00 mm/s`（步进 `0.25`），新增默认折叠的 **驱动调优 ▼ / ▲** 抽屉（支持调优 `电流(mA)`、`细分`、`起速(rpm)`、`停稳(ms)`、`加速时间`、`减速时间` 与 `恢复默认`，持久化至 `.ini`）以及右侧实时 `rpm·kHz·mA`（超 `2.0 mm/s` 或 `100 kHz` 高亮 `[高速]`）。
- 在 `pen/tests/` 与 `fusion_control/tests/` 新增对应驱动逻辑、工作线程与 UI 抽屉回归测试，并同步更新 `pen/README.md`、`pen/apps/penetrometer_control_v2/README.md`、`fusion_control/README.md`、`CODEX_HANDOFF.md` 与 `docs/conversations/2026-12-18.md`。

验证：

- 全量离线回归通过：`pen/tests` **17 项通过（1.640 s）**、`fusion_control/tests` **13 项通过（7.316 s）**、`hand_eye_calibration/tests` **11 项通过（8.475 s）**、`car/scripts/export-sdo-objects.py --check` **47 对象 PASS**、根目录 `tests` **138 项通过（6.256 s）**。
- `QT_QPA_PLATFORM=offscreen` 下完成 `FusionMainWindow`（`1920×1080`）及暗/明双主题 `penGroup` 抽屉展开特写实渲与人工读图核验，字符与布局无裁切、无缺字方框、无水平溢出；**当前仅连接蓝牙虚拟串口 `COM3/COM4`，无真实贯入电机接入，未在实机上通电试动**。

未完成事项：待现场接入实体贯入机构（`COM5`）验证默认保守斜坡防反转表现，并在实验室使用折叠抽屉逐步降细分/拉长加速实测 > `2.0 mm/s` 工况与核查相线/供电。

## 2026-12-18（续）：`COM5` 实机在线调试、`1500 mA / 5000 细分` 优化定型与生产冒烟验证

用户需求：

> 2mm/s还是卡死
> 现在1mm/s也启动不顺畅，你在线调试，上下位移可以运动20mm

处理结果：

- 在严格 `±15 mm`（实际往返 `±2~±6 mm`）安全围栏下编写独立诊断脚本并连接实机 `COM5`（`19200 8E1`，Slave 1 贯入 + Slave 2 剪切）依次执行 `probe`、`Phase 1`、`Phase 2`、`Phase 3` 与 `verify_bugs (V1~V4)` 在线实验（期间查明一次机构支路完全断电并在重新上电后恢复通信）：
  - **实测参数物理规律与 `1 mm/s` 顿挫根因**：`0x0030` 为起速（`rpm`）、`0x0031/0x0032` 为线性加减速时间（`ms`）。旧默认 `30 / 200 / 200` 令电机在低速共振区间滞留 `~160–200 ms`，且起步相电流峰（`max|r0E|=1236, maxMag=1520`）显著高于 `100 / 50 / 50`（`max|r0E|=906, maxMag=1109`）；同时 `0x0039=1` 使能会引起约 `214 ms` 相电流软启动斜坡；`0x000A` 在运行中恒为 `0`，`0x000B/0x000C` 为开环内部步数计数器（`0x000D/0x000E` 为相电流采样而非母线电压/编码器）。
  - **实测方向反转与切换失控根因（`Phase 2` & `V3`）**：位置模式 `0x0037=2` 单发时由 `0x0034..0x0035` 目标符号定方向；但速度模式 `0x0037=1` 下写入 `0x0038=2` **无法停机**（`0x0037` 保持 `1`），仅 `0x0038=0` 能使电机在 ~`90 ms` 内停稳并将 `0x0037` 清零（停稳后 `0x0038` 自动读回 `2`）。若在 `0x0037=1` 未停稳时切入 `0x0037=2`，驱动器将忽略目标限位并立刻按新 `0x0033` 方向失控高速连转（`2f` 触发 `4.54 mm` 单次安全限位急停）；改用 `0x0038=0` + 实时轮询 `0x0037==0` 后，`-600 rpm -> +600 rpm -> 定距 -2.0 mm` 切换 `100%` 精确无反相漂移。
  - **实测在线降细分与电流（`Phase 3` & `V4`）**：`0x001F` 在线写入 `5000 / 4000 / 1600` 即刻生效免重启；`0x001E` 由 `1200` 提至 `1500 mA` 可提升相电流均值约 `36%`，`T` 始终稳定 `31 °C`。
- 更新生产源码与界面默认配置：
  - 修改 `pen/penetration_motor_control/controller.py`：默认改用 `1500 mA / 5000 细分（25000 脉冲/mm）/ 100 rpm / 100 ms / 100 ms / 0.08 s`；增加 `sync_from_hardware()`、`_ensure_enabled()` 去重、`stop_motor(2->0)` 保护、`_ensure_ready_for_motion()` 实时读取并等待 `0x0037==0`、以及 `servo_mode=2` 方向符号一致性修正。
  - 修改 `fusion_control/main.py` 与 `pen/apps/penetrometer_control_v2/main.py` 连接时调用 `sync_from_hardware()`；同步更新 `fusion_control/main_window.{ui,py}`、`pen/apps/penetrometer_control_v2/main_window.{ui,py}` 与 `fusion_control/rover_fusion_control.ini`，实现 `pen_drive/profile_version=2` 仅对旧 v1 默认档自动迁移，保留用户自定义配置。
  - 更新 `pen/tests/test_drivers_and_protection.py`、`pen/tests/test_ui_compact_and_ext.py`、`fusion_control/tests/test_fusion_control.py` 及对应 README 文档。

验证（实机与离线分别记录）：

- **`COM5` 真实硬件生产代码冒烟测试（`±4 mm` 安全围栏，2026-12-18）**：调用真实 `SharedSerialBus` + `PenetrationMotorController`，完成 `sync_from_hardware()` 后连续执行 `1.0 / 2.0 / 2.5 / 3.0 mm/s` 往返 `±4 mm` 与“持续上行 `0.8 s` → 持续下行 `0.8 s` → 定距上行 `2.0 mm` → 编码器回零”压力测试，终态 `pulses=0, r37=0, hw_1E_1F=[1500, 5000], T=31 °C`（空载/台架验证，不含真实插土载荷实测）。
- **全量离线软件与 GUI 回归**：`pen/tests` **18 项 OK（2.111 s）**、`fusion_control/tests` **13 项 OK（7.598 s）**、`hand_eye_calibration/tests` **11 项 OK（8.514 s）**、`car/scripts/export-sdo-objects.py --check` **47 对象 PASS**、根目录 `tests` **138 项 OK（6.346 s）**。

未完成事项：待实际插土重负荷工况下核验 `2.5~3.0 mm/s` 是否需要通过“驱动调优”抽屉进一步调整电流至 `1600~1800 mA` 或降至 `4000` 细分，并衔接整机视觉与底盘现场试验。

## 2026-12-18（续2）：只读复核 `COM5` 确诊贯入电机（IRS42）B 相缺相硬件故障

用户需求：

> 还是出现反向运动的问题

处理结果：

- 仅开展只读现场排查与历史采样统计（**未驱动电机、未修改任何 Python/UI/C 生产代码**），结合深圳市格睿物联（GRMOT）**IRS42 一体式 485 总线型开环步进驱动器**官方手册核定：
  - 现场驱动器为 IRS42（`0x0000=14100, 0x0001=101`），其中 `0x000D` 为当前实际有效电流 RMS（mA）、`0x000E` 为当前 A 相电流实时示数（s16 mA）、`0x000F` 为当前 B 相电流实时示数（s16 mA），`0x000B/0x000C` 为开环内部步数计数器（无外部编码器转向与失步闭环检测）。
  - 对改代码前基线（`19:49:20`：`r0D=256, r0E=-361, r0F=-4`）、上电使能基线（`21:21:59` `probe_log.json` 静止 `193/+273/0`；`21:22:12` `baseline_pos.json` `198/+281/0`）、`probe + phase1 + phase3` 全运动采样（共 `2,706` 帧：`A=[-1039..1236] mA`，而 `B=[-17..6] mA` 且 **`0/2,706` 帧超过 `20 mA`**，`70/2,706` 帧 A 相过零时 `r0D <= 10 mA`）以及用户反馈后只读停机采样（`21:47:50` `362/-511/-4`、`21:53:05` `360/-511/-5, T=31 °C`）进行完整交叉验证，确认 **B 相全程无驱动电流（硬件 B 相缺相/开路）**，且在今日改代码前即已存在。
  - 在 `21:53:05` 核查故障与指令寄存器：`0x0033=+300`、`0x0034/35=+125,000 (+5.000 mm)`、`0x001E=1500`、`0x001F=5000`、`0x0030=100`、`0x0031=100`、`0x0032=100`、`0x0037=0`、`0x0038=2`、`0x0039=1`；故障寄存器 `0x0007=0, 0x0008=0, 0x019A=0, 0x019C=0, 0x019D=0`（历史仅 `0x0194=5, 0x0195=87(0x57)` Modbus 写超限记录，无缺相锁死告警）。同时核对 `controller.py`、`fusion_control/main.py`、`fusion_control/main_window.{ui,py}`、`pen/apps/penetrometer_control_v2/main_window.ui` 与 `penetrometer_v1_1.py`，确认上位机正负方向映射全部一致。
  - 将完整排查数据与硬件排查流程归档至 `diagnostics/pen_com5_b_phase_open_diagnosis_20261218.json`。

验证（仅只读硬件检测，零源码改动）：

- `COM5`（`19200 8E1`，Slave 1）全量只读扫表 `0x0000..0x0011`、`0x001E..0x0021`、`0x0030..0x003B`、`0x0180..0x018F`、`0x0190..0x01A3`（与同总线 `Slave 2` 返回不同协议结构交叉对比），以及 `2,706` 帧实机过程日志统计均直接证实 B 相电流缺失规律 `0x000D ≈ |0x000E|/√2`。
- 本轮未执行电机运动，未修改代码或重新运行单元测试。

未完成事项：待现场彻底断电排查贯入电机 `B+/B-` 接线/端子并用万用表电阻档对比 `A+–A-` 与 `B+–B-` 绕组阻值（必要时更换 IRS42 驱动器/一体机）；硬件修复上电后先只读复核 `0x000D/0x000E/0x000F` 对称性，再开展实机正反转、高速测试及评估增加软件缺相自动告警。

## 2026-12-18（续3）：新增轻量 Adapter 封装与【相机-车体半自动标定】【视觉引导自动对位贯入】业务模块

用户需求：

> 项目中已经实现了移动履带底盘控制、Z 轴贯入电机控制以及 3D 深度相机采图的底层代码。请先检索并阅读当前工作区中现有的底盘控制类、贯入电机控制类和相机采集类接口，不要重写任何底层串口/Modbus通信或硬件驱动代码，仅通过轻量级接口适配（Adapter）调用我现有的控制函数，新增实现【相机-车体半自动标定试验】与【视觉引导自动对位贯入】两个业务功能模块（功能 1 双向安全互锁与视觉冻结装饰器/守卫、功能 2 Z 轴触地对刀与贴板悬停、功能 3 3 站自动倒车采样与 GP290 11x8 棋盘格装法 A 外参解算输出 `calib_mount_a.yaml`、功能 4 在线分段对位与两段速悬停/作业贯入）。

处理结果：

- 零重写底层通信/硬件代码（只读复用 `chassis_control.ControlSession`、`pen/penetration_motor_control.PenetrationMotorController` + `SharedSerialBus` 与 `RealSenseRGBDCamera`），在 `hand_eye_calibration/` 新增：
  - `adapters.py`：实现 `ChassisAdapter`、`PenetrometerAdapter`（针对 `PenetrationMotorController` 的 `3000 RPM = 10.0 mm/s` 限制自动限幅并留痕）、`CameraAdapter`、`SafetyInterlockGuard`、`@require_pen_at_top_safe`、`@require_chassis_stopped_and_freeze_vision`、`GuardedChassisController`、`GuardedPenController` 与 `SyntheticChessboardCamera`；
  - `calibration_workflow.py`：实现功能 2（Z 轴回零、`0.5 mm @ 3.0 mm/s` 微步对刀、`25.0 mm/s` → `s_ground_mm - 1.5 mm` 贴板悬停对齐 `GP290 12*9-20` 角点 `C7 (row=0, col=7)` 与自动回零）及功能 3（`-250 / -140 / -140 mm @ 35.0 mm/s` 自动倒车、`1.0 s` 消振、钢直尺 `d1_mm` 输入、`cv2.findChessboardCornersSB` 左→右/下→上重排、`7×7` 中值深度与 `200 × 140 mm` 校验、禁用 `cv2.calibrateHandEye` 的闭式 `T_C2V` 解算、板厚 `board_thickness_mm` 补偿、滑移系数、`max_yaw_drift_deg > 1.0°` 偏航告警与 `calib_mount_a.yaml` 导出）；
  - `visual_penetration_workflow.py`：实现功能 4（加载 `calib_mount_a.yaml`、`±10.0 mm` 异物遮挡拦截、射线与 `Z_V=0` 求交及里程计锁存、分段调速 `70 -> 20 mm/s` + 盲区 `move_linear_distance_mm` 补齐、到位 `<= 3.0 mm` 刹停冻结视觉、`40.0 / 15.0 mm/s` 两段速悬停 `verify (-2.0 mm)` / `work` 贯入采样回调与 `35.0 mm/s` 回顶解锁）；
  - `tests/test_workflows_adapter.py`：编写 7 组完整离线单测与 CLI `--mock` 冒烟测试；同步更新 `hand_eye_calibration/README.md`、`CODEX_HANDOFF.md` 与 `docs/conversations/2026-12-18.md`。

验证（纯离线/合成仿真，未接入实机硬件）：

- 全量离线回归通过：`hand_eye_calibration/tests` **18 项 OK**（含既有 `test_hand_eye_calibration.py` 11 项 + 新增 `test_workflows_adapter.py` 7 项）、根目录 `tests` **138 项 OK**、`pen/tests` **18 项 OK**、`fusion_control/tests`（`QT_QPA_PLATFORM=offscreen` + `-X faulthandler`）**13 项 OK**、`car/scripts/export-sdo-objects.py --check` **47 对象 PASS**。

未完成事项：待现场修复 `COM5` 贯入电机 B 相缺相硬件故障并核实上限位 DI 寄存器地址后，使用 `COM9`、`COM5` 与 D455F 开展实机标定采样与验证/作业贯入试验。

## 2026-12-18（续4）：支持无参运行标定/贯入脚本（智能识别 `COM9/COM5` 与 `0x0009 / 8E1` 实机对齐）

用户需求：

1. > 运行哪个程序标定？
2. > 运行 `hand_eye_calibration/calibration_workflow.py` 无参数报错：`ValueError: Real hardware mode requires --chassis-port and --pen-port.`

处理结果：

- 在严格不重写底层串口/Modbus/相机驱动前提下完成无参开箱可用与实机适配器对齐：
  - `hand_eye_calibration/adapters.py`：新增 `auto_resolve_hardware_ports()`（只读复用 `fusion_control/port_selector.py` 与 `fusion_control/rover_fusion_control.ini` 识别底盘/贯入电机串口并排出蓝牙串口，缺口时给出端口列表与 `--mock` 提示）与 `resolve_interactive_limit_mode()`（保持 `PenetrometerAdapter` 默认 Fail-Closed，交互式终端下若 `0x0009` DI 未接通但编码器位于 `0.0 mm`，提示确认后方允许切换 `encoder_zero_only`）。
  - `hand_eye_calibration/hardware_interfaces.py` & `hand_eye_calibration/config.py`：`ChassisBridge` 新增 `wait_for_telemetry()`（1.5 s 等待首帧遥测）；`RS485ZAxisAdapter` 与 `HoverTestConfig` 默认上限位寄存器由 `0x0010` 修正为 IRS42 DI 输入寄存器 `0x0009`；`RS485ZAxisAdapter.open()` 优先探测 `8E1` 并调用 `sync_from_hardware()`；`return_to_top()` 在零位移时即时复位 `z_moving`。
  - `hand_eye_calibration/calibration_workflow.py`、`hand_eye_calibration/visual_penetration_workflow.py` 与 `hand_eye_calibration/online_align_hover_test.py`：未传 `--chassis-port`/`--pen-port` 时自动识别串口，`visual_penetration_workflow.py` 为 `--calib` 提供默认路径 `hand_eye_calibration/data/calib_mount_a.yaml`。
  - `hand_eye_calibration/tests/test_workflows_adapter.py` 与 `hand_eye_calibration/README.md`：补齐 4 组新增单元测试（自动选口、交互式限位确认、RS485 默认与回顶/同步逻辑、无参 CLI 解析默认值）并更新使用说明。

验证（仅 OS 被动串口枚举 + 全量离线测试，未实际打开 `COM5/COM9` 或运动电机）：

- 被动枚举验证：`auto_resolve_hardware_ports()` 自动匹配本机 `chassis_port='COM9'`（CH9102）与 `pen_port='COM5'`（CH344 SERIAL-B）；三份工作流脚本直接 `--help` 执行正常。
- 离线单元测试全部通过：`hand_eye_calibration/tests` **22 项 OK（102.683 s）**、`tests` **138 项 OK**、`pen/tests` **18 项 OK**、`fusion_control/tests`（`QT_QPA_PLATFORM=offscreen`）**13 项 OK**、`car/scripts/export-sdo-objects.py --check` **47 对象 PASS**。

未完成事项：实机驱动前仍须确保前序诊断出的 `COM5` IRS42 贯入电机 B 相缺相问题已排查恢复，并在真实硬件连接下开展现场标定与试扎。

## 2026-12-18（续5）：新增 PySide6 桌面交互界面（`hand_eye_calibration/gui_app.py` + `run_hand_eye_gui.cmd`）

用户需求：

> 做成交互界面

处理结果：

- 在严格不重写底层串口/Modbus/CAN/相机驱动代码的前提下，基于既有 Adapter 与业务工作流实现桌面交互界面：
  - `hand_eye_calibration/adapters.py`、`hand_eye_calibration/calibration_workflow.py`、`hand_eye_calibration/visual_penetration_workflow.py`：新增向后兼容的 `abort_check`、`on_frame` 与 `on_progress` 回调接口，支持急停即时中止、逐帧状态传递与进度回显。
  - `hand_eye_calibration/gui_app.py` 与 `run_hand_eye_gui.cmd`：实现 PySide6 桌面控制台（深空暗色与明亮双主题、`F11` 全屏、`Esc` 全局急停、复用 `fusion_control/port_selector.py` 自动选口、DI `0x0009` 交互提示与离线 Mock 切换；左侧 3 页工作区覆盖 Z 轴微步触地对刀/GP290 `C7` 贴板悬停/3 站自动倒车标定、Verify/Work 视觉引导对位贯入及非阻塞塞尺确认回顶、安全受控底盘点动与互锁审计表；右侧 `_PreviewThread` 后台采集叠画 `GP290 11×8` 与 `VISION FROZEN` 状态横幅、下方展示 `T_C2V` 与 3 站 3D 残差诊断及运行日志）。
  - `hand_eye_calibration/tests/test_gui_app.py`、`hand_eye_calibration/README.md`、`README.md`、`CODEX_HANDOFF.md` 与 `docs/conversations/2026-12-18.md`：补全 3 项离屏 GUI 单测、更新启动说明与交接记录，并生成 `1520×920` / `1280×760` 深浅主题及视觉冻结态 3 张实渲截图读图修复了中文字体、表头键名（`pitch_down_deg`/`valid_corners`）及左栏零横向溢出。

验证（纯离线/离屏仿真，未打开 `COM5/COM9` 或驱动真实电机）：

- 已完成全套离线回归校验：`gui_app.py --help` 正常退出；`hand_eye_calibration/tests`（`QT_QPA_PLATFORM=offscreen` + `-X faulthandler`）**25 项 OK（204.547 s）**、根目录 `tests` **138 项 OK（6.355 s）**、`pen/tests` **18 项 OK（2.062 s）**、`fusion_control/tests` **13 项 OK（9.669 s）**、`car/scripts/export-sdo-objects.py --check` **PASS（47 对象）**。

未完成事项：待现场修复 `COM5` IRS42 贯入电机 B 相缺相问题后，使用本交互界面连接实车 `COM9`、`COM5` 与 D455F 执行实机标定与视觉对位贯入试验。

## 2026-12-19：撰写 `GP290 12*9-20` 哑光棋盘格手眼标定与视觉对位贯入分步试验操作手册

用户需求：

> 再写一份试验流程文档给我，我一步步照着做
> 标定板：从照片和左下角丝印型号 GP290 12*9-20 可以确认，这是一块工业级哑光漫反射经典棋盘格标定板（非 ChArUco 二维码混合板）。它的漫反射表面对 3D 深度相机的红外结构光或主动双目散斑非常友好，不易产生镜面反光空洞

处理结果：

- 新增 [docs/guides/手眼标定与视觉对位贯入试验操作手册.md](guides/手眼标定与视觉对位贯入试验操作手册.md)，围绕 `GP290 12*9-20` 哑光漫反射经典棋盘格与 `hand_eye_calibration/gui_app.py` 界面控件编写从零开始的分步试验 SOP，覆盖板材规格与 `C7 (row=0, col=7)` 图示、试验前 3 项安全核查、`--mock` 预演、实机连接与 DI `0x0009` 弹窗、Z 轴塞尺触地对刀、薄板/厚板安全贴板悬停、3 站倒车采样与验收指标表、`Verify` 离地悬停验证（含防压板 `-(board_thickness_mm + 2.0)` 计算规则）、`Work` 实土贯入、故障速查与现场记录表模板。
- 更新 [docs/README.md](README.md)、[hand_eye_calibration/README.md](../hand_eye_calibration/README.md)、[CODEX_HANDOFF.md](../CODEX_HANDOFF.md) 并新建 [docs/conversations/2026-12-19.md](conversations/2026-12-19.md)。

验证：纯文档编写与链接核对（未改源码），已运行根目录回归校验与 Markdown 链接检查。

未完成事项：待现场修复 `COM5` IRS42 B 相缺相后按操作手册开展 `Mock` 预演及实机联合标定与悬停/贯入试验。

## 2026-12-19（续）：基于 D455F 内置 IMU 实现底盘闭环航向防偏控制

用户需求：

1. > 看看底盘能否通过相机自带的imu，进行底盘偏移控制？
2. > 是

处理结果：

- 第一轮调研 [fusion_control/d455f_imu.py](../fusion_control/d455f_imu.py)、[chassis_control.py](../chassis_control.py) 与 [hand_eye_calibration/adapters.py](../hand_eye_calibration/adapters.py) 后如实答复可行边界：D455F 内置为 6 轴 IMU（无磁力计），**可以**利用静止重力法向投影实现高效果闭环**航向防偏（抑制直行/倒车打滑扭偏）**且与 RGB-D 采集并发不冲突；**无法**仅靠加速度计二次积分替代视觉/里程计做厘米级平移定位，得到用户 `"是"` 确认后正式实施（严格只读复用 `RealSenseMotionBackend` 与 `compute_d455f_attitude_deg`，未改动 `fusion_control/`、`car/`、`pen/` 或 `chassis_control.py`）：
  - 新增 [imu_heading.py](../hand_eye_calibration/imu_heading.py)：静止期重力法向 `u_C` 与陀螺零偏 `b_g` 自标定、斜视陀螺向 `+Z_V` 投影角速度、PI+D 航向控制器 `HeadingHoldController`（含死区抗饱和、断流 `0.4 s` 与 `>12°` 超差异常自动退回开环直行守卫）、实机后台线程 `D455fImuHeadingAdapter` 及离线仿真 `MockImuHeadingAdapter`。
  - 更新 [hardware_interfaces.py](../hand_eye_calibration/hardware_interfaces.py)、[adapters.py](../hand_eye_calibration/adapters.py)、[calibration_workflow.py](../hand_eye_calibration/calibration_workflow.py) 与 [visual_penetration_workflow.py](../hand_eye_calibration/visual_penetration_workflow.py)：`ChassisAdapter.move_linear_distance_mm()` 接入 IMU 航向防偏并支持 `target_yaw_rad` 多站统一定标基准（同时支持 `--no-imu-heading`、`--imu-yaw-sign {1,-1}` 与 IMU 占用/失效安全退化）；`MockChassisBridge` 支持 `yaw_drift_bias_rad_s` 模拟双履带不对称跑偏。
  - 更新 [gui_app.py](../hand_eye_calibration/gui_app.py)：顶栏增加第 6 个 KPI 砖 `D455F IMU 航向`，标定页增加 `启用 IMU 航向防偏` / `符号 +1/-1` / `静止校零`，点动页采用无缺字 `左转 (+wz)` / `右转 (-wz)` 与 IMU 方向核验提示，并调整表格最小宽度消除 `1280×760` 下表头裁切。
  - 更新 [test_imu_heading.py](../hand_eye_calibration/tests/test_imu_heading.py)、[test_gui_app.py](../hand_eye_calibration/tests/test_gui_app.py)、[手眼标定与视觉对位贯入试验操作手册.md](guides/手眼标定与视觉对位贯入试验操作手册.md) 与 [README.md](../hand_eye_calibration/README.md)。

验证（纯离线仿真与离屏 GUI 验证，未打开 `COM5/COM9` 或实机 USB IMU，亦未驱动真实电机）：

- 离屏实渲截图读图核查：`1520×920` 暗色与 `1280×760` 明亮主题下 6 联 KPI 砖、左栏 IMU 控件及 8 列表头完整无缺字方框、无裁切与零横向溢出。
- 全套回归校验通过：`hand_eye_calibration/tests`（`QT_QPA_PLATFORM=offscreen` + `-X faulthandler`）**31 项 OK（149.090 s）**、根目录 `tests` **138 项 OK（6.173 s）**、`pen/tests` **18 项 OK（2.018 s）**、`fusion_control/tests` **13 项 OK（7.666 s）**、`car/scripts/export-sdo-objects.py --check` **PASS（47 对象）**。

未完成事项：实机首次上电使用前须保持车辆静止完成 `0.6 s` 零偏标定，并按操作手册在第 3 页点按一次 `左转 (+wz)` 核对实机 `IMU 符号 (+1/-1)` 方向（另注意勿同时与 `fusion_control` IMU 抢占 D455F Motion Module）。

## 2026-12-19（续2）：修复 D455F `0x8007001f` 连机失败与端口泄漏，删掉 CLI 控制程序仅保留 GUI 主程序

用户需求：

1. > 哪个是主程序？
2. > 连接不上，并且删掉cli控制程序（附图报错：`连接设备失败: hr returned: HResult 0x8007001f: "连到系统上的设备没有发挥作用。"`）

处理结果：

- 实机对已插入的 `RealSense D455F (SN:419222300927, USB 3.2, FW 5.17.3.10)` 只读排查发现：(1) `pyrealsense2` 在 Windows UVC 刚唤醒或刚释放句柄后首次启动管线/Motion Module 会瞬时抛出 `HResult 0x8007001f`，退避重试即可稳定出流，且偶发首帧 `align.process` 处理块报错；(2) [gui_app.py](../hand_eye_calibration/gui_app.py) 原先只在末尾统一保存后端引用，相机开启抛错导致早先打开的 `COM9/COM5` 句柄未被 `_cleanup_backends()` 释放。严格保持 `fusion_control/`、`car/`、`pen/` 与 `chassis_control.py` 不动，完成修复与精简：
  - [hardware_interfaces.py](../hand_eye_calibration/hardware_interfaces.py) & [imu_heading.py](../hand_eye_calibration/imu_heading.py)：`RealSenseRGBDCamera` 新增最多 4 次重试（含第 3 次 `0x8007001f` 时 `hardware_reset()`、分辨率 `1280×720 → 848×480 → 640×480` 降级兜底）、`10` 帧预热及 `read_aligned_frame()` 缺流/处理块自愈重试；`D455fImuHeadingAdapter.open()` 新增最多 3 次退避重试；并清除原 ChArUco 独占死代码（`SyntheticRGBDCamera`、`HardwareUpperLimitInterlock`、`SafeChassisGate`）。
  - [gui_app.py](../hand_eye_calibration/gui_app.py)：`connect_devices()` 在每台设备打开后立即写入 `self.*_backend`（失败时由 `_cleanup_backends()` 全量回收串口与相机句柄）。
  - 移除 `hand_eye_calibration/` 下 6 个 CLI / ChArUco / 旧测试文件（`collect_charuco_samples.py`、`solve_extrinsics_mount_a.py`、`online_align_hover_test.py`、`generate_charuco_board.py`、`config.py`、`tests/test_hand_eye_calibration.py`），并移除 [calibration_workflow.py](../hand_eye_calibration/calibration_workflow.py) / [visual_penetration_workflow.py](../hand_eye_calibration/visual_penetration_workflow.py) 的 CLI 解析/入口，更新 [hand_eye_calibration/__init__.py](../hand_eye_calibration/__init__.py)、[README.md](../hand_eye_calibration/README.md) 与 [手眼标定与视觉对位贯入试验操作手册.md](guides/手眼标定与视觉对位贯入试验操作手册.md)。
  - [test_workflows_adapter.py](../hand_eye_calibration/tests/test_workflows_adapter.py)、[test_imu_heading.py](../hand_eye_calibration/tests/test_imu_heading.py)、[test_gui_app.py](../hand_eye_calibration/tests/test_gui_app.py)：新增 D455F `0x8007001f` 与降分辨率兜底、IMU 打开重试、CLI 脚本已删除断言及 GUI 连机失败回收串口句柄单测。

验证（真实接入 D455F 相机+IMU 只读 3 轮验证 + 5 套离线单测，未打开 `COM5/COM9` 或驱动实车电机）：

- 实机 `RealSense D455F SN:419222300927` 连续 3 轮开闭采图与 IMU 零偏标定 **3/3 全部通过**（耗时 `2.75 s / 2.02 s / 2.11 s`，过程真实捕获并自愈了 IMU 第 1 次重试及首帧 `align.process` 处理块重试）。
- 全量离线单测通过：`hand_eye_calibration/tests`（`offscreen` + `faulthandler`）**21 项 OK（89.224 s）**、根目录 `tests` **138 项 OK（6.186 s）**、`pen/tests` **18 项 OK（1.983 s）**、`fusion_control/tests`（串行 `offscreen`）**13 项 OK（6.891 s）**、`car/scripts/export-sdo-objects.py --check` **PASS（47 对象）**。

未完成事项：待用户在现场直接启动 `gui_app.py`（或根目录 `run_hand_eye_gui.cmd`）连接 `COM9`、`COM5` 与 D455F 完成实车联机确认与标定试验（注意仍须提前确认 `COM5` IRS42 驱动器 B 相硬件无缺相故障）。

## 2026-12-19（续3）：上线手动前后移动采图与后期实测退距离线解算标定流程

用户需求：

1. > 现在有个问题，我的底盘实际运动距离与计算运动距离不是精准的，所以我可能手动控制底盘前后运动 然后我通过后期测量告诉标定数据运动多少mm

处理结果：

- 在严格不动 `fusion_control/`、`car/`、`pen/` 与 `chassis_control.py` 前提下，新增支持“现场只管手动停稳采图保存，后期测量真实退距后再填表解算 `T_C2V`”的全套能力：
  - [hand_eye_calibration/calibration_workflow.py](../hand_eye_calibration/calibration_workflow.py)：升级 `solve_mount_a_chessboard_extrinsics()` 支持按每站 `measured_reverse_mm` 升序追踪角点轨迹解算 `T_C2V`（支持先远后近或任意先后前/后运动顺序、完全屏蔽轮式里程计误差、手推无里程回退 `odom_slip_scale=1.0`，并增加 `optical_scale_vs_measured` 一致性与反转符号拦截告警），同时新增 `save_raw_stations_json()` / `load_raw_stations_json()`（`gp290_raw_stations_v1`）实现原始站点三维点云与元数据持久化。
  - [hand_eye_calibration/gui_app.py](../hand_eye_calibration/gui_app.py)：将第 1 页第 3 组重构为 **`3. 手动前后移动采图与后期实测距离解算 (推荐)`**，提供快捷 **`▲ 前进 / 刹停 / ▼ 后退`** 按钮、**`采集当前站 (10帧)`**、可双击编辑 `实测退距(mm)` 的 4 列表格（带非法字符/负值输入拦截）、**`删选中站 / 清空`**、**`保存/载入原始数据 JSON`** 与不连硬件即可点击执行的 **`根据实测退距解算外参并保存 YAML`**（原 3 站自动定距倒车保留在第 4 组）。
  - [hand_eye_calibration/tests/test_workflows_adapter.py](../hand_eye_calibration/tests/test_workflows_adapter.py) & [hand_eye_calibration/tests/test_gui_app.py](../hand_eye_calibration/tests/test_gui_app.py)：新增零里程计手推+不准里程计（`0.82x`）+ JSON 往返+反转/缺测异常单测，以及 GUI 连机 3 站采集 → 断车清空 → 离线重载 JSON 填表解算全闭环单测。
  - [hand_eye_calibration/README.md](../hand_eye_calibration/README.md) & [手眼标定与视觉对位贯入试验操作手册.md](guides/手眼标定与视觉对位贯入试验操作手册.md)：将步骤 4 更新为以“方式 A（手动前后采图+后期实测填表）”作为主推荐步骤，保留方式 B 自动 3 站作为备选。

验证（纯离线仿真与离屏 GUI 实渲检验，未打开 `COM5/COM9` 或驱动实车电机）：

- 离屏渲染截图视觉核验：`1520×920` 暗色与 `1280×760` 明亮主题均 `horizontalScrollBar=0`，站表、`实测退距(mm)`、按钮排版与 `T_C2V` 结果显示完整清晰无截断。
- 5 套全量回归验证串行全部通过：`hand_eye_calibration/tests`（`offscreen` + `faulthandler`）**23 项 OK（96.197 s）**、`fusion_control/tests`（串行 `offscreen`）**13 项 OK（7.159 s）**、根目录 `tests` **138 项 OK（6.258 s）**、`pen/tests` **18 项 OK（2.112 s）**、`car/scripts/export-sdo-objects.py --check` **PASS（47 对象）**。

未完成事项：待用户在现场实车执行手动前后移动采图（`>= 2` 站，推荐 3~5 站）并按实际测量距离填入 `实测退距(mm)` 生成 `calib_mount_a.yaml`。

## 2026-12-19（续4）：GP290 悬停贴板速度设为 2.0 mm/s 并默认关闭双向安全互锁

用户需求：

1. > 2.GP290，悬停和贴板功能，速度设定为2mm/s
   > 不用双向安全互锁

处理结果：

- 在严格保留原有底层串口/Modbus/CAN/RealSense 驱动不动前提下，完成贴板悬停慢速化与可选互锁默认关闭改造：
  - [hand_eye_calibration/adapters.py](../hand_eye_calibration/adapters.py)：为 `PenetrometerAdapter`（`home_to_top`、`jog_step_mm`、`move_to_position_mm`）增加行程/速度自适应超时计算（`max(60.0, abs(delta)/speed*1.6 + 20.0)`），防止 `2.0 mm/s` 全行程运行超时误停；为 `SafetyInterlockGuard` 增加 `interlock_enabled` 参数与 `set_interlock_enabled()` 动态开关，关闭时允许底盘与 Z 轴独立自由动作且不触发视觉冻结。
  - [hand_eye_calibration/calibration_workflow.py](../hand_eye_calibration/calibration_workflow.py)：`MountAChessboardCalibConfig` 设定 `board_hover_speed_mm_s = 2.0`、`board_retract_speed_mm_s = 2.0`，使 `run_board_alignment_hover()` 下行悬停与贴板完成回顶均默认使用 `2.0 mm/s`（关闭互锁时跳过自动刹车）。
  - [hand_eye_calibration/gui_app.py](../hand_eye_calibration/gui_app.py)：标定页第 2 组增加 `悬停/回顶速度 (mm/s)` 调节控件（默认 `2.0`）并新增 `on_board_retract_clicked()` 绑定至 `贴板完成 → 回顶 0.0`；点动页新增默认未勾选的 `启用双向安全互锁` 复选框，顶栏默认显示 `已关闭 (自由控制)`，未勾选时连机不阻塞 `0x0009` 弹窗。
  - [hand_eye_calibration/tests/test_workflows_adapter.py](../hand_eye_calibration/tests/test_workflows_adapter.py) & [hand_eye_calibration/tests/test_gui_app.py](../hand_eye_calibration/tests/test_gui_app.py)：新增无互锁自由动作与 `2.0 mm/s` 慢速全行程悬停/回顶单测及 GUI 默认状态、动态开闭互锁全链路单测；同步更新 [hand_eye_calibration/README.md](../hand_eye_calibration/README.md) 与 [手眼标定与视觉对位贯入试验操作手册.md](guides/手眼标定与视觉对位贯入试验操作手册.md)。

验证（纯离线仿真与离屏 GUI 验证，未打开 `COM5/COM9` 或驱动实车电机）：

- 离屏截图视觉审查：`1520×920` 暗色与 `1280×760` 明亮主题均 `horizontalScrollBar=0`，第 2 组速度框 `2.0`、点动页未勾选互锁复选框及状态砖 `已关闭 (自由控制)` 清晰完整。
- 5 套回归校验全部通过：`hand_eye_calibration/tests`（`offscreen` + `faulthandler`）**24 项 OK（96.049 s）**、`fusion_control/tests`（`offscreen` + `faulthandler`）**13 项 OK（6.957 s）**、根目录 `tests` **138 项 OK（6.096 s）**、`pen/tests` **18 项 OK（2.014 s）**、`car/scripts/export-sdo-objects.py --check` **PASS（47 对象）**。

未完成事项：由于双向安全互锁默认已关闭，实机现场动车前请操作人员务必目视确认 Z 轴探头已升至安全高度，避免刮蹭地面或 `GP290` 标定板；如需防呆保护可在“点动与互锁”页重新勾选开启。

## 2026-12-19（续5）：上线“全流程手动标定”（支持仅连相机免串口、全参数手输与步长/累计/横偏联动）

用户需求：

1. > 我要全流程手动标定，自己输入移动距离等数据

处理结果：

- 在严格保留原有底层串口/Modbus/CAN/RealSense 驱动不动前提下，升级 `hand_eye_calibration/` 支持真正意义上的全手动手眼标定与离线重算：
  - [hand_eye_calibration/calibration_workflow.py](../hand_eye_calibration/calibration_workflow.py)：`MountAChessboardCalibConfig` 新增 `ref_offset_y_mm` 及按自定义格长/行列自适应计算几何跨度；`solve_mount_a_chessboard_extrinsics()` 支持 `measured_lateral_mm` 与 2D 平面 `SO(2)` Procrustes 提取（兼顾纯直行与含左右平移的多站采样）；`load_raw_stations_json()` 同步还原 `step_delta_mm` 与 `measured_lateral_mm`。
  - [hand_eye_calibration/gui_app.py](../hand_eye_calibration/gui_app.py)：顶栏增加 **`仅连相机`** 开关及串口 `不使用 (手动)` 选项（将 `限位模式 / DI` 移至点动页），无底盘/无 Z 轴连接时仍完整开放逐站采图；左第 1 页置顶展示 **第 1 组手动标定全参数**（`s_ground` / 板厚 / 格长 / 基准角点行列 / 横偏 `Y0`）与 **第 2 组逐站采图与 5 列表格**（`["站", "角点", "步长Δd", "累计退距", "横偏Δy"]`，支持按 `步长Δd` 或 `累计退距` 预录或后填，表内支持双向联动编辑并连同参数保存/载入 JSON 离线解算）；Z 轴辅助与自动 3 站分列第 3、4 组。
  - [hand_eye_calibration/tests/test_workflows_adapter.py](../hand_eye_calibration/tests/test_workflows_adapter.py) & [hand_eye_calibration/tests/test_gui_app.py](../hand_eye_calibration/tests/test_gui_app.py)：新增全手动多维位移 Procrustes 求解单测，以及 `仅连相机` 模式下参数手输、步长/横偏采集、5 列表格联动改数、YAML 导出与 JSON 离线恢复全闭环 GUI 单测；同步更新 [hand_eye_calibration/README.md](../hand_eye_calibration/README.md) 与 [手眼标定与视觉对位贯入试验操作手册.md](guides/手眼标定与视觉对位贯入试验操作手册.md)。

验证（纯离线仿真与离屏 GUI 验证，未打开 `COM5/COM9` 或驱动实车电机）：

- 离屏截图视觉审查：`1520×920` 暗色与 `1280×760` 明亮主题均 `horizontalScrollBar=0`，顶栏 `仅连相机` 与串口、全手动参数区、5 列表格及诊断矩阵显示清晰无裁剪。
- 5 套回归校验全部通过：`hand_eye_calibration/tests`（`offscreen` + `faulthandler`）**26 项 OK（101.758 s）**、`fusion_control/tests`（`offscreen` + `faulthandler`）**13 项 OK（6.898 s）**、根目录 `tests` **138 项 OK（6.228 s）**、`pen/tests` **18 项 OK（2.066 s）**、`car/scripts/export-sdo-objects.py --check` **PASS（47 对象）**。

未完成事项：待用户在实机直接勾选 `仅连相机`（或搭配选配串口）完成多站手推采图与手动填表解算。

## 2026-12-19（续6）：诊断并修复底盘定距控制缺陷，上线标定板选点与纯 X 向底盘定距对位

用户需求：

1. > 底盘的移动距离控制是否正确？我目前没有看到运动距离控制
   > 以下是计算结果，现在我要实现新功能，选择标定板的位置，然后控制底盘向前运动位移距离，以达到底盘运动至目标位置，当然目前只考虑车辆前后位移

处理结果：

- 结合用户实机标定截图与 [calib_mount_a.yaml](../hand_eye_calibration/data/calib_mount_a.yaml) 审计现有底盘控制链路，在保持 `fusion_control/`、`car/`、`pen/`、`chassis_control.py` 及现场已生成 `calib_mount_a.yaml` 不动前提下，修复 4 项定距控制问题并上线标定板选点 + 仅 X 向底盘定距功能：
  - [hand_eye_calibration/hardware_interfaces.py](../hand_eye_calibration/hardware_interfaces.py)：修复 `ChassisBridge.send_velocity()` 在多秒连续控速中受 `ControlSession.update_target()` 固定 0.6 s 到期时间限制导致的周期性停顿顿挫（在到期前自动调用 `start()` 续期同时保留 `0.20 s` dead-man 失联停机）。
  - [hand_eye_calibration/adapters.py](../hand_eye_calibration/adapters.py)：`ChassisAdapter` 与 `GuardedChassisController` 新增可配 `cmd_vx_sign`、`odom_vx_sign`、`distance_scale` 与 `configure_linear_calibration()`；修复 `move_linear_distance_mm()` 原 `abs(signed_proj) >= abs_target` 导致的反向误停缺陷，加入动态超时、里程反号自动急停防飞车护卫、`duration_s=5.0` 续期和进度回调。
  - [hand_eye_calibration/calibration_workflow.py](../hand_eye_calibration/calibration_workflow.py)：修复手动模式中途清零里程导致 `odom_slip_scale=0.2722` 失真的回归逻辑，改为采集顺序相邻差分+相关性与合理区间检查，异常时安全回退 `1.0`（`default_manual_odom_inconsistent`）并导出 `odom_polarity_inverted` 标志。
  - [hand_eye_calibration/geometry_utils.py](../hand_eye_calibration/geometry_utils.py) & [hand_eye_calibration/visual_penetration_workflow.py](../hand_eye_calibration/visual_penetration_workflow.py)：`intersect_ray_with_ground_plane()` 新增 `plane_z_mm` 支持标定板顶面高度；新增 `compute_board_target_in_vehicle()` 与 `LongitudinalTargetPositioningWorkflow`（纯纵向 X 向移动，不做横偏转向纠偏、不动作 Z 轴），支持 `distance_only` 与 `visual_x_closed_loop`（含视觉反向自停与盲区里程续走）。
  - [hand_eye_calibration/gui_app.py](../hand_eye_calibration/gui_app.py)：`VideoCanvasLabel` 新增精确去黑边左键选点信号；`prepare_rgbd_overlay_payload()` 支持绘制 `TARGET` 靶标与前移 `dx` 提示；第 2 页 **`对位贯入 (4)`** 新增第 2 组 **`2. 选点前后对位与底盘定距运动 (仅 X 向，不动 Z 轴)`**（支持点击吸附/像素选点/行列角点指定、`前移 dx`、方向极性 3 模式与实测比例）；第 3 页新增 **`定距距离 (mm)`** 与 **`▲ 定距前进 (+mm) / ▼ 定距后退 (-mm)`**；保护实机 `ChassisBridge.odometry_scale` 不再被历史 `0.2722` 等异常值污染。
  - [test_workflows_adapter.py](../hand_eye_calibration/tests/test_workflows_adapter.py)、[test_gui_app.py](../hand_eye_calibration/tests/test_gui_app.py)、[README.md](../hand_eye_calibration/README.md) & [操作手册](guides/手眼标定与视觉对位贯入试验操作手册.md)：补齐全部单测、离屏 GUI 双主题截图审查与实操步骤。

验证（纯离线仿真与离屏 GUI 验证，未打开 `COM5/COM9` 或驱动实车电机）：

- 离屏 `1520×920` 暗色（Tab 2 含激活的 `TARGET(r2,c5)` 黄色靶标与 HUD `dx=+260.0 mm`）与 `1280×760` 明亮（Tab 3 显式定距按钮）截图实读核查通过：`HSCROLL=0`（Tab 2 与 Tab 3 在 `1280×760` 下均为 `0`）。
- 5 套回归校验全部通过：`hand_eye_calibration/tests`（`QT_QPA_PLATFORM=offscreen` + `-X faulthandler`）**31 项 OK（145.370 s）**、`fusion_control/tests`（独立串行 `QT_QPA_PLATFORM=offscreen` + `-X faulthandler`）**13 项 OK（7.063 s）**、根目录 `tests` **138 项 OK（6.283 s）**、`pen/tests` **18 项 OK（2.087 s）**、`car/scripts/export-sdo-objects.py --check` **PASS（47 对象）**（注：将多套指令串在同一次 PowerShell 进程链里连续切换 `QT_QPA_PLATFORM` 环境变量时曾观察到 `fusion_control/tests` 退出 `-1073740791`，独立运行 `fusion_control/tests` 为 `13/13 OK`）。

未完成事项：由于现场截图中 `X=+97.4 mm / 里程=-97.44 mm` 的极性符号现象无法仅从静态截图唯一判定属于“车头反向 (`-Vx` 朝板)”还是“仅里程反号 (`+Vx` 朝板)”，实车首次使用 **`▲ 定距前进 (+mm)`** 或选点对位前须按手册先用 `+20.0 mm` 短距实测确认 **`方向`** 选项，并复核实尺位移微调 **`比例`**。

## 2026-12-19（续7）：核查车轮速度标定状态并关闭定距行走 IMU 航向矫正

用户需求：

1. > 所以车轮速度之前标定了吗？
2. > 定距行走，后期就会偏移，先不要用imu矫正

处理结果：

- 核查 STM32 固件与上位机代码及 [calib_mount_a.yaml](../hand_eye_calibration/data/calib_mount_a.yaml) 后向用户明确答复：`FourWheel_Car` 底层使用的是标称常量（`Hao_WheelDiameter = 0.136 m`，`Wheel_perimeter = 0.136 × π ≈ 0.4273 m`，减速比 `8.0`，`606C:00` 单位 `10.0 units/RPM`，见 [robot_select_init.h](../car/BALANCE/robot_select_init.h)、[robot_select_init.c](../car/BALANCE/robot_select_init.c)、[can_vehicle.c](../car/BALANCE/can_vehicle.c)、[can_vehicle.h](../car/BALANCE/can_vehicle.h)），此前**未做过实车卷尺对地实测标定**，而上次导出的 `slip_scale = 0.2722` 系中途清零与极性反转造成的失真值；对比实测站数据，第 2→4 站实际 `100 mm` 与里程 `97.44 mm` 幅度误差约 `2.6%`。
- 在保持 `fusion_control/`、`car/`、`pen/`、`chassis_control.py` 及 `calib_mount_a.yaml` 不动前提下，关闭定距与 GUI 默认 IMU 航向矫正：
  - [hand_eye_calibration/gui_app.py](../hand_eye_calibration/gui_app.py)：默认 `self._imu_cfg = ImuHeadingConfig(enabled=False)` 与未勾选 `启用 IMU 航向防偏 (默认关)`（仅显示实时 `Δψ · 仅监测`）；第 2 页选点 X 向对位 `on_move_to_target_x_clicked()` 与第 3 页显式定距 `_on_manual_chassis_distance()` 均固定传入 `use_imu_heading=False`，严格纯直线 `wz = 0.0` 行走。
  - [hand_eye_calibration/tests/test_gui_app.py](../hand_eye_calibration/tests/test_gui_app.py)：更新默认 IMU 监测态、关闭定距 IMU 注入断言（`all(abs(wz) < 1e-9)`）；同步更新 [README.md](../hand_eye_calibration/README.md)、[操作手册](guides/手眼标定与视觉对位贯入试验操作手册.md)、[CODEX_HANDOFF.md](../CODEX_HANDOFF.md) 与 [2026-12-19.md](conversations/2026-12-19.md)。

验证（纯离线仿真与离屏 GUI 验证，未打开 `COM5/COM9` 或驱动实车电机）：

- `hand_eye_calibration/tests`（`QT_QPA_PLATFORM=offscreen` + `-X faulthandler`）：**31 项 OK（141.691 s）**；
- `fusion_control/tests`（`QT_QPA_PLATFORM=offscreen` + `-X faulthandler`）：**13 项 OK（6.985 s）**；
- 根目录 `tests`：**138 项 OK（6.250 s）**；
- `pen/tests`：**18 项 OK（2.084 s）**；
- `car/scripts/export-sdo-objects.py --check`：**PASS（47 对象）**。

未完成事项：待用户在实车先走 `20 mm` 核对方向极性、再用 `200~300 mm` 直线实测标定第 2 页 **`比例`**（`真实位移 / 里程计`），并检验关闭 IMU 矫正后的定距直行表现。

## 2026-12-19（续8）：上线第 3 页 `定距与点动` 独立“前进/后退速度 mm/s + 总位移 mm”直行控制面板

用户需求：

1. > 测试了前进后退，位移距离对的上，现在我要控制前进后退速度mm/s以及总位移mm进行控制

处理结果：

- 在保持 `fusion_control/`、`car/`、`pen/`、`chassis_control.py` 及 `calib_mount_a.yaml` 不动前提下，为 [hand_eye_calibration/](../hand_eye_calibration/README.md) 补齐独立的前进/后退速度与总位移纯直线控制面板并放宽低速超时下限：
  - [hand_eye_calibration/adapters.py](../hand_eye_calibration/adapters.py)：`ChassisAdapter.move_linear_distance_mm()` 自动超时公式的最小分母速度从 `5.0` 降至 `1.0` mm/s，保证 `1.0~4.0 mm/s` 慢速长行程不会超时；
  - [hand_eye_calibration/visual_penetration_workflow.py](../hand_eye_calibration/visual_penetration_workflow.py)：`LongitudinalPositioningConfig.max_move_mm` 默认上调至 `5000.0 mm`；
  - [hand_eye_calibration/gui_app.py](../hand_eye_calibration/gui_app.py)：第 3 页更名为 **`定距与点动`**，置顶新增 **`1. 底盘定速定距控制（速度 mm/s + 总位移 mm，纯直线）`**，提供独立 **`前进速度` / `后退速度`（`1.0~100.0 mm/s`）**、速度快捷预设（`10/20/35/50/80/100`）、**`总位移 (1.0~5000.0 mm)`**、位移预设（`20/50/100/200/500`）、**`▲ 定速前进 (+mm)` / `▼ 定速后退 (-mm)`**（固定 `use_imu_heading=False`）、运行中常亮可用的 **`■ 刹停`**、**`回原点 (X→0)`**、**`里程计清零`**、实时进度条与预计时间/实时位移状态提示；同步放宽第 2 页 `targetMoveDxSpin`（`±5000 mm`）与 `targetMoveSpeedSpin`（`1.0~100.0 mm/s`）；
  - [test_workflows_adapter.py](../hand_eye_calibration/tests/test_workflows_adapter.py)、[test_gui_app.py](../hand_eye_calibration/tests/test_gui_app.py)、[README.md](../hand_eye_calibration/README.md) & [操作手册](guides/手眼标定与视觉对位贯入试验操作手册.md)：新增 `120 mm @ 1.0 mm/s` 慢速单测、GUI 独立前进 `40.0 mm/s` / 后退 `15.0 mm/s` + `120 mm` 位移 + `回原点 (X→0)` 单测并完成双主题离屏截图实读核查。

验证（纯离线仿真与离屏 GUI 验证，未打开 `COM5/COM9` 或驱动实车电机）：

- 离屏 `1520×920` 暗色与 `1280×760` 明亮第 3 页截图检查：`HSCROLL=0`，中文字体与所有控件布局完整无裁剪；
- 5 套回归校验全部通过：`hand_eye_calibration/tests`（`QT_QPA_PLATFORM=offscreen` + `-X faulthandler`）**32 项 OK（144.430 s）**、`fusion_control/tests`（`QT_QPA_PLATFORM=offscreen` + `-X faulthandler`）**13 项 OK（7.040 s）**、根目录 `tests` **138 项 OK（6.179 s）**、`pen/tests` **18 项 OK（2.076 s）**、`car/scripts/export-sdo-objects.py --check` **PASS（47 对象）**。

未完成事项：待用户在实车直接切换至第 3 页 **`定距与点动`**，按需设置 `前进速度`、`后退速度`（`1~100 mm/s`）及 `总位移`（`1~5000 mm`）验证实车定速定距控制效果。

## 2026-12-19（续9）：分开独立控制底盘/Z 轴串口连接与 RealSense D455F 相机连接

用户需求：

1. > 分开相机连接

处理结果：

- 在保持 `fusion_control/`、`car/`、`pen/`、`chassis_control.py` 及 `calib_mount_a.yaml` 不动前提下，对 [hand_eye_calibration/gui_app.py](../hand_eye_calibration/gui_app.py) 的设备连接生命周期进行完全解耦：
  - 顶栏移除原冗余 `仅连相机` 复选框，改为并列双独立连接按钮：**`连接底盘/Z轴`**（`connectBtn` → `toggle_hardware_connection`）与 **`连接相机`**（`connectCamBtn` → `toggle_camera_connection`），对应新增 `#connectCamBtn` 明暗双主题样式并微调串口框宽度以适配 `1280×760`；
  - 内部状态拆分为 `_hw_connected` 与 `_cam_connected`（`@property def _connected` 保持只读组合），分别提供 `connect_hardware()` / `disconnect_hardware()` / `_cleanup_hardware_backends()` 与 `connect_camera()` / `disconnect_camera()` / `_cleanup_camera_backends()`；支持任一先后顺序连断、动态挂接/解绑 D455F IMU 与 Mock 位姿追踪 `_get_mock_pose()`/`_get_mock_wz()`，相机打开失败（`0x8007001f`）不断开已连接的 `COM9`/`COM5`，同时补齐 `_on_frame_payload()` 已断相机的队列帧拦截；
  - `_sync_connection_combo_states()` 仅在已连硬件或勾选 Mock 时禁用串口栏，先连相机时依然可以选择串口加连硬件；
  - 更新 [test_gui_app.py](../hand_eye_calibration/tests/test_gui_app.py)（新增 `test_gui_independent_hardware_and_camera_connections` 覆盖双侧独立连断与先硬件/先相机全顺序场景，扩展 `test_gui_connect_failure_cleans_up_opened_ports` 验证相机失败不误断硬件）、[hand_eye_calibration/README.md](../hand_eye_calibration/README.md) 及 [手眼标定与视觉对位贯入试验操作手册.md](guides/手眼标定与视觉对位贯入试验操作手册.md)。

验证（纯离线仿真与离屏 GUI 验证，未打开 `COM5/COM9` 或驱动实车电机）：

- 离屏 `1520×920` 暗色（仅连硬件状态）与 `1280×760` 明亮（全连接状态）截图实读核查：`DARK_HSCROLL=0`、`LIGHT_HSCROLL=0`，两颗独立按钮排版清晰无裁剪；
- 5 套回归校验串行全部通过：`hand_eye_calibration/tests`（`QT_QPA_PLATFORM=offscreen` + `-X faulthandler`）**33 项 OK（143.962 s）**、`fusion_control/tests`（`-X faulthandler`，由用例自身设定 `offscreen`）**13 项 OK（6.854 s）**、根目录 `tests` **138 项 OK（6.330 s）**、`pen/tests` **18 项 OK（2.050 s）**、`car/scripts/export-sdo-objects.py --check` **PASS（47 对象）**（`calibration_workflow.py` 不含 `calibrateHandEye`）。

未完成事项：待用户在实机界面测试分别点击 **`连接底盘/Z轴`** 与 **`连接相机`**（含单连底盘跑第 3 页定速定距、单连相机采图或随时独立断开重连相机）。

## 2026-12-19（续10）：修改 STM32 固件四驱等效轮径为 0.15 m（上位机保持现状）

用户需求：

1. > 在给定5mm/s下，预设位移100mm，实际位移125mm，花费时间33.84s
   > 在给定20mm/s下，预设位移100mm，实际位移120mm，花费时间6.53s
   > 等效半径计算有误
2. （多选确认）仅修改 STM32 固件等效轮径并编译，上位机保持现状；直径为 `0.15 m`。

原因定位：

- 原始固件 [car/BALANCE/robot_select_init.h](../car/BALANCE/robot_select_init.h#L95) 中四驱车型参数 `Hao_WheelDiameter` 写为 `0.136` m（半径 `68 mm`、周长 `0.427257 m`），与实车等效直径 `0.15 m`（半径 `75 mm`、周长 `0.471239 m`，比例 `0.15 / 0.136 ≈ 1.1029`）不符，导致速度换算 RPM 与反馈轮速均偏低约 `10%`；
- 同时客观排查确认（本次未改上位机/反馈协议）：固件标准帧 `Send_Data.Sensor_Str.X_speed` 为 `short` 整型截断（`mm/s`）、且 `CAN_Vehicle_PackCommand` 目标 RPM 亦为 `int32_t` 截断，因此低至 `5 mm/s` 档位易出现里程/转速向零截断导致的耗时偏长与过冲（烧录后可先看 `20 mm/s` 收敛效果，后续如有需要再评估低速截断精度优化）。

处理结果：

- 仅更新 `car/` 固件工程，未修改上位机 `hand_eye_calibration/`、`fusion_control/`、`pen/`、`chassis_control.py` 或只读归档目录：
  - [car/BALANCE/robot_select_init.h](../car/BALANCE/robot_select_init.h#L95)：保持原始 **GBK 编码与 CRLF 换行**，仅将 `#define Hao_WheelDiameter 0.136` 改为 `#define Hao_WheelDiameter 0.15`；
  - [car/scripts/test-motion-command-path.mjs](../car/scripts/test-motion-command-path.mjs)：按新轮径 `0.15 m` 同步更新 `±10/±100 mm/s` 与转向 RPM 预期（如 `10 mm/s → 10 rpm`、`100 mm/s → 101 rpm`）。

验证（区分编译、软件回归与烧录/实机）：

- **编译构建（PASS）**：执行 `car/scripts/build.ps1 -Preset debug -Clean`（`FLASH 91092 B / RAM 58736 B`，[debug firmware.elf](../car/build/debug/firmware.elf) `1,466,592 B` SHA256 `f81d8cba...`、[debug firmware.hex](../car/build/debug/firmware.hex) `256,258 B` SHA256 `786d32ed...`）与 `-Preset release -Clean`（`FLASH 91860 B / RAM 58712 B`，[release firmware.elf](../car/build/release/firmware.elf) `152,772 B` SHA256 `86f12159...`、[release firmware.hex](../car/build/release/firmware.hex) `258,418 B` SHA256 `8525d2bf...`）；
- **软件回归（PASS）**：执行 `powershell.exe -NoProfile -ExecutionPolicy Bypass -File car/scripts/run-regressions.ps1 -IncludeHost` — 13 套原生 C 固件回归共计 390 项检查全通过、`export-sdo-objects.py --check` PASS（47 对象）、根目录 `tests` **138 项 OK（6.104 s）**；
- **烧录与实机观察**：**未执行烧录与实机动作**。

未完成事项：请用户通过 VS Code 下载任务或 ST-Link 将新固件烧录至 STM32 主板后，在第 3 页 **`定距与点动`** 重测 `20 mm/s` 与 `5 mm/s`（预设 `100 mm`）实测位移与耗时；若 `5 mm/s` 仍因 `mm/s` 整型截断偏差较大，可再决定是否放开上位机 SDO 高分辨率积分。

## 2026-12-19（续11）：上位机接入 4 轮 SDO `0.1 rpm` 速度积分，消除 `5 mm/s` 低速整型截断过冲（方案 A）

用户需求：

1. > 现在20mm/s速度正常，但是5mm/s仍然多出20mm左右，是不是电机加减速问题导致的？
2. > 方案A

原因定位：

- 实测与代码核查确认并非电机加减速引起，而是 STM32 标准 24 字节回传帧 [usartx.c](../car/HARDWARE/usartx.c#L122) 中 `Send_Data.Sensor_Str.X_speed` 使用 `short` 有符号整型（`1 mm/s` 分辨率，C 向零截断）造成的定量误差：`Hao_WheelDiameter = 0.15 m`、`5 mm/s` 指令对应整数 `5 rpm`（物理真速 `4.909 mm/s`），`(int)4.909 = 4 mm/s`，每秒少计 `0.909 mm`，上位机计满 `100 mm` 需 ~25 s 而物理实际行进 `120.9~122.7 mm`（精准吻合实测多出约 `20 mm`）。

处理结果：

- 仅修改 `hand_eye_calibration/` 上位机模块（未修改 `car/`、`fusion_control/`、`pen/`、`chassis_control.py`、`can_sdo_feedback.py` 或 `calib_mount_a.yaml`，无需重新烧录固件）：
  - [hand_eye_calibration/hardware_interfaces.py](../hand_eye_calibration/hardware_interfaces.py)：在 `ChassisBridge` 中新增四轮默认运动学参数（`DEFAULT_WHEEL_DIAMETER_M = 0.15`、`DEFAULT_GEAR_RATIO = 8.0`、`DEFAULT_WHEEL_SPACING_M = 0.42`、`DEFAULT_AXLE_SPACING_M = 0.45`）与 `_compute_sdo_chassis_velocity()`，直接从已有的 10 Hz `E2/E4` SDO `VELOCITY`（`0.1 rpm`，四轮平均线速分辨率 `~0.0245 mm/s`）精确解算 `(vx_sdo, wz_sdo)`；积分节奏继续锚定 24B 帧 `valid_frames`（不因串口分包重复累计 `dt`），对缺失/陈旧（`>0.5 s`）/`unsupported`/符号反向冲突自动回退至传统 24B `vx_m_s`，并在 `OdomPose` 暴露 `odom_source`（`"sdo_velocity"` / `"legacy_vx_mm_s"` / `"mock"`）。
  - [hand_eye_calibration/adapters.py](../hand_eye_calibration/adapters.py) & [hand_eye_calibration/gui_app.py](../hand_eye_calibration/gui_app.py)：向 `ChassisOdomState`、`move_linear_distance_mm()` 返回字典及第 3 页 **`定距与点动`** 完成状态/日志透传数据源标识（`SDO 0.1rpm` / `标帧 1mm/s` / `Mock`）。
  - [hand_eye_calibration/tests/test_workflows_adapter.py](../hand_eye_calibration/tests/test_workflows_adapter.py) & [hand_eye_calibration/README.md](../hand_eye_calibration/README.md)：新增 `test_chassis_bridge_sdo_velocity_eliminates_low_speed_truncation` 单测并更新模块说明。

验证（纯离线二进制帧仿真与单测回归；未开启 `COM5/COM9` 或在实车上复测 `5 mm/s`）：

- `hand_eye_calibration/tests`（`QT_QPA_PLATFORM=offscreen` + `-X faulthandler`）：**34 项 OK（180.973 s）**（含新增 `5 mm/s` 传统截断复现与 SDO 消除过冲对比、分片帧防双计 `dt`、`1 mm/s` 超低速、残缺/过期/反号安全回退及 `-5 mm/s` 倒退）；
- `fusion_control/tests`（`-X faulthandler`，由测试模块自设 `offscreen`；首次进程异常退出 1 后重跑通过）：**13 项 OK（7.765 s）**；
- 根目录 `tests`：**138 项 OK（6.304 s）**；
- `pen/tests`：**18 项 OK（2.123 s）**；
- `car/scripts/export-sdo-objects.py --check`：**PASS（47 对象）**；
- `calibration_workflow.py` 不含 `calibrateHandEye`。

未完成事项：待用户在实车直接以第 3 页 **`定距与点动`** 运行 `5 mm/s` / `100 mm` 复测（无需重烧固件），核对完成状态栏提示 `数据源 SDO 0.1rpm` 及实尺停靠精度与耗时。

## 2026-12-19（续12）：将高精度 SDO `0.1 rpm` 车速合成与 D455F IMU `0x8007001f` 重试容错全量同步至全工程其余上位机程序

用户需求：

> 将当前发现的问题全量更新到其他程序中

处理结果：

- 保持 `car/` 固件源码、`pen/`、`calib_mount_a.yaml`、`diagnostics/firmware_legacy_20261205/` 不变，从单一公共核心将已验证收敛的“**四轮 SDO `0.1 rpm`（`D = 0.15 m`）消除 `24B X_speed short 1 mm/s` 低速整型截断**”与“**RealSense D455F `HResult 0x8007001f` 启动重试容错**”推广至全部其余上位机程序：
  1. [can_sdo_feedback.py](../can_sdo_feedback.py) & [chassis_control.py](../chassis_control.py)：抽离 `DEFAULT_WHEEL_DIAMETER_M = 0.15`、`DEFAULT_GEAR_RATIO = 8.0`、`DEFAULT_WHEEL_SPACING_M = 0.42`、`DEFAULT_AXLE_SPACING_M = 0.45`、`FOUR_WHEEL_DRIVE_POLARITY`、`validate_chassis_geometry()`、`compute_sdo_chassis_velocity()` 与 `resolve_chassis_velocity()`；`ControlSession.snapshot()` 原样保留 24B `telemetry` 并新增 `chassis_velocity`；[hand_eye_calibration/hardware_interfaces.py](../hand_eye_calibration/hardware_interfaces.py) 改为直接复用公共函数消除重复代码，[imu_heading.py](../hand_eye_calibration/imu_heading.py) 令默认后端使用 `max_open_attempts=1` 避免与外层 3 次重试叠乘。
  2. [fusion_control/d455f_imu.py](../fusion_control/d455f_imu.py)：`RealSenseMotionBackend` 新增 `max_open_attempts=3 / retry_delay_s=0.4 / rs_module` 与安全关闭传感器句柄的退避重试逻辑（无设备直接报错退出）。
  3. [fusion_control/main_window.py](../fusion_control/main_window.py) & [fusion_control/main.py](../fusion_control/main.py)：顶栏 `vxVal`/`wzVal` 与 `chassisFrameDetail` 及 `F8` 上下文快照 `collect_rover_context_snapshot()` 优先显示/记录 `sdo_velocity` 4 位小数高精度车速，并保留 `legacy_vx_m_s` / `legacy_wz_rad_s` 与自动回退机制。
  4. [chassis_control_gui.py](../chassis_control_gui.py)、[chassis_diagnostic.py](../chassis_diagnostic.py) & [chassis_motion_test.py](../chassis_motion_test.py)：`ControlWindow` 新增 `feedback_status` 显示 `[SDO 0.1rpm · D=0.15m]` / `[24B 1mm/s]`；`TelemetryParser.record_chunk()` 为诊断与运动试验脚本同步汇总 `sdo_frames` 与 `last_chassis_velocity`。
  5. [test_can_sdo_feedback.py](../tests/test_can_sdo_feedback.py)、[test_sdo_control_integration.py](../tests/test_sdo_control_integration.py)、[test_chassis_diagnostic.py](../tests/test_chassis_diagnostic.py)、[test_chassis_motion_test.py](../tests/test_chassis_motion_test.py)、[test_fusion_control.py](../fusion_control/tests/test_fusion_control.py) 及协议/参考/指南文档同步更新。

验证（纯离线二进制帧仿真与离屏单测；未打开实车串口或实机设备）：

- `car/scripts/run-regressions.ps1 -IncludeHost`：**13 套原生 C 回归 390 项检查 PASS** + `export-sdo-objects.py --check` **PASS（47 对象）** + 根目录 `tests` **144 项 OK（6.224 s）**；
- `fusion_control/tests`（`-X faulthandler`）：**15 项 OK（7.408 s）**；
- `pen/tests`：**18 项 OK（2.295 s）**；
- `hand_eye_calibration/tests`（`QT_QPA_PLATFORM=offscreen` + `-X faulthandler`）：**34 项 OK（150.977 s）**；
- `calibration_workflow.py` 无 `calibrateHandEye`。

---

## 2026-12-19（标定板目标 4 步显式纵向对位工作流）

用户需求：

- 在相机范围内找到标定板中某个位置，选择该位置后底盘计算需行走的纵向位移并移动探头至目标位置，明确拆分为 4 步：`1、识别标定板` -> `2、选择标定板要到达的目标` -> `3、计算 xyz 位移并转换为底盘行进方向位移（当前只考虑行进方向位移）` -> `4、给底盘运动位移指令进行移动`。

处理结果：

- `hand_eye_calibration/visual_penetration_workflow.py`：新增 `detect_calibration_board_in_frame()`（`11×8` 88 角点重排、中心深度及 `{V}` 纵向 `board_x_range_v_mm` 汇总）、`select_board_target()`（指定行列角点与画面像素 `25 px` 最近角点吸附）、`compute_target_xyz_and_chassis_displacement()`（输出相机系 `{C}` / 探头系 `{V}` 3D XYZ、`chassis_displacement_mm` 纯 X 向位移、方向提示与预计耗时）；扩展 `compute_board_target_in_vehicle(..., xyz_source="ray_plane"|"rgbd_3d")` 与 `LongitudinalTargetPositioningWorkflow.run()` 的实时进度/结果字段（`target_mm`、`remaining_mm`、`traveled_mm`、`cmd_vx_mm_s`、`elapsed_s`、`odom_source`）。
- `hand_eye_calibration/gui_app.py`：在 `对位贯入 (4)` 第 2 组构建 4 步显式控件面板（`1. 识别标定板` + `显示行列号` 叠绘 `c0..c10`/`r0..r7`；角点/像素选点与 `清除选点`；`射线交板面 (推荐)`/`RGB-D 深度直算` 双算法切换、`3. 计算 XYZ 与位移` 与 4 行坐标卡片；`4. 下发底盘位移指令并移动 (仅 X 向)`、`■ 刹停` 与进度条）；改进 `_paint_hud_banner()` 字体宽度自适应背景框，并为 `_PreviewThread` 增加 `_preview_gen` 代次校验防止后台陈旧帧覆盖新选点叠加。全程仅行进方向 `wz=0`、关闭 IMU 纠偏、不动 Z 轴；`car/`、`pen/`、`fusion_control/`、`chassis_control.py` 及 `hand_eye_calibration/data/calib_mount_a.yaml` 未作修改。
- 单测与文档：在 `hand_eye_calibration/tests/test_workflows_adapter.py` 与 `hand_eye_calibration/tests/test_gui_app.py` 新增 4 步闭环与 GUI 交互单测；更新 `hand_eye_calibration/README.md` 与 `docs/guides/手眼标定与视觉对位贯入试验操作手册.md` 第六之续节。

验证（纯离线仿真与离屏 PySide6 单测；未打开实车串口 `COM9`/`COM5` 或真机 D455F）：

- 双主题离屏截图目检（Dark `1520×920` & Light `1280×760`）：均确认 `c0..c10`/`r0..r7` 标注、`TARGET(r2,c5)` 十字靶标、自适应宽度 3 行 HUD 及左侧 4 步控件无文字裁剪、无水平溢出；
- `hand_eye_calibration/tests`（`QT_QPA_PLATFORM=offscreen` + `-X faulthandler`）：**36 项 OK（226.177 s）**；
- `fusion_control/tests`（`QT_QPA_PLATFORM=offscreen` + `-X faulthandler`，经 `subprocess.run` 管道捕获避开 PowerShell 5.1 ConPTY 截断）：**15 项 OK（7.671 s）**；
- `pen/tests`（`QT_QPA_PLATFORM=offscreen` + `-X faulthandler`）：**18 项 OK（2.378 s）**；
- 根目录 `tests`（`QT_QPA_PLATFORM=offscreen` + `-X faulthandler`）：**144 项 OK（6.822 s）**；
- `car/scripts/export-sdo-objects.py --check`：**PASS（47 对象）**；`calibration_workflow.py` 静态检查无 `calibrateHandEye`。

未完成事项：

- 连接实车 `COM9` 底盘与 RealSense D455F 现场实测 `+20 mm` / `+100 mm` 极性/比例校核及 4 步标定板选点纵向对位移动。

未完成事项：待用户在现场分别使用 `hand_eye_calibration`、`fusion_control` 与 `chassis_control_gui` 实机核验低速（`5 mm/s`）`SDO 0.1rpm` 车速表现及 `fusion_control` D455F IMU 热连接表现。

---

## 2026-12-19（定位 D 轮 CAN SDO 离线导致总位移归零并上线左右平衡余轮降级恢复）

用户需求：

- `总位移没数据了，解决，上一版本还有这功能`（明确指向 `hand_eye_calibration/gui_app.py` 第 3 页 `定距与点动` 的总位移/实测里程与顶栏底盘里程在实车运行/移动时停在 `0` 不刷新）。

实车被动诊断与根因：

- 对 `COM9` 执行严格只读被动 RX 监听（2.5 s，零发送）：共收到 24 帧 24B 标准帧与 50 帧 SDO 帧；`A`（node 1）、`B`（node 3）、`C`（node 2）三轮 `fresh=True`，而 **`D` 轮（node 4）持续离线约 49 分钟**（`fresh=False`、`source_fresh=False`、`age_ms ≈ 2,932,726 ms`，卡死 `POS=12355`、`TEMPERATURE=205°C`）。
- 下位机 `car/BALANCE/can_vehicle.c:181` 在 `fresh_mask != 0x0F` 时将四轮速度归零导致 `24B X_speed = 0`，同时上位机 `compute_sdo_chassis_velocity()` 原也要求 4/4 全新鲜并回退至已归零的 `24B` 帧，致使 `ChassisBridge` 积分与第 3 页总位移/已走位移全程冻死在 `0.0 mm`。

处理结果（未修改 `car/`、`pen/` 与 `calib_mount_a.yaml`）：

- `can_sdo_feedback.py`：新增 `_extract_fresh_wheel_speeds()` 与 `_synthesize_chassis_velocity()`；为 `compute_sdo_chassis_velocity()` 增加 `allow_partial_balanced=False` 参数；扩展 `resolve_chassis_velocity(..., allow_partial_sdo=True)`，当 4 轮不全且 `24B` 帧速度归零、同时左右两侧至少各有 1 轮新鲜时，按左右均值精确合成 `source="sdo_velocity_partial"` 并返回 `fresh_wheels` / `stale_wheels`（单侧全丢时拒绝降级）。
- `hand_eye_calibration/`（`hardware_interfaces.py`、`adapters.py`、`visual_penetration_workflow.py`、`gui_app.py`）：沿 `OdomPose -> ChassisOdomState -> move_linear_distance_mm -> LongitudinalTargetPositioningWorkflow -> GUI` 透传 `stale_wheels` 与 `sdo_velocity_partial`；在 `gui_app.py` 顶栏 `底盘里程计 / 状态`、定距进度/完成状态及运行日志中加入 `·缺D轮` 标识与一次去重 `WARN` 提示。
- `fusion_control/main_window.py`、`fusion_control/main.py` 与 `chassis_control_gui.py`：同步展示 `SDO 余轮降级(缺D轮)` 与 `stale_wheels` 快照字段，保持原有 `sdo_velocity` 与 `24B 1mm/s` 显示文本不变。
- 测试与文档：在 `tests/test_can_sdo_feedback.py`、`tests/test_sdo_control_integration.py`、`fusion_control/tests/test_fusion_control.py`、`hand_eye_calibration/tests/test_workflows_adapter.py` 与 `hand_eye_calibration/tests/test_gui_app.py` 新增 5 组单元测试（同时修复 `test_workflows_adapter.py` 中 `rgbd_no_depth` 构造以匹配 `AlignedRGBD`）；更新 `hand_eye_calibration/README.md`。

验证（实车 `COM9` 仅被动只读 RX 监听，未发送运动指令；回归套件纯离线/离屏运行）：

- `COM9` 被动 RX 监听（1.5 s，4,354 B，15 标准帧 + 30 SDO 帧）：`chassis_velocity` 立即解析出 `source='sdo_velocity_partial'`、`fresh_wheels=('A', 'B', 'C')`、`stale_wheels=('D',)`；
- 根目录 `tests`（`QT_QPA_PLATFORM=offscreen`，`-X faulthandler`）：**146 项 OK（6.290 s）**；
- `fusion_control/tests`（`QT_QPA_PLATFORM=offscreen`，`-X faulthandler`，管道子进程）：**15 项 OK（7.290 s）**；
- `pen/tests`（`QT_QPA_PLATFORM=offscreen`，`-X faulthandler`）：**18 项 OK（2.047 s）**；
- `hand_eye_calibration/tests`（`QT_QPA_PLATFORM=offscreen`，`-X faulthandler`）：**38 项 OK（147.337 s）**；
- `car/scripts/export-sdo-objects.py --check`：**PASS（47 objects）**；`calibration_workflow.py` 无 `calibrateHandEye`。

未完成事项：

- 请现场断电检查 **D 轮（Node 4）** CAN 通信线、供电与驱动器异常（长期 `age_ms ≈ 49 min`、`TEMPERATURE=205°C`）；并在实车重新启动上位机核对 `·缺D轮` 提示与 `+20 mm` 定距总位移实测反馈。

---

## 2026-12-19（手眼自动外参融合 D455F 与纯直线定距/点动融合底盘控制）

用户需求：

> e6f17fe4-b389-468e-93be-834fabafbe32
> 上述对话中，结合上面做的程序，融合当前界面
> 自动加载外参（融合进D455F）
> 实现定距与点动（融合进地盘移动控制，修改控制界面有线速度以及位移，删掉旋转）

处理结果（未修改 `car/`、`pen/`、`hand_eye_calibration/`、`chassis_control_gui.py` 与 `calib_mount_a.yaml`）：

- [fusion_control/vision_bridge.py](../fusion_control/vision_bridge.py)：新增 `default_calib_yaml_path()`、`load_d455f_extrinsics()`、`format_extrinsics_badge()`、`build_rgbd_from_vision_frame()`（严格提取 `MeasurementFrame.calibration.profiles.rgb.intrinsics` 且对未对齐的 `d455f_v1` `frame.depth` 传 `depth_mm=None`，通过 `ray_plane` 求解避免像素错位）、`detect_board_on_vision_frame()`、`solve_target_on_vision_frame()`（按 `label_prefix` 禁止对已选石块质心强行吸附角点）及 `solve_board_corner_on_vision_frame()`。
- [fusion_control/vision_panel.py](../fusion_control/vision_panel.py)：扩展 `VisionAspectPreview`（左键点击选点、右键清点、叠加 `11×8` 棋盘格与 `C7`/目标靶标）与 `VisionMeasurementPanel`（启动自动加载 [calib_mount_a.yaml](../hand_eye_calibration/data/calib_mount_a.yaml)、`params_drawer` 外参选择与重载、工具栏下方单行外参状态及 `ΔX`/`{V}` 解算读数条、`标定板`/`填位移`/`定距对位` 快捷按钮、石块表行点击选取石块质心）。
- [fusion_control/main_window.ui](../fusion_control/main_window.ui) & [fusion_control/main_window.py](../fusion_control/main_window.py)：`chassisGroup` 移除所有旋转控制（删除角速度、左右旋按钮与 `SteeringWheelWidget`，仅保留磁盘 [steering_wheel.py](../fusion_control/steering_wheel.py) 供 `chassis_control_gui.py` 使用）；重构为纯直线 `线速度 (1.0~100.0 mm/s)` + `位移 (1.0~5000.0 mm)`、`▲ 定距前进` / `▼ 定距后退` / `里程清零`、`▲ 点动前进` / `■ 停止` / `▼ 点动后退`、累计里程与百分比进度条；保留旧 INI `m/s` 自动换算 `mm/s` 迁移并清理重复 `set_imu_connected` 定义。
- [fusion_control/main.py](../fusion_control/main.py)：`ChassisSerialWorker` 新增高分辨率 SDO/余轮降级 `sdo_velocity_partial`/24B 回退纵向里程积分（`odom["x_mm"]`）、`zero_odom()`、`start_distance_move()` / `cancel_distance_move()` 与 `_step_distance_move()`（固定 `Wz = 0.0`、20 Hz 续期防 10 s 超时、逆向/失流/超时自动急停）；`AppController` 接入外参滑移比异常保护（`0.2722 < 0.5` 自动维持 `odom_scale=1.000`）、视觉选点/填位移/定距对位协同与 `F8` `vision_extrinsics`/`active_target`/`odom_x_mm` 联动快照。
- [fusion_control/tests/test_fusion_control.py](../fusion_control/tests/test_fusion_control.py)、[fusion_control/README.md](../fusion_control/README.md)、[docs/guides/FUSION_CONTROL_AGENT_GUIDE.md](guides/FUSION_CONTROL_AGENT_GUIDE.md)、[CODEX_HANDOFF.md](../CODEX_HANDOFF.md) 与 [docs/conversations/2026-12-19.md](conversations/2026-12-19.md) 同步更新。

验证（纯离线仿真与离屏 PySide6 单测/截图审查；未打开实机串口或真机相机开展实车运动）：

- 离屏 Dark (`1920×1080`) 与 Light (`1280×760`) 双主题截图实读核查通过：外参/标定板叠加、`C7` 目标点、`SDO缺D` 里程、进度条与纯直线底盘控制面板均清晰完整，左栏零水平溢出；随后将目标读数改为 `ΔX` 优先格式优化窄屏可读性。
- 串行完成全量 5 套回归套件：
  - `fusion_control/tests/test_fusion_control.py`（`QT_QPA_PLATFORM=offscreen` + `CREATE_NO_WINDOW`）：**17 项 OK（9.402 s）**；
  - 根目录 `tests`：**146 项 OK（6.614 s）**；
  - `pen/tests`：**18 项 OK（2.273 s）**；
  - `hand_eye_calibration/tests`：**38 项 OK（190.649 s）**；
  - `car/scripts/export-sdo-objects.py --check`：**PASS（47 objects）**。

未完成事项：

- 连接实车 `COM9`（建议先排查 D 轮 CAN/供电故障）与 D455F 真机，现场复测自动外参载入、标定板/石块点击定位、定距前进/后退实尺精度及按住点动与 `Space` 急停协同。

---

## 2026-12-19（融合主控保留方向盘控制、改用持续前进/后退并新增界面布局记忆与重置）

用户需求：

> 留下之前的方向盘控制，删除点动前进后退，使用持续前进后退，重新编排地盘控制移动
> 界面添加记录之前布局的功能

处理结果（未改动 `car/`、`pen/`、`hand_eye_calibration/`、`calib_mount_a.yaml`、`chassis_control.py`、`chassis_control_gui.py` 与 `fusion_control/steering_wheel.py`）：

- [fusion_control/main_window.ui](../fusion_control/main_window.ui) & [fusion_control/main_window.py](../fusion_control/main_window.py)：
  - 重排 `chassisGroup`：顶部 4 列紧凑 `线速度(mm/s)` + `位移(mm)` 参数行；中段左侧恢复并嵌入 `SteeringWheelWidget`（`D前进`/`R倒车`/`◎原地`/`⊕推拉`），右侧重构为 `3×2` 直线控制矩阵（`定距前进`/`定距后退`、`持续前进`/`持续后退`、`■ 停止`/`里程清零`），删除按住点动交互（保留定距与 `Wz=0.0` 单击连续直行）并精简分组标题与参数宽度消除左栏水平滚动溢出；
  - 新增 `[layout]` 自动持久化与启动恢复（`LAYOUT_SETTINGS_VERSION = 1`）：记录窗口几何尺寸/最大化（带多屏范围校验）、深/浅主题、左栏控制模式、右栏曲线模式与单曲线显隐、底部 Tab 与 SDO 折叠、贯入“驱动调优”/视觉“参数”抽屉展开及全部 6 组 `QSplitter` 比例（`mainSplitter` 默认 `[428, 1476]`）；`funcTabBar` 右端新增 `重置布局`（`resetLayoutBtn`）一键恢复默认，并确保 `register_extension_tab()` 始终插入在 `resetLayoutBtn` 之前。
- [fusion_control/main.py](../fusion_control/main.py)：
  - `ChassisSerialWorker` 新增 `_continuous_drive` 状态、`start_continuous_drive()`、`stop_continuous_drive()`、`cancel_all_auto_motion()` 及 `_step_continuous_drive()`（与定距共用 `_drive_linear_session()`，固定 `Wz=0.0` 并每 `20 Hz` 自动续租保活，支持方向盘/定距/停止互斥抢占并在 `build_snapshot()` 暴露 `continuous_drive`）；
  - `AppController` 接入 `chassis_steering_started/changed/released`（含 `_steering_hold_expired` 防超时误重启与中心死区仅停机不断开拖拽）及 `chassis_continuous_drive_requested`，增强驻车联锁在贯入/剪切或采集启动时自动刹停底盘（`_enforce_park_interlock_on_pen_start()`），并将 `continuous_drive` 写入 `F8` 上下文快照。
- [fusion_control/tests/test_fusion_control.py](../fusion_control/tests/test_fusion_control.py)、[fusion_control/README.md](../fusion_control/README.md)、[docs/guides/FUSION_CONTROL_AGENT_GUIDE.md](guides/FUSION_CONTROL_AGENT_GUIDE.md)、[CODEX_HANDOFF.md](../CODEX_HANDOFF.md) 与 [docs/conversations/2026-12-19.md](conversations/2026-12-19.md) 同步更新。

验证（纯离线仿真与离屏 PySide6 单测/截图实读审查；未连接实车串口或真机相机）：

- 离屏 Dark (`1920×1080`) 与 Light (`1280×760`) 双主题截图实读审查：初版曾检出左栏因分组标题与参数列过宽引起的 `controlScrollArea` 右缘按钮裁切，精简标题与参数网格并将 `mainSplitter` 默认左宽调至 `428` 后重新渲染实检，`hbar.max == 0` 且方向盘、`3×2` 按钮、`重置布局` 与各组控件完整无裁切。
- 串行完成全部 5 套离线/离屏回归套件：
  - `fusion_control/tests/test_fusion_control.py`（`QT_QPA_PLATFORM=offscreen` + `CREATE_NO_WINDOW`）：**18 项 OK（10.054 s）**；
  - 根目录 `tests`：**146 项 OK（6.201 s）**；
  - `pen/tests`：**18 项 OK（2.030 s）**；
  - `hand_eye_calibration/tests`（`QT_QPA_PLATFORM=offscreen`）：**38 项 OK（194.394 s）**；
  - `car/scripts/export-sdo-objects.py --check`：**PASS（47 objects）**；`hand_eye_calibration/calibration_workflow.py` 无 `calibrateHandEye`。

未完成事项：

- 连接实车 `COM9`（建议先排查 D 轮 Node 4 CAN/供电故障）与 D455F 真机，现场测试方向盘四档控制、单击 `持续前进/持续后退`、`■ 停止` 急停、定距移动实际距离精度与界面布局重启记忆。

---

## 2026-12-20（贯入/剪切持续按键改为仅长按运动，底盘支持“点击持续 / 长按运行”切换）

用户需求：

> 1、修改贯入电机，只有长按“持续上升”、“持续下降”，电机才运动，当然按照设定速度来
> 2、修改剪切电机，只有长按“持续顺转”、“持续逆转”，电机才运动，当然按照设定速度来
> 3、底盘控制，可以切换长按，或者点击持续运动“持续前进“、”持续后退”

处理结果（未修改 `car/`、`pen/`、`hand_eye_calibration/`、`calib_mount_a.yaml`、`chassis_control.py`、`chassis_control_gui.py` 与 `fusion_control/steering_wheel.py`）：

- [fusion_control/main_window.ui](../fusion_control/main_window.ui) & [fusion_control/main_window.py](../fusion_control/main_window.py)：
  - 贯入（`penUpSustainBtn`/`penDownSustainBtn`）与剪切（`cutCwSustainBtn`/`cutCcwSustainBtn`）移除 `.clicked` 锁存并关闭 `autoRepeat`，改为仅按住（`pressed`）按设定速度下发持续运动且橙色高亮 `[active="true"]`；松手（`released` / 全局 `MouseButtonRelease`）、窗口失焦、50 ms 按压看门狗巡检、急停或断线立即发射 `pen_stop_requested` / `cut_stop_requested`（`-100` 急停）。
  - 底盘右侧按钮区扩展为 `4×2` 网格：第 1 行新增互斥切换 **`点击持续`（`chassisDriveClickBtn`，默认）** / **`长按运行`（`chassisDriveHoldBtn`）** 并持久化至 `[chassis] drive_mode`，下方三行依次为 `定距前进/后退`、`持续前进/后退`、`■ 停止/里程清零`（按钮高度调为 `28 px` 与左侧方向盘等高对齐）。`长按运行` 模式下仅按住 `持续前进`/`持续后退` 才触发直行（松手或失焦即停），`点击持续` 模式下单击启停、`■ 停止`/`Space` 停机。
- [fusion_control/main.py](../fusion_control/main.py)：
  - `ChassisSerialWorker.start_continuous_drive(..., hold_mode=...)` 为长按模式启用 `0.35 s` 死人开关保活租约与 `refresh_continuous_hold_lease()`（由界面 `50 ms` 看门狗通过 `heartbeat_chassis_motion()` 持续续租，失联超 `0.35 s` 自动刹停），并在 `build_snapshot()["continuous_drive"]["mode"]` 暴露当前模式；`AppController` 连接 `chassis_hold_drive_requested` 与 `chassis_drive_mode_changed`（切模式自动刹停运行中底盘），并在机构串口未连或超限停机时复位按钮高亮。
- [fusion_control/tests/test_fusion_control.py](../fusion_control/tests/test_fusion_control.py)、[fusion_control/README.md](../fusion_control/README.md)、[docs/guides/FUSION_CONTROL_AGENT_GUIDE.md](guides/FUSION_CONTROL_AGENT_GUIDE.md)、[CODEX_HANDOFF.md](../CODEX_HANDOFF.md) 与 [docs/conversations/2026-12-20.md](conversations/2026-12-20.md) 同步更新。

验证（纯离线仿真与离屏 PySide6 单测/截图实读审查；未连接实车串口与真机相机）：

- 离屏 Dark (`1920×1080`) 与 Light (`1280×760`) 双主题截图实读审查通过：`hbar.max == 0`，左侧方向盘与右侧 `4×2` 控制阵均为 `140 px` 等高对齐，`点击持续/长按运行` 与所有按钮无裁切与水平溢出。
- 串行完成全部 5 套离线/离屏回归套件：
  - `fusion_control/tests/test_fusion_control.py`（`QT_QPA_PLATFORM=offscreen` + `CREATE_NO_WINDOW`）：**20 项 OK（12.193 s）**；
  - 根目录 `tests`：**146 项 OK（6.594 s）**；
  - `pen/tests`：**18 项 OK（2.265 s）**；
  - `hand_eye_calibration/tests`（`QT_QPA_PLATFORM=offscreen`）：**38 项 OK（150.810 s）**；
  - `car/scripts/export-sdo-objects.py --check`：**PASS（47 objects）**；`hand_eye_calibration/calibration_workflow.py` 无 `calibrateHandEye`。

未完成事项：

- 请连接实车串口（贯入 `COM5`、传感 `COM8`/4716、底盘 `COM9` 且注意 D 轮此前离线故障）现场验证：贯入/剪切长按运动与松手即停手感、以及底盘 `点击持续` / `长按运行` 双模式实车表现。

---

## 2026-12-20（统一过载保护 `50.0 N / 2.00 N·m` 硬上限与默认值、新增四轮 SDO 全在线自检及交接状态更新）

用户需求：

> 1. 统一拉压力/扭矩过载保护上限与默认值为 50.0 N 和 2.00 N·m（修改 `main_window.ui`、`main.py` `OverloadProtection`、同步单测与 `FUSION_CONTROL_AGENT_GUIDE.md`）
> 2. 确认 D 轮（Node 4）恢复供电后的四轮全在线状态（保留 `sdo_velocity_partial` 冗余，提供简短四轮 SDO 全在线自检脚本/核查步骤供 7.2 节四轮电流对比试验）
> 3. 在 `CODEX_HANDOFF.md` 登记 D 轮供电恢复、`Hao_WheelDiameter = 0.15 m` 固件烧录验证与 `50.0 N / 2.00 N·m` 统一上限

处理结果（未修改 `can_sdo_feedback.py`、`car/`、`pen/`、`hand_eye_calibration/` 与 `chassis_control.py`）：

- [fusion_control/main_window.ui](../fusion_control/main_window.ui)、[fusion_control/main_window.py](../fusion_control/main_window.py)、[fusion_control/main.py](../fusion_control/main.py)：
  - `penForceLimitSpin` 改为 `maximum=50.0`、`value=50.0`，`cutTorqueLimitSpin` 改为 `maximum=2.00`、`value=2.00`；`_load_settings()` 加载旧超限 INI 值时自动钳位并回写。
  - `OverloadProtection`（[fusion_control/main.py](../fusion_control/main.py#L98-L162)）默认改为 `50.0 N` / `2.00 N·m`，增设 `MAX_FORCE_LIMIT_N = 50.0` / `MAX_TORQUE_LIMIT_NM = 2.0` 并在 `__init__` 与 `set_limits()` 进行区间与有限值钳位。
- [scripts/check_four_wheel_sdo_online.py](../scripts/check_four_wheel_sdo_online.py) & [tests/test_check_four_wheel_sdo_online.py](../tests/test_check_four_wheel_sdo_online.py)：
  - 新增严格零 TX 被动旁路监听自检脚本（`evaluate_four_wheel_sdo_snapshot()` + `probe_four_wheel_sdo_port()`），校核 `A/B/C/D` 四轮全部 `fresh=True`、速度源为 `sdo_velocity` 且四轮 `CURRENT` 字段（`1/2000 A`）均可读，保留 `can_sdo_feedback.py` 中 `sdo_velocity_partial` 异常降级冗余。
- [fusion_control/tests/test_fusion_control.py](../fusion_control/tests/test_fusion_control.py)、[docs/guides/FUSION_CONTROL_AGENT_GUIDE.md](guides/FUSION_CONTROL_AGENT_GUIDE.md)、[fusion_control/README.md](../fusion_control/README.md)、[CODEX_HANDOFF.md](../CODEX_HANDOFF.md) 与 [docs/conversations/2026-12-20.md](conversations/2026-12-20.md) 同步更新（登记 D 轮供电故障已排除、`Hao_WheelDiameter = 0.15 m` STM32 固件已完成烧录验证及 `50.0 N / 2.00 N·m` 统一限值）。

验证（离线/离屏回归全过；未在本次会话中直接打开实车 `COM9` 运行）：

- `fusion_control/tests/test_fusion_control.py`（`QT_QPA_PLATFORM=offscreen` + `CREATE_NO_WINDOW`）：**20 项 OK（11.630 s）**；
- 根目录 `tests`：**149 项 OK（6.418 s）**（含 3 项四轮 SDO 自检单测）；
- `pen/tests`：**18 项 OK（2.076 s）**；
- `car/scripts/export-sdo-objects.py --check`：**PASS（47 objects）**。

未完成事项：

- 请在实车通电连接 `COM9` 后执行 `check_four_wheel_sdo_online.py --port COM9` 并在融合界面核查 D 轮恢复后四轮 `fresh=True`、`sdo_velocity` 与 `CURRENT` 电流读数。

---

## 2026-12-20（第 7 章整车试验软件规划第一阶段开发）

用户需求：

> 在不改动 `car/`、`pen/`、`calib_mount_a.yaml`、`chassis_control.py`、`d455f_v1/` 及原有桌面 `.xlsx` / `F8 samples/` 兼容行为的前提下：
> 1. 新增多源同步试验记录与统一归档器 `fusion_control/experiment_recorder.py`，在 `main.py` 无阻塞挂接并修复 `vision_bridge.py` `request_id` 精确匹配；
> 2. 新增月岩 3D 点云投影与帧质量门控模块 `fusion_control/rock_geometry.py`（`{C}->{V}->{B}` 计入 `dy_V2B_mm=-44.0`，凸包、高度超限 `>= 140.0 mm`、保护圆反投影与不合格重拍首帧保留）；
> 3. 新增第 6 章数据隐伏石块离线预测管线 `analysis/hidden_rock_73.py`（严格仅限轴向通道 `(z_mm, force_n, t_s)`，整条曲线 LOOCV 导出 `fusion_control/config/hidden_rock_logreg.json`，预留 `--validate-rover-csv`）；
> 4. 补齐 `fusion_control/tests/` 单元测试、离屏全量回归与 `CODEX_HANDOFF.md` 更新。

处理结果：

- [fusion_control/experiment_recorder.py](../fusion_control/experiment_recorder.py)、[fusion_control/d455f_imu.py](../fusion_control/d455f_imu.py)、[fusion_control/vision_bridge.py](../fusion_control/vision_bridge.py)、[fusion_control/main.py](../fusion_control/main.py)：
  - 实现 `ExperimentRecorder` 异步 `SimpleQueue` 后台写入 `captures/trials/<batch_id>/<run_id>/P<point_idx:02d>/A<attempt_idx:02d>/` 下的 `run.json` 与 6 张 `time.monotonic_ns()` 同步 CSV 表（严格禁止 `axes.csv` 将断数/过期缓存值标记为 `fresh=True`）；
  - `D455fImuWorker` 补充重力方向投影相对航向 `rel_yaw_deg`；`VisionBridgeController` 用唯一 `request_id`（透传至 `metadata.json["settings"]["save_request_id"]`）替代 FIFO 弹队并新增 `sample_save_completed`；`AppController` 与采集/机构线程无阻塞挂接记录器。
- [fusion_control/rock_geometry.py](../fusion_control/rock_geometry.py)：
  - 只读读取 `d455f_v1` `MeasurementFrame`，实现 `project_rocks_from_frame()`（`{D}->{C}->{V}->{B}` 叠加 `-44.0 mm` 偏置、2D 凸包、`height_mm >= 140.0` 超限标记）、`project_ground_circle_to_pixels()` / `draw_ground_protection_circle()` 及 `assess_frame_quality()` / `FrameQualityGate`（保留首帧并输出重拍原因）。
- [analysis/hidden_rock_73.py](../analysis/hidden_rock_73.py) & [fusion_control/config/hidden_rock_logreg.json](../fusion_control/config/hidden_rock_logreg.json)：
  - 完成第 6 章 51 份 `.xlsx`（去重及按规范筛选得 44 份 `.xlsx` 中 2 基准 + 42 有效触石，另有 5 条近基准平滑试次单列审计）+ `normal_baseline_penetration.csv` 共 45 条曲线（3 基准 + 42 触石）的严格轴向因果特征提取与整条曲线 LOOCV：
    - 因果逻辑回归（`p >= 0.85` 连续 2 步）：误报 `0/3 (0.0%)`、漏报 `0/42 (0.0%)`；
    - 单一 `50.0 N` 力阈值对比：误报 `0/3 (0.0%)`、漏报 `2/42 (4.8%)`；相对 `50.0 N` 提前预警深度均值 `17.44 mm`、中位 `5.50 mm`、范围 `[0.00, 89.00] mm`。
- [fusion_control/tests/test_chapter7_phase1.py](../fusion_control/tests/test_chapter7_phase1.py)、[CODEX_HANDOFF.md](../CODEX_HANDOFF.md) 与 [docs/conversations/2026-12-20.md](conversations/2026-12-20.md) 同步更新。

验证（纯离线数据/仿真与离屏 PySide6 单测；未连接实车硬件与真实相机）：

- `fusion_control/tests`（`QT_QPA_PLATFORM=offscreen` + `CREATE_NO_WINDOW`）：**32 项 OK（11.164 s）**；
- 根目录 `tests`：**149 项 OK（6.355 s）**；
- `pen/tests`：**18 项 OK（2.193 s）**；
- `car/scripts/export-sdo-objects.py --check`：**PASS（47 objects）**。

未完成事项：

- 待实机连接硬件开展第 7.2/7.3 节同步录数验证，并在采集第 7.4 节车载无岩贯入曲线后运行 `analysis/hidden_rock_73.py --validate-rover-csv` 检验模型泛化。

---

## 2026-12-20（实机 `COM9` SDO + D455F 真机 `F8` 联机验证）

用户指令：`我已连接并打开摄像头，验证` / `直接执行` / `已按f8`。

处理与实机验证结果（无源码修改，新增核验截图 [diagnostics/live_f8_rock_geometry_verify_20261220.png](../diagnostics/live_f8_rock_geometry_verify_20261220.png)）：

- **`COM9` 底盘四轮 SDO 被动零 TX 自检**：运行 [scripts/check_four_wheel_sdo_online.py](../scripts/check_four_wheel_sdo_online.py)（`--port COM9 --seconds 2.5`，`RX=7084 B, TX=0 B`），收到 `50` 帧 SDO + `25` 帧 24B 帧，速度源 **`sdo_velocity`**，缺/过期轮无；`A(1)/B(3)/C(2)/D(4)` 四轮全部 `7/7 fresh=True`、电流 `+0.004 A`、电压 `22.02~22.40 V`、温度 `22~23°C`、状态字 `0x0437`（**PASS**）。
- **D455F 真机枚举排除与 `F8` 联机实测**：初轮 USB 拓展坞报错 `Unknown USB Device (Set Address Failed)` 后重连，真机 `SN=253443060770` 在融合 GUI（[fusion_control/main.py](../fusion_control/main.py)）下正常出流并按 `F8` 保存样本 `20261220_182317_067740_71de6a`（`sequence=359`）：
  - `vision_bridge` `request_id` 精确匹配：`metadata.json["settings"]["save_request_id"]` 与 `rover_snapshots/20261220_182317_067740_71de6a_rover_context.json["request_id"]` 同为 `"vis_12172750000000_0001"`；
  - `d455f_imu` 真机实时遥测：`accel_hz=102.0 Hz`、`gyro_hz=203.0 Hz`、`pitch_deg=-83.04°`、`roll_deg=+0.57°`、`rel_yaw_deg=+1.93°`；`COM8` RS485 力传感器：`force_n=0.28 N`、`torque_nm=0.105 N·m`；
  - `rock_geometry.py` 真机 `2,768` 点月岩实测：`{V}=(+165.8, -21.4) mm` → `{B}=(+165.8, -65.4) mm`（`ΔY=-44.0 mm`），28 顶点凸包、`height_mm=33.4 mm`（支撑面）/ `29.8 mm`（`{V}`）、`height_over_limit=False`；`project_ground_circle_to_pixels()`（`R=60.0 mm`）反投影叠加图像像素精确吻合（[live_f8_rock_geometry_verify_20261220.png](../diagnostics/live_f8_rock_geometry_verify_20261220.png)）；`assess_frame_quality()` 整帧（`80.0%` 深度覆盖）与目标保护圆（`92.0%` 深度覆盖）均判定 `decision="accept"`。

未完成事项：

- 继续在实车通电下挂载 `ExperimentRecorder` 开展 `7.2/7.3` 整车试验同步归档，并在采集 `7.4` 节车载无岩贯入曲线后运行 `python analysis/hidden_rock_73.py --validate-rover-csv <path>`；若需 `d455f_v1` 界面同步报出近距目标 `H`，可在视觉参数抽屉勾选 `近距模式`（当前样本 `p05=0.506 m < 0.52 m`）。
