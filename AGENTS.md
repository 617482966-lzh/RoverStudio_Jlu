# RoverStudio_Jlu 开发约定

用户于 2026-12-05 指定：相关代码、文档和后续任务记录统一保存在本目录，便于继续开发。

- 本目录是当前工程根目录；最新 STM32 固件在 `car/`。不要继续修改或构建 `C:\Users\www61\Desktop\Hao`。
- `diagnostics/firmware_legacy_20261205/` 是迁移前旧固件归档，只读保留；`car/build/` 才是新构建产物。
- 修改源文件前检查编码。原始 STM32 C 文件多数为 GBK/CP936，新增独立模块可用 ASCII/UTF-8；不要对整个工程批量转换编码。
- 控制命令走 PDO；监测量走只读 SDO。保持 FreeRTOS 任务/队列架构，不在 ISR 中解析应用协议或等待电机响应。
- 每轮工作及时更新 `CODEX_HANDOFF.md` 的当前状态，并在 `docs/SESSION_LOG.md` 追加该轮用户需求、处理结果、验证和未完成事项。对话记录来自本会话可见内容，不推测其他会话或工具未返回的数据。
- 在 `docs/conversations/YYYY-MM-DD.md` 按轮保留可见用户消息原文与对外答复摘要；具体构建/测试日志放在 `diagnostics/`，不要把未经验证的判断写成实测结果。
- 涉及协议变更同步更新对应协议 Markdown、上位机解码和有意义的测试。区分查询目标频率、实际完成频率与串口发布频率，不能把缓存重发描述为每项已完成采样。
- SDO 对象表调整后运行 `python car/scripts/export-sdo-objects.py`，并用 `--check` 核对 `protocol/motor_sdo_objects.json`；不要只修改固件字段顺序而遗留上位机目录。
- `car/scripts/build.ps1 -Preset debug|release` 是构建入口；修改后在迁移后的目录重新配置，不能复用旧位置的 CMakeCache。
- 根目录与 `car/.vscode` 的下载任务支持只下载并运行；调试与编译、软件回归、实际烧录和实机观察须分别记录。
- 回归入口：`powershell.exe -NoProfile -ExecutionPolicy Bypass -File car/scripts/run-regressions.ps1 -IncludeHost`。原生 C 回归需要本机 Clang/LLD，可通过环境变量 CLANG/LLD 指定；当前使用 MATLAB 自带工具。Python common 环境须有 PySide6、pyserial 和 pycparser。
- 持续保存本项目后续任务摘要和结果；不要承诺能自动导出未提供的完整聊天记录。不要将密钥、临时验证码或其他无关敏感信息写入工作记录。
- 文件分类见`docs/README.md`及`docs/guides/目录与归档说明.md`。当前协议在`docs/protocols/`，数据清单在`docs/reference/`，GUI说明在`docs/guides/`；历史材料在`docs/archive/`。新日志可先输出到diagnostics根目录，再通过`scripts/organize_files.py --apply`按规则归档；未知文件和源码不自动搬动。历史JSON/日志保持原内容，旧路径可由`diagnostics/manifests/`的source/destination对应查找。
