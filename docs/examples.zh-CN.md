# C++ 和 Python 示例

[English](examples.md) · 简体中文 · [SDK 文档目录](README.zh-CN.md)

每个示例都有 [C++](../examples/cpp) 和 [Python](../examples/python) 版本。配置 CMake 时指定 `-DINFRABOT_BUILD_EXAMPLES=ON` 可编译 C++ 示例。C++ 以第一个位置参数接收控制板 IP，Python 使用 `--ip`，默认均为 `192.168.0.50`。CTest 的 `python_examples_loopback` 使用本机回环模拟控制板。C++ 示例 07 依赖固定日志端口，回环测试只运行它的 Python 版本。

只读示例不会发送心跳或使能驱动。示例 18 仅使用命令端口。其他调用 `Robot.connect()` 的示例会注册遥测接收端。如果在正在控制机械臂的电脑上运行这些示例，原控制程序可能收不到反馈。请使用另一台电脑监控，或在同一程序中共享已有的 `Robot` 对象。

示例 12 和 13 会在使能前核对当前工具，并使用 `cartesian_hold()` 获取初始 TCP 目标。固件 v0.3.0 无法报告生效工具，因此两个示例都会在使能前退出。详见[工具坐标系与版本兼容性](api.zh-CN.md#工具坐标系)。

**运行运动示例前**，请清空工作空间，支撑好机械臂，确保能操作独立硬件急停。机械臂运动示例正常结束时，通常仍处于已使能的 IDLE 保持。结束使用时，先支撑负载，再通过触摸屏或 `servo_off` 失能。

## 按编号选择示例

| 编号 | 名称 | 演示内容 | 驱动及运动 |
| --- | --- | --- | --- |
| 01 | `connect_info` | 握手、产品名称和固件版本 | 只读 |
| 02 | `enable_hold` | 应用电机模式、自检、使能并保持 1 秒 | 使能机械臂，保持原位 |
| 03 | `movej` | 以保持位姿为目标执行 NRT 关节运动 | 使能机械臂，保持原位 |
| 04 | `rt_joint_stream_1khz` | 原生线程以 1 kHz 发送保持目标 | 使能机械臂，保持原位 |
| 05 | `gravity_compensation` | 在控制板上运行 GRAVITY_LOCK 1 秒 | 使能机械臂 |
| 06 | `joint_impedance` | 在控制板上运行关节阻抗 1 秒 | 使能机械臂 |
| 07 | `download_mcu_log` | 下载 MCU 文本日志和约 10 秒遥测 | 只读 |
| 08 | `parameters` | 列出、读取和设置控制参数 | 默认只读，写入受控制权限制 |
| 09 | `diagnostics` | 控制周期、CAN、内存和驱动状态 | 只读 |
| 10 | `monitor` | 控制器状态、关节、链路质量和诊断事件 | 只读 |
| 11 | `movej_offset` | 单关节转动后返回，默认 J7 增加 0.2 rad | **机械臂运动** |
| 12 | `movep_offset` | 工具沿 z 轴直线上移后返回，默认 2 cm | **机械臂运动** |
| 13 | `rt_cartesian_stream` | 以 100 Hz 调用 `servep`，按余弦曲线上移后返回，默认 1 cm | **机械臂运动** |
| 14 | `compliance_modes` | 控制板本地重力补偿、阻抗或导纳 | 使能机械臂，可手动推动 |
| 15 | `stop_resume` | 受控停止后调用 `resume()` | 使能机械臂，保持原位 |
| 16 | `gripper` | 单独使能 J8，移动后返回 | **夹爪运动**，结束后仍使能 |
| 17 | `record` | 将 1 kHz 遥测、命令和事件记录为 CSV | 只读 |
| 18 | `tool_info` | 无需注册遥测即可查询生效 TCP、质量、质心和 Flash 状态 | 只读 |
| 19 | `tool_library` | 查询生效及已保存工具，新增、编辑、改名、切换或删除工具 | 默认只读，修改需要 `--write` |

## IP 以外的参数

| 编号 | C++ 位置参数 | Python 选项 |
| --- | --- | --- |
| 08 | `[IP [NAME VALUE]]` | `--set NAME VALUE` |
| 10 | `[IP [SECONDS]]` | `--seconds` |
| 11 | `[IP [JOINT DELTA]]` | `--joint`、`--delta`、`--tolerance` |
| 12 | `[IP [DZ]]` | `--dz`、`--speed`、`--tolerance` |
| 13 | `[IP [DZ SECONDS]]` | `--dz`、`--seconds` |
| 14 | `[IP [MODE SECONDS]]` | `--mode`、`--seconds` |
| 16 | `[IP [POSITION SPEED FORCE]]` | `--position`、`--speed`、`--force` |
| 17 | `[IP [DIRECTORY SECONDS]]` | `--directory`、`--seconds` |
| 18 | `[IP]` | `--export FILE` 为 ROS 2 新建工具档案 JSON 文件 |
| 19 | `IP --write add NAME KG`、`update NAME KG`、`rename NAME NEW`、`switch NAME`、`remove NAME` | `--write` 搭配 `--add`、`--update`、`--rename`、`--switch` 或 `--remove` 之一。工具参数使用 `--mass-kg`、`--com-m`、`--tcp-m` 和 `--rpy-rad` |

示例 19 保持驱动的使能状态不变。[编辑或切换工具](api.zh-CN.md#工具管理)前请关闭控制板的工具编辑页。负载辨识和 TCP 标定在控制板屏幕上进行。

示例 14 支持 `gravity-free`、`gravity-lock`、`joint-impedance`、`cartesian-impedance`（默认）、`joint-admittance`、`cartesian-admittance`。进入导纳模式前每个关节都必须距离限位至少 0.03 rad。J2 和 J4 的下限为 0，折叠位姿下请先确认这两个关节的余量。示例 11 结束后会返回起点。

在其他端口上运行 C++ 回环测试时，可设置 `INFRABOT_EXAMPLE_COMMAND_PORT` 和 `INFRABOT_EXAMPLE_TELEMETRY_PORT`。
