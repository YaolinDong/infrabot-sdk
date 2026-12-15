# Robot 接口

[English](api.md) · 简体中文 · [SDK 文档目录](README.zh-CN.md)

每台控制板创建一个 `infrabot::Robot` 对象，Python 对应 `infrabot.Robot`。默认 IP 为 `192.168.0.50`，命令端口为 5001，遥测端口为 5000。构造函数仅配置本地对象，`connect` 执行握手并启动接收和服务线程。只做监控时，连接前先调用 `set_heartbeat(false)`（Python 传 `False`）。连接仍会注册遥测接收端，控制板会向注册端发送遥测。

[完整 API 参考](https://yaolindong.github.io/infrabot-sdk/) · [本地构建参考文档](reference/README.zh-CN.md) · [C++ 声明](../include/infrabot/robot.hpp) · [Python 签名](../python/infrabot/infrabot_native.pyi)

## 调用时序

| 类别 | 常用调用 | 使用场景 |
| --- | --- | --- |
| RT | `state`、`servej`、`servep`、底层的 `send_command`、`send_joint_stream`、`send_cartesian_stream` | 周期性目标循环。成功时读取快照、发布目标或发送报文，不等待固件应答。 |
| Non-blocking | `info`、`link_stats`、`fault_log`、`hold_command`、`cartesian_hold`、`submit_movej`、`submit_movep`、`motion`、`joint_stream_stats` | 监控和任务管理。无需等待运动完成，调用本身仍可能加锁、复制数据或分配内存。 |
| Blocking | `connect`、`disconnect`、`set_motor_profile`、`servo_on`、`switch_mode`、`movej`、`movep`、`wait_motion`、维护、工具查询、参数和日志下载 | 初始化、操作员交互和退出清理。可能等待对端、磁盘读写或工作线程。 |

1 kHz 循环只调用标有 `[RT]` 的接口。操作系统调度和 UDP 传输仍会影响实际时序，详见[实时指令流](realtime.zh-CN.md)。C++ 通常通过返回值和错误字符串报告错误，阻塞式运动还要检查结果码。Python 遇到 SDK 错误会抛出 `RuntimeError`，运动结果的 `result` 字段表示控制器执行结果。

## 读取状态

- `info()` 包含协议与固件版本、能力位和驱动范围。`state().connected` 表示连接已打开。请结合 `telemetry_age_ms`、各驱动反馈的时间间隔、序列号和时间戳判断数据是否新鲜。
- `joints.host_time_us` 是主机收到该帧时的单调时钟时间，重复读取同一帧时不会改变。`joints.feedback_age_ms[i]` 表示距第 i 个驱动反馈计数器上次变化的时间，尚无反馈时为 `UINT32_MAX`。新到达的网口报文仍可能携带旧的驱动反馈。
- 遥测超时或数据源重启后，接收线程重新同步并更新 `telemetry_epoch`。正常接收期间会丢弃重复帧和乱序帧。原生关节发送线程检测到该值改变时会请求受控停止。
- 关节状态数组按 J1–J7、J8 排列，机械臂命令数组只含七个元素。位置单位为 rad，速度为 rad/s，力矩为 N·m。工具位姿由基座坐标系中的 XYZ（m）和按行排列的 3×3 旋转矩阵组成。
- `link_stats()` 返回主机端丢包与间隔统计，在控制器支持时还包含板端链路与周期计数。`fault_log()` 保存近期驱动、停止和自检事件。参见[协议字段](protocol.zh-CN.md)。

## 工具坐标系

在控制板屏幕上完成负载辨识和 TCP 标定。SDK 按国际单位制读写工具档案。质心和 TCP 位置以 `Link_flange` 为参考。RPY 的单位为 rad，旋转顺序为 Rz(yaw) Ry(pitch) Rx(roll)。位姿共 12 个数，前三个是 XYZ（m），后九个是逐行展开的旋转矩阵。

| 调用 | 返回值或数据来源 |
| --- | --- |
| `Tool.read_active(ip)` | 通过命令端口独立查询一次，不注册遥测、不发心跳、不改变模式 |
| `Tool(robot).name()`、`params()` | 已有连接上的当前生效工具 |
| `list()`、`exist(name)`、`params(name)` | 裸法兰及已保存档案。列表按槽位顺序排列，草稿只在控制板上可见 |
| `Robot.forward(q)` | 基座到裸法兰的位姿 |
| `Robot.forward_tcp(q, p)` | 使用给定工具快照计算基座到 TCP 的位姿 |
| `p.to_tcp(flange)`、`p.to_flange(tcp)` | 叠加工具变换，或在法兰逆解前移除工具变换 |
| `robot.cartesian_hold()` | 当前 RT 或 NRT 笛卡尔会话的初始 TCP 目标，以基座为参考 |

工具查询会阻塞，应放在实时循环外。一次回复同时包含生效档案和已保存工具库。同一 ID 对应的两个修订号可能不同。`flash_pending` 和 `flash_failed` 表示整个工具库的保存状态。切换工具或重新连接后应重新查询。每次进入笛卡尔模式时，SDK 都会重新获取快照。

```cpp
// robot 是已经连接的 infrabot::Robot。
infrabot::Tool tools(robot);
infrabot::ToolParams active;
std::string error;
if (!tools.params(active, error)) throw std::runtime_error(error);
const std::array<float, 7> q{};  // 离线计算七轴零位的 TCP 位姿。
const auto pose = infrabot::Robot::forward_tcp(q, active);
```

### 工具管理

使用已连接的 `Robot`，并确认固件同时支持 `CAP_TOOL` 和 `CAP_TOOL_CONTROL`。先关闭触摸屏上的工具编辑页。下面的调用会阻塞，控制器每次只处理一个操作。参见[工具管理指南](tools.zh-CN.md)和[示例 19](../examples/python/19_tool_library.py)。

| Python | C++ | 效果 |
| --- | --- | --- |
| `add(name, p)` | `add(name, p, saved, error)` | 存入空闲槽位 |
| `update(name, p)` | `update(name, p, saved, error)` | 保留名称并替换全部工具参数 |
| `rename(old, new)` | `rename(old, new, saved, error)` | 保留所有工具参数，只更改名称 |
| `switch(name)` | `switch_tool(name, applied, error)` | 应用已保存的修订版或裸法兰 `Flange` |
| `remove(name)` | `remove(name, applied, error)` | 删除未启用的工具并返回当前生效工具 |

名称可包含 1～13 个 ASCII 字母、数字、空格、下划线或连字符，首尾不能有空格。`Flange` 是保留名。新建时用 `ToolParams()`。修改时先按名称读出已保存的修订版，Python 中的向量字段需要整体赋值。SDK 会拒绝过期修订版，控制器还会检查从获取快照到执行操作期间是否发生了变化。

写入或切换时，要求驱动全部失能，或机械臂静止并处于 IDLE 保持。请核对返回的记录。修改先写入 RAM，待**全部驱动失能**后检查 `tool.params().flash_pending` 和 `flash_failed`。通信出错时先读回工具库，再决定是否重试。重新进入运动模式前，确认生效工具的名称和修订号。若使用 ROS 2，请同步刷新工具快照。

在控制板上保存后，用 `params(name)` 查看质量、质心和 TCP 变换。与 `params()` 的 ID 和修订号对比即可判断该版本是否生效。

### 笛卡尔模式兼容性

| 控制器 | SDK 0.2.3 进入 PC 笛卡尔模式时的行为 |
| --- | --- |
| 协议 1.2，支持 `INFRABOT_CAP_TOOL` | 查询生效 TCP 并在进入模式时核对坐标系校验值。数据未知或变换已改变时拒绝进入 |
| V2 握手明确报告的官方 v0.1.0～v0.1.2 或 v0.2.0 | 使用已知的固定裸法兰 |
| v0.3.0、仅支持 V1 握手或其他缺少该能力位的未知版本 | 无法确认生效 TCP，拒绝进入 |

使用 `switch_mode()` 切换到 PC 笛卡尔模式。直接调用维护接口无法建立笛卡尔会话。固件启用坐标系校验时，旧客户端仅在 TCP 与法兰完全重合时才能进入。参见[工具快照报文](protocol.zh-CN.md#工具快照)。

## 驱动与模式切换

1. 握手后等待新鲜遥测。涉及使能的示例最多等 500 ms，要求样本时间不超过 100 ms，超时则退出。在 IDLE 且全部驱动失能时选择电机模式，检查自检结果。零位标定需另行明确执行。
2. 用 `MotorGroup::Arm` 使能 J1–J7，夹爪独立使能。机械臂静止、反馈新鲜后，从 IDLE 进入所需模式。
3. RT 关节模式以 `hold_command()` 初始化目标，RT 笛卡尔模式以 `cartesian_hold()` 初始化目标。负载可能使保持指令与实测位置产生差异。NRT 模式可以提交目标或调用阻塞式运动，SDK 会维持会话并报告完成情况。切换控制类别前先返回 IDLE。
4. 在支持受控停止的固件上，`stop()` 制动后保持使能。`servo_off()` 会撤去驱动力矩，调用前先支撑负载。`cancel_motion()` 取消 NRT 运动，旧接口 `cancel()` 会请求立即失能相应驱动组。`resume()` 需要固件支持，从保持状态重新进入被中断的模式。

由主机控制的 RT 或 NRT 指令流中断时，MCU 执行停止处理。本地柔顺控制应在连接仍有效时发出 STOP，再结束会话。切断驱动动力需要独立硬件急停。参见[关节、笛卡尔和柔顺控制示例](../examples/cpp)。

## 控制器参数

支持 `INFRABOT_CAP_PARAMETERS`（协议 1.1）的固件允许读写触摸屏上的重力补偿、阻抗和导纳参数。`list_parameters()` 逐项返回名称、单位、范围、默认值、变化速率、请求值和生效值。`get_parameter`、`set_parameter` 接受 ID 或名称。控制器按该参数的变化速率把生效值调整到请求值。参数只保存在 RAM 中，重启后恢复默认。所有电脑都可以读取，写入只允许当前控制电脑，或在没有电脑占用控制权时进行。

`gravity.*` 包含 FREE 阻尼和 LOCK 刚度，`imp.*` 包含关节及笛卡尔阻抗增益和附加关节阻尼，`adm.*` 包含关节及笛卡尔导纳参数。`adm.bias_learning` 为 0 或 1 的开关，立即生效。

这些调用最多尝试三次，每次等待 200 ms，请放在 1 kHz 循环外。C++ 失败时返回 `false` 并提供错误信息，Python 会抛出 `RuntimeError`。参见 [Python 示例](../examples/python/08_parameters.py)和 [C++ 示例](../examples/cpp/08_parameters.cpp)。

## 诊断

支持 `INFRABOT_CAP_DIAGNOSTICS` 的固件可通过 `diagnostics()` 返回控制器快照。内容包括最近一秒的控制周期数、漏周期数、最长周期、CAN 收发帧数及发送错误、接收和拒绝的命令数、遥测包数。还包括启动以来的累计数据、CAN 错误计数、错误被动与总线关闭标志、FreeRTOS 当前和最低空闲堆、控制任务、状态任务及以太网任务的历史最小剩余栈、驱动状态、控制器状态和最近一次拒绝命令的原因。

任何电脑均可进行只读查询，查询不会取得控制权，但会阻塞等待回复。`infrabot/diagnostics.hpp` 提供将驱动、控制器状态和拒绝码转换为文本的函数。参见 [Python 示例](../examples/python/09_diagnostics.py)和 [C++ 示例](../examples/cpp/09_diagnostics.cpp)。

## 记录和取回日志

| 来源 | API | 数据 |
| --- | --- | --- |
| 实时 UDP 会话 | `start_recording(directory, …)` / `stop_recording()` | 指定目录下带时间戳的遥测、命令和事件 |
| 控制板串口 | `start_serial_log` / `stop_serial_log` | 从本机串口适配器读取的带时间戳文本，独立于 UDP |
| 板载 SDRAM | `download_mcu_log` | 通过 UDP 5003 获取本次启动以来的文本文件和遥测 CSV，需固件允许下载 |

在周期循环之外开始和结束记录。串口和 MCU 日志优先使用显式指定的目录，随后依次使用 `INFRABOT_LOG_DIR`、`$XDG_STATE_HOME/infrabot/log` 和 `~/.local/state/infrabot/log`。复位会清除 SDRAM 日志，排查故障时应在断电或重启前下载。参见 [Python 下载示例](../examples/python/07_download_mcu_log.py)。
