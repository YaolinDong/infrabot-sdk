# 在主机上发送 1 kHz 实时指令

[English](realtime.md) · 简体中文 · [SDK 文档目录](README.zh-CN.md)

在 `RtJoint` 模式中，每次调用 `servej` 可以发送一个关节目标，也可以让 SDK 的原生线程定时发送。在 `RtCartesian` 模式中，由主机程序按期调用 `servep`。两种模式都建议以 1 ms 为周期。当前 MCU 会监控所需指令流，连续 100 ms 没有指令会触发停止逻辑。选取发送频率时应给调度延迟留出余量。参见 [C++ 示例 04](../examples/cpp/04_rt_joint_stream_1khz.cpp)。

## 原生关节发送线程

1. 选择 MIT 电机模式，使能 J1–J7，确认 v3 反馈新鲜后进入 `RtJoint`。
2. 用 `hold_command()` 的前七个元素初始化 `JointCommand.position`。带载时保持指令可能与实测角度不同。
3. 调用 `start_joint_stream`，让原生线程以 `transmit_hz` 周期发送。默认 1000 Hz，可选 100～1000 Hz。
4. 后续调用 `servej` 会更新目标，并刷新上层指令超时计时器。[Python 示例 04](../examples/python/04_rt_joint_stream_1khz.py) 以 100 Hz 更新保持目标，由原生线程以 1 kHz 发送。

`command_timeout_ms` 和 `feedback_timeout_ms` 默认都是 100 ms。指令或反馈超时、遥测源重启、驱动故障都可能使发送线程停止并请求受控停止。重启前先检查 `joint_stream_stats().fault`。`stop_joint_stream()` 结束原生发送线程，`stop()` 请求机械臂受控停止。

## Linux 调度

对主机唤醒延迟有较高要求时，可以使用 PREEMPT_RT 内核。用 `uname -r` 确认实际运行的内核。若系统提供 `/sys/kernel/realtime`，实时内核应返回 `1`。从进程允许使用的在线 CPU 中选择一个，用 `ulimit -r` 查看 FIFO 优先级上限。

下例要求主机允许实时调度并可用 CPU 3。它将示例进程绑定到 CPU 3，以 FIFO 优先级 50 运行。**该程序会使能机械臂。** 运行前请清空工作空间，并确认独立硬件急停可用。

```bash
taskset -c 3 chrt -f 50 ./build/04_rt_joint_stream_1khz 192.168.0.50
```

程序新建的线程通常继承进程的调度设置。如果应用将控制、接收和日志写入分配给不同线程，建议分别设置亲和性和优先级，为网络协议栈和磁盘写入留出 CPU 时间。C++ 示例的位置参数是控制板 IP，Python 示例使用 `--ip`。

## 验证实时性

- 在同一个测量窗口内比较 `joint_stream_stats().sent` 和 `skipped_deadlines`。发送线程跳过已错过的时刻，避免集中补发过期目标。
- 记录 `state().telemetry_age_ms` 和 `link_stats().rx_interval_max_us`。若 `mcu_valid` 为真，再核对控制板的指令间隔、抖动、控制周期遗漏和 CAN 错误。
- 自行编写周期循环时，使用单调时钟和绝对截止时间。将文件读写、终端输出、Python 回调、固件维护和阻塞式 SDK 调用放在周期循环之外。按实际 CPU 和网络负载测量。
