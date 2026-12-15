# Robot API

English · [简体中文](api.zh-CN.md) · [SDK guides](README.md)

Create one `infrabot::Robot` (Python `infrabot.Robot`) per controller. Defaults are `192.168.0.50` and command/telemetry ports 5001/5000. The constructor configures the local object. `connect` performs discovery and starts the receiver and service threads. For a monitoring session call `set_heartbeat(false)` before connecting. The board routes telemetry to the registered receiver. [API reference](https://yaolindong.github.io/infrabot-sdk/) for every function and type ([build it locally](reference/README.md)) · [Public C++ declarations](../include/infrabot/robot.hpp) · [Python signatures](../python/infrabot/infrabot_native.pyi)

## Timing

| Class | Typical calls | Where to use it |
| --- | --- | --- |
| RT | `state`, `servej`, `servep`, low-level `send_command` / `send_joint_stream` / `send_cartesian_stream` | The periodic target loop. Successful calls use a snapshot, publish a target or send a datagram without waiting for a firmware reply. |
| Non-blocking | `info`, `link_stats`, `fault_log`, `hold_command`, `cartesian_hold`, `submit_movej`, `submit_movep`, `motion`, `joint_stream_stats` | Supervisory code. Returning without waiting for motion completion can still involve locks, copying or allocation. |
| Blocking | `connect`, `disconnect`, `set_motor_profile`, `servo_on`, `switch_mode`, `movej`, `movep`, `wait_motion`, maintenance, tool queries, parameters, log download | Setup, operator actions and teardown. These can wait for a peer, disk I/O or a worker thread. |

Use only `[RT]` calls in a 1 kHz loop. These labels describe API behavior; OS scheduling and UDP delivery still affect timing. See [real-time streaming](realtime.md). C++ reports most errors through a return value and an error string. Check both the result code and error for blocking moves. Python raises `RuntimeError` for SDK errors; a motion's `result` field reports the controller outcome.

## Read state

- `info()` contains protocol and firmware identity, capabilities and drive ranges. `state().connected` indicates an open connection. Use `telemetry_age_ms`, per-drive feedback age and sample sequence/timestamps for freshness.
- `joints.host_time_us` is the host's monotonic timestamp when the SDK received the sample. Reading it repeatedly gives the timestamp of that same packet. `joints.feedback_age_ms[i]` measures how long it has been since the individual drive's feedback counter advanced; it is `UINT32_MAX` before feedback is available. A new Ethernet packet can still carry old drive feedback.
- `telemetry_epoch` advances when the receiver resynchronizes after stale telemetry or a source restart. During a fresh sequence it discards duplicate and out-of-order samples. The native joint sender detects an epoch change and requests a controlled stop.
- The joint arrays contain J1–J7 followed by J8. Arm command arrays have seven elements. Positions are radians, velocities rad/s and torque N·m. A tool pose is base-frame XYZ in metres followed by a row-major 3×3 rotation matrix.
- `link_stats()` reports host loss/intervals and, when available, controller link and timing counters. `fault_log()` retains recent drive, stop and self-check events. [Protocol fields](protocol.md)

## Tool frames

Use the controller screen for payload identification and TCP calibration. The SDK reads or edits tool profiles in SI units. Tool positions and the center of mass are relative to `Link_flange`. RPY is in radians, with rotation Rz(yaw) Ry(pitch) Rx(roll). The SDK represents poses as XYZ in metres followed by the nine entries of a row-major rotation matrix.

| Call | Frame or source |
| --- | --- |
| `Tool.read_active(ip)` | One independent command-port query. No telemetry registration, heartbeat or mode change |
| `Tool(robot).name()`, `params()` | The applied tool on an existing connection |
| `list()`, `exist(name)`, `params(name)` | Flange and saved profiles in slot order. Only the LCD sees drafts |
| `Robot.forward(q)` | Base to bare flange |
| `Robot.forward_tcp(q, p)` | Base to TCP for the supplied snapshot |
| `p.to_tcp(flange)`, `p.to_flange(tcp)` | Compose the tool transform or remove it before flange IK |
| `robot.cartesian_hold()` | Initial base-to-TCP target for the current RT or NRT Cartesian session |

Tool queries block. Use them outside the real-time loop. One reply carries the applied revision and the saved library. They may differ even when their IDs match. `flash_pending` and `flash_failed` refer to the library. Re-read after changing tools or reconnecting. Cartesian mode entry always obtains its own snapshot.

```cpp
// With a connected infrabot::Robot named robot.
infrabot::Tool tools(robot);
infrabot::ToolParams active;
std::string error;
if (!tools.params(active, error)) throw std::runtime_error(error);
const std::array<float, 7> q{};  // Evaluate the zero pose offline.
const auto pose = infrabot::Robot::forward_tcp(q, active);
```

### Tool management

Use a connected `Robot` with the `CAP_TOOL_CONTROL` bit in addition to `CAP_TOOL`. Close the LCD tool editor. Keep these blocking calls outside the real-time loop. The controller services one operation at a time. [Library example](../examples/python/19_tool_library.py) · [Tool management guide](tools.md)

| Python | C++ | Effect |
| --- | --- | --- |
| `add(name, p)` | `add(name, p, saved, error)` | Store in a free slot |
| `update(name, p)` | `update(name, p, saved, error)` | Replace the complete geometry, preserving the name |
| `rename(old, new)` | `rename(old, new, saved, error)` | Keep all geometry |
| `switch(name)` | `switch_tool(name, applied, error)` | Apply the saved revision or the bare `Flange` |
| `remove(name)` | `remove(name, applied, error)` | Delete an inactive tool and report the applied tool |

Names use 1–13 ASCII letters, digits, spaces, underscores or hyphens with no leading or trailing spaces. `Flange` is reserved. Use `ToolParams()` for a new tool. For edits, read the saved revision by name first. Assign whole vectors in Python. A stale source revision is refused. The controller also checks for changes between the snapshot and execution.

Writes and switching require disabled drives or a stationary IDLE hold. Review the returned record. RAM changes can precede flash writes. Check `tool.params().flash_pending` and `flash_failed` after **all** drives are disabled. On a communication error, re-read the library before retrying. Re-enter motion modes only after checking the applied name and revision. Refresh any ROS 2 tool snapshot after a change.

After saving a profile on the controller, read `params(name)` to inspect its mass, center of mass and TCP transform. Compare the ID and revision with `params()` to determine whether that saved profile is active.

### Cartesian compatibility

| Controller | PC Cartesian behavior in SDK 0.2.2 |
| --- | --- |
| Protocol 1.2 with `INFRABOT_CAP_TOOL` | Query the active TCP and verify its frame key at entry. Refuse unknown data or a changed transform |
| Stock v0.1.0–v0.1.2 or v0.2.0 reporting the exact version via V2 | Use the known fixed flange locally |
| v0.3.0, V1-only discovery, or an unrecognized build without the capability | Refuse Cartesian entry. The active TCP cannot be established |

Use `switch_mode()` for PC Cartesian transitions. Direct maintenance calls cannot establish a Cartesian session. An old client on firmware with the frame check can enter only when the TCP coincides with the flange. [Wire fields](protocol.md#tool-snapshot)

## Drive lifecycle

1. Wait for fresh drive telemetry after the info handshake. The enabling examples wait up to 500 ms for a sample at most 100 ms old and exit on timeout. With drives disabled in IDLE, select the motor profile and check the self-check result. Zero calibration is a separate deliberate operation.
2. Enable `MotorGroup::Arm` for J1–J7; the gripper group is independent. Enter the required control mode from IDLE with fresh feedback and a stationary arm.
3. Seed RT joint targets from `hold_command()` and RT Cartesian targets from `cartesian_hold()`. The held command can differ from the measured position under load. In NRT, submit a goal or use a blocking move. The SDK maintains the session and reports completion. Return through IDLE before changing active control families.
4. On firmware with controlled-stop support, `stop()` brakes to enabled hold. `servo_off()` removes drive torque; support the load first. `cancel_motion()` cancels an NRT move, while the older `cancel()` API requests immediate group disable. `resume()` requires firmware support and re-enters the interrupted mode from hold.

For host-controlled RT/NRT motion, a lost required stream triggers the MCU's stop supervisor. For a local compliance mode, issue STOP while connected before ending the session. Use an independent hardware emergency stop for drive-power isolation. [Joint, Cartesian and compliance examples](../examples/cpp)

## Controller parameters

Firmware with `INFRABOT_CAP_PARAMETERS` (protocol 1.1) exposes the gravity, impedance and admittance settings that the touchscreen sliders change. `list_parameters()` returns every parameter with its name, unit, range, default, slew rate and its requested and applied value, so the SDK needs no table of its own. `get_parameter` and `set_parameter` take an id or a name. `set_parameter` stores the requested value and the controller slews its applied value toward it at the parameter rate, so a write never steps a gain. Values are RAM only and return to their defaults at reboot. Reading is open to any PC; writing needs the PC that controls the arm, or no controlling PC, and is otherwise refused.

Names start with the group: `gravity.*` (FREE damping and LOCK stiffness), `imp.*` (joint and Cartesian impedance gains and the extra joint damping) and `adm.*` (joint and Cartesian admittance). `adm.bias_learning` is a switch that takes the value 0 or 1 and acts at once.

These calls block for the reply (three tries of 200 ms at most) and do not belong in a 1 kHz loop. C++ returns `false` with an error; Python raises `RuntimeError`. [Python example](../examples/python/08_parameters.py), [C++ example](../examples/cpp/08_parameters.cpp)

## Diagnostics

Firmware with `INFRABOT_CAP_DIAGNOSTICS` answers `diagnostics()` with one snapshot of the controller: the last one-second window of the status task (control ticks, missed ticks, longest control period, CAN frames sent and received, CAN send errors, command datagrams accepted and rejected, telemetry packets), totals since boot, the CAN error counters and error-passive and bus-off flags, free FreeRTOS heap now and its lowest value, the least free stack ever of the control, status and Ethernet tasks, and the drive states, controller status and reason of the last rejected command. The query is read only and open to any PC; it never takes control of the arm. It blocks for the reply like the parameter calls. `infrabot/diagnostics.hpp` turns the drive, status and rejection codes into text. [Python example](../examples/python/09_diagnostics.py), [C++ example](../examples/cpp/09_diagnostics.cpp)

## Record and retrieve logs

| Source | API | Data |
| --- | --- | --- |
| Live UDP session | `start_recording(directory, …)` / `stop_recording()` | Timestamped telemetry, commands and events under the requested directory |
| Controller UART | `start_serial_log` / `stop_serial_log` | Timestamped text from the local serial adapter, independent of UDP |
| Board SDRAM | `download_mcu_log` | A text file and telemetry CSV from the current boot, over UDP 5003; firmware must permit the download |

Start and finish logging outside the periodic loop. For the serial and MCU logs, an explicit directory takes precedence over `INFRABOT_LOG_DIR`, then `$XDG_STATE_HOME/infrabot/log` and `~/.local/state/infrabot/log`. A board reset clears the SDRAM log. Read it before cycling power when investigating a fault. [Python download example](../examples/python/07_download_mcu_log.py)
