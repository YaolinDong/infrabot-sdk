# Examples

English · [简体中文](examples.zh-CN.md) · [SDK guides](README.md)

Every example exists in C++ (`examples/cpp`, built with `-DINFRABOT_BUILD_EXAMPLES=ON`) and Python (`examples/python`). C++ takes the controller IP as the first argument; Python takes `--ip`. The default IP is `192.168.0.50`. `ctest` runs all of them on a loopback board (`python_examples_loopback`), except the C++ `07`, which needs the fixed log port of a real board.

Read-only examples send no heartbeat and enable nothing. Example 18 uses only the command port. The other examples that call `Robot.connect()` register for telemetry. Running one on the controlling PC can take feedback away from the existing program. Use a separate PC for monitoring or share the existing Robot object.

Examples 12 and 13 check the active tool before enabling. They use `cartesian_hold()` for the initial TCP target. With firmware 0.3.0 the tool is unknown, so both examples stop before enabling. See [tool compatibility](api.md#tool-frames).

Before a motion example, clear the workspace, support the arm and have the independent hardware emergency stop at hand. The arm examples finish in enabled IDLE hold. Disable the arm from the touchscreen or with `servo_off` when done.

## Choose an example

| # | Name | What it shows | Drives |
| --- | --- | --- | --- |
| 01 | `connect_info` | Handshake, product and firmware | read only |
| 02 | `enable_hold` | Profile, self-check, enable, hold 1 s | enables the arm, does not move |
| 03 | `movej` | NRT joint move to the held pose | enables the arm, does not move |
| 04 | `rt_joint_stream_1khz` | Native 1 kHz joint stream at the held pose | enables the arm, does not move |
| 05 | `gravity_compensation` | Local GRAVITY_LOCK for 1 s | enables the arm |
| 06 | `joint_impedance` | Local joint impedance for 1 s | enables the arm |
| 07 | `download_mcu_log` | MCU run log (text and 10 s of telemetry) | read only |
| 08 | `parameters` | List, read and write controller parameters | read only; a write needs control |
| 09 | `diagnostics` | Loop timing, CAN, memory, drive states | read only |
| 10 | `monitor` | State, joints, link quality, fault log | read only |
| 11 | `movej_offset` | One joint out by a small angle and back (default J7 +0.2 rad) | **moves** |
| 12 | `movep_offset` | Tool up along z in a straight line and back (default 2 cm) | **moves** |
| 13 | `rt_cartesian_stream` | 100 Hz `servep` up and back on a cosine (default 1 cm) | **moves** |
| 14 | `compliance_modes` | Any local gravity, impedance or admittance mode | enables the arm, push it by hand |
| 15 | `stop_resume` | Controlled stop, then `resume()` | enables the arm, does not move |
| 16 | `gripper` | Enable only J8, move it and back | **moves the gripper**, leaves it enabled |
| 17 | `record` | 1 kHz telemetry, commands and events as CSV | read only |
| 18 | `tool_info` | Read the active TCP, mass, center of mass and flash status without registering for telemetry | read only |
| 19 | `tool_library` | List active and saved tools. Add, update, rename, switch or remove one tool | read only by default, writes require `--write` |

## Arguments beyond the IP address

| # | C++ | Python |
| --- | --- | --- |
| 08 | `[IP [NAME VALUE]]` | `--set NAME VALUE` |
| 10 | `[IP [SECONDS]]` | `--seconds` |
| 11 | `[IP [JOINT DELTA]]` | `--joint`, `--delta`, `--tolerance` |
| 12 | `[IP [DZ]]` | `--dz`, `--speed`, `--tolerance` |
| 13 | `[IP [DZ SECONDS]]` | `--dz`, `--seconds` |
| 14 | `[IP [MODE SECONDS]]` | `--mode`, `--seconds` |
| 16 | `[IP [POSITION SPEED FORCE]]` | `--position`, `--speed`, `--force` |
| 17 | `[IP [DIRECTORY SECONDS]]` | `--directory`, `--seconds` |
| 18 | `[IP]` | `--export FILE` creates a new tool profile JSON for ROS 2 |
| 19 | `IP --write add NAME KG`, `update NAME KG`, `rename NAME NEW`, `switch NAME`, `remove NAME` | `--write` with one of `--add`, `--update`, `--rename`, `--switch` or `--remove`. Geometry uses `--mass-kg`, `--com-m`, `--tcp-m`, `--rpy-rad` |

Example 19 leaves drive power unchanged. Close the LCD editor before [editing or switching tools](api.md#tool-management). Run calibration on the controller screen.

`14` modes: `gravity-free`, `gravity-lock`, `joint-impedance`, `cartesian-impedance` (default), `joint-admittance`, `cartesian-admittance`. The admittance modes start only with every joint at least 0.03 rad inside its limit. J2 and J4 have a lower limit of 0. Check both margins before starting from a folded pose. Example 11 returns to its starting position.

To run the C++ examples against a loopback board on other ports, set `INFRABOT_EXAMPLE_COMMAND_PORT` and `INFRABOT_EXAMPLE_TELEMETRY_PORT`.
