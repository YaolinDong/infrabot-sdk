# Manage tools with the SDK

English · [简体中文](tools.zh-CN.md) · [SDK guides](README.md)

Identify the payload and calibrate TCP position and orientation on the controller screen. Save the profile there, then use the SDK to inspect, edit or select it. The library has eight custom slots and one read-only bare flange named `Flange`.

## Read the calibration result

[Example 18](../examples/python/18_tool_info.py) queries the applied tool on the command port. It does not register for telemetry, send a heartbeat or command motion.

```bash
python examples/python/18_tool_info.py --ip 192.168.0.50
```

With an existing `robot` connection, compare the applied and saved revisions.

```python
from infrabot import Tool

tools = Tool(robot)
print(tools.list())

active = tools.params()
print(active.name, active.revision, active.mass_kg, active.com_m)
print(active.tcp_m, active.rpy_rad)

if tools.exist(active.name):
    saved = tools.params(active.name)
    print(saved.id, saved.revision, saved.active)
```

- `params()` reads the applied revision. `params(name)` reads a saved profile. The same slot can hold a newer revision. A rename can leave the old name in the applied snapshot.
- Mass is in kilograms. The center of mass and TCP position are expressed in metres in the flange frame. Roll, pitch and yaw are in radians, with rotation order Rz(yaw) Ry(pitch) Rx(roll).
- Unsaved drafts are visible only on the controller. Reading configurable tools requires `CAP_TOOL`. Editing and switching also require `CAP_TOOL_CONTROL`.

## Add, edit and switch

Close the controller's tool editor. All drives must be disabled or the arm must be stationary in IDLE hold. These calls block, so keep them outside the real-time loop. Names accept 1–13 ASCII letters, digits, spaces, underscores or hyphens. Leading and trailing spaces are rejected. `Flange` is reserved.

Use verified values for `measured_kg`, `com_m`, `tcp_m` and `rpy_rad` from the actual tool.

```python
from infrabot import CAP_TOOL_CONTROL, ToolParams

if not robot.info().capabilities & CAP_TOOL_CONTROL:
    raise RuntimeError("Tool library writes require CAP_TOOL_CONTROL")

name = "Gripper"
if not tools.exist(name):
    p = ToolParams(mass_kg=measured_kg, com_m=com_m, tcp_m=tcp_m, rpy_rad=rpy_rad)
    saved = tools.add(name, p)
else:
    p = tools.params(name)
    p.mass_kg = measured_kg
    saved = tools.update(name, p)
print(saved.name, saved.revision, saved.flash_pending, saved.flash_failed)
```

`update()` replaces all parameters. For partial edits, read the saved revision first and keep the unchanged fields. Assign whole vectors in Python. The SDK and controller reject stale revisions. If a request times out, read back the library before retrying.

**Saving and applying are separate operations.** After checking the profile against the mounted tool, call `tools.switch(name)` to apply the saved revision. The C++ equivalent is `switch_tool()`. Read the applied profile again and refresh the startup snapshot if using ROS 2.

- `tools.rename(old, new)` preserves the parameters. `tools.remove(name)` deletes only an inactive tool.
- Edits take effect in RAM first. The controller writes flash once every drive is disabled. Before removing power, check that `tools.params().flash_pending` and `flash_failed` are both `False`.
- `Robot.forward(q)` returns the bare flange pose. `Robot.forward_tcp(q, active)` uses a tool snapshot. After entering a PC Cartesian mode, use `robot.cartesian_hold()` for the initial target.

## Example 19

The [Python](../examples/python/19_tool_library.py) and [C++](../examples/cpp/19_tool_library.cpp) versions list the applied and saved profiles by default. They register for telemetry, so close other control clients first. Changes require `--write`. Python supports `--add`, `--update`, `--rename`, `--switch` and `--remove`. See `--help` for the parameter format.

```bash
python examples/python/19_tool_library.py --ip 192.168.0.50
python examples/python/19_tool_library.py --help
```
