# 用 SDK 管理工具

[English](tools.md) · 简体中文 · [SDK 文档目录](README.zh-CN.md)

负载辨识、TCP 位置和方向标定都在 MCU 屏幕上完成。标定后，在控制板上保存工具档案，再用 SDK 读取、编辑或切换。工具库有 8 个自定义槽和一个只读裸法兰 `Flange`。

## 读取标定结果

仅需查看当前工具时，运行[示例 18](../examples/python/18_tool_info.py)。它使用命令端口，不注册遥测，不发心跳或运动指令。

```bash
python examples/python/18_tool_info.py --ip 192.168.0.50
```

在已有的 `robot` 连接上，可以同时查看生效版本和保存版本。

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

- `params()` 返回正在使用的版本。按名称调用 `params(name)` 返回工具库中保存的版本。即使槽号相同，两者的修订号也可能不同。改名后，生效版本可以继续使用旧名称。
- 质量单位为 kg，质心和 TCP 位置单位为 m，均以法兰为参考。朝向为 roll、pitch、yaw，单位为 rad，旋转顺序为 Rz(yaw) Ry(pitch) Rx(roll)。
- 新建或编辑中的屏幕草稿仅在本机可见。固件支持 `CAP_TOOL` 才能读取可配置的工具档案。编辑和切换工具还需要 `CAP_TOOL_CONTROL`。

## 新增、编辑和切换

写入前关闭控制板的工具编辑页，确认驱动失能或七轴处于静止的 IDLE 保持状态。工具方法为阻塞调用，请放在实时控制循环之外。名称使用 1～13 个英文字母、数字、空格、下划线或连字符，首尾不能是空格。`Flange` 是保留名称。

以下示例中，`measured_kg`、`com_m`、`tcp_m` 和 `rpy_rad` 应来自当前工具经过核对的实际数据。

```python
from infrabot import CAP_TOOL_CONTROL, ToolParams

if not robot.info().capabilities & CAP_TOOL_CONTROL:
    raise RuntimeError("当前固件不支持工具库写入")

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

`update()` 会替换全部参数。只改部分字段时，先读已保存版本，保留其余字段。向量需要整体赋值。控制器和 SDK 会拒绝过期的修订号。写入超时时先读回确认，再决定是否重试。

**保存和切换是两个操作。** 核对工具与实物一致后，才调用 `tools.switch(name)` 启用已保存版本。C++ 中的对应方法是 `switch_tool()`。更换工具后请重新读取生效档案，使用 ROS 2 时同步刷新启动时的工具快照。

- `tools.rename(old, new)` 保留原档案参数。只能用 `tools.remove(name)` 删除未启用的工具。
- 修改首先保存在 RAM 中，全部驱动失能后才写 Flash。断电前用 `tools.params()` 检查 `flash_pending` 和 `flash_failed` 都是 `False`。
- `Robot.forward(q)` 给出裸法兰位姿。已知工具时用 `Robot.forward_tcp(q, active)` 计算 TCP 位姿。进入 PC 笛卡尔模式后，使用 `robot.cartesian_hold()` 获取起始目标。

## 示例 19

[Python](../examples/python/19_tool_library.py) 和 [C++](../examples/cpp/19_tool_library.cpp) 默认列出当前工具与已保存的档案。它们会注册遥测，运行前请退出其他控制程序。修改操作需要显式传入 `--write`。Python 支持 `--add`、`--update`、`--rename`、`--switch` 和 `--remove`，参数格式见 `--help`。

```bash
python examples/python/19_tool_library.py --ip 192.168.0.50
python examples/python/19_tool_library.py --help
```
