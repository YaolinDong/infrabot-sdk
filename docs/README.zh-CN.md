# InfraBot SDK 使用指南

[English](README.md) · 简体中文

第一次使用请先看[安装与连接](../README.zh-CN.md#安装)。要查询类、函数和数据类型，请打开 [API 参考](https://yaolindong.github.io/infrabot-sdk/)，在页首选择「简体中文」及 C++ 或 Python。

| 想做什么 | 阅读哪份文档 |
| --- | --- |
| 建立连接、读取反馈、选择控制模式和停止 | [Robot 接口](api.zh-CN.md) |
| 选择示例，确认哪些程序会使能驱动或产生运动 | [C++ 和 Python 示例](examples.zh-CN.md) |
| 核对当前 TCP、保存档案和切换工具 | [工具管理](tools.zh-CN.md) |
| 配置周期发送线程并测量实时性 | [实时指令流](realtime.zh-CN.md) |
| 核对版本兼容性、能力位和报文格式 | [UDP 协议](protocol.zh-CN.md) |
| 验证签名，通过网口或 SWD 安装固件 | [固件升级](firmware-update.zh-CN.md) |
| 在没有源码的 Linux 主机上使用解压后的工具包 | [独立升级工具包](update-kit.zh-CN.md) |
| 构建、翻译 API 参考并发布到 Pages | [参考文档构建指南](reference/README.zh-CN.md) |

只想查看当前工具时，可先用[示例 18](../examples/python/18_tool_info.py)。它会保留已有的遥测接收端。在控制电脑上同时运行其他程序前，请阅读[示例说明](examples.zh-CN.md)。
