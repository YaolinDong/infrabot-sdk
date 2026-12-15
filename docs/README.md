# InfraBot SDK guides

English · [简体中文](README.zh-CN.md)

Start with [installation and the first connection](../README.md#install). For a complete list of classes, functions and types, open the [API reference](https://yaolindong.github.io/infrabot-sdk/) and select C++ or Python.

| Task | Guide |
| --- | --- |
| Connect, read feedback, choose a mode and stop | [Robot API](api.md) |
| Choose an example and check which drives it enables | [C++ and Python examples](examples.md) |
| Inspect the current TCP, save profiles and switch tools | [Tool management](tools.md) |
| Set up a periodic sender and measure timing | [Real-time streaming](realtime.md) |
| Check compatibility, capability bits and packet formats | [UDP protocol](protocol.md) |
| Verify a signed release and update over Ethernet or SWD | [Firmware updates](firmware-update.md) |
| Update from an extracted Linux kit without a source checkout | [Standalone update kit](update-kit.md) |
| Build and translate the API reference and publish it to Pages | [Reference build guide](reference/README.md) |

For a first read-only check of the applied tool, use [example 18](../examples/python/18_tool_info.py). It leaves the existing telemetry receiver in place. See the [examples guide](examples.md) before running a second client on a controlling PC.
