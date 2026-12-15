# 构建 API 参考文档

[English](README.md) · 简体中文 · [SDK 文档目录](../README.zh-CN.md)

[Doxygen](https://www.doxygen.nl) 根据当前源码生成参考文档。构建脚本从 `CMakeLists.txt` 读取版本号，每个版本输出四套页面。

```text
build/api-doxygen/en/<version>/cpp/       英文 C++ API
build/api-doxygen/en/<version>/python/    英文 Python API
build/api-doxygen/zh/<version>/cpp/       中文 C++ API
build/api-doxygen/zh/<version>/python/    中文 Python API
build/api-doxygen/index.html              跳转到英文 C++ 首页
```

每页都可以在 C++ 和 Python 之间切换，也可以在 English 和简体中文之间切换。目标站点有对应页面时保留当前页，否则打开该站点的首页。

## 文档来源

- **C++** 使用 `include/infrabot/*.hpp` 中的注释。Doxygen 生成首页、类、文件、示例、搜索和成员详情。
- **Python** 以 `python/infrabot/infrabot_native.pyi` 中的签名为准，文档字符串来自 `python/docs.hpp`。`pysource.py` 将类型存根转成 Doxygen 能读取的模块，按 `robot.hpp` 的顺序对 `Robot` 方法分组，并从 C++ 头文件提取枚举说明。构建后恢复 `list[float](7)` 等属性类型，避免 Doxygen 把它们误拆成名称和类型。
- **示例** 显示 `examples/` 下的完整程序，简介来自 `docs/examples.md` 的 “What it shows” 列。C++ 页面展示 `.cpp`，Python 页面展示 `.py`。
- **中文** C++ 页面在 Doxygen 生成后使用 `zh.json` 逐段替换，导航标签由 Doxygen 直接输出中文。Python 页面先翻译再交给 Doxygen，保留交叉引用。两种语言共用同一套接口定义。
- **首页** C++ 使用 `mainpage.md` 和 `mainpage.zh.md`，Python 使用 `mainpage.python.md` 和 `mainpage.python.zh.md`。

## 在本机构建

在 Ubuntu 上用 `sudo apt install doxygen` 安装 Doxygen。进入 SDK 仓库根目录并运行以下命令。

```bash
python3 -B docs/reference/doxygen_site.py --out build/api-doxygen
xdg-open build/api-doxygen/index.html
```

如果已经配置了 CMake 构建目录，也可以使用 `api_doxygen` 目标。以下命令将文档输出到 `build/api-doxygen/`。

```bash
cmake --build build --target api_doxygen
```

## 修改接口时同步文档

- 每个公开的 C++ 类、函数、字段和枚举值都要有注释。项目开启了 `WARN_IF_UNDOCUMENTED`，Doxygen 警告会使 CI 失败。
- 函数注释先标明时序类别，如 `[Blocking, 2 s]`、`[Non-blocking]` 或 `[RT]`。随后说明用途、调用前提、与相近接口的区别、调用前后的操作以及失败时的行为。
- 添加 Python 绑定时，在 `python/docs.hpp` 中编写文档字符串，再从 `python/bindings.cpp` 传入。`tests/test_python_docs.py` 对应的 CTest 测试 `python_docs` 会检查公开名称的文档是否齐全。
- 添加示例时，同步更新 `examples/`、[英文示例表](../examples.md)和[中文示例表](../examples.zh-CN.md)。
- 新增参考文档文本时，用英文原文作为键，把译文加入 `zh.json`。缺少翻译时，构建脚本会写出 `build/api-doxygen/missing.txt`。
- 修改绑定后，先编译 Python 扩展，再用下列命令重新生成类型存根。

  ```bash
  python -m pip install pybind11-stubgen==2.5.5
  PYTHONPATH=build/python python -m pybind11_stubgen infrabot.infrabot_native -o /tmp/stubs
  { printf '# SPDX-License-Identifier: Apache-2.0\n# Copyright (c) 2026 Yaolin Dong\n'
    sed 's/[ \t]*$//' /tmp/stubs/infrabot/infrabot_native.pyi; } > python/infrabot/infrabot_native.pyi
  ```

## 发布到 GitHub Pages

[API 文档工作流](../../.github/workflows/api-reference.yml)会检查拉取请求和推送到 `main` 的修改。发布标签 `vX.Y.Z` 必须与 `project(VERSION)` 一致。发布时，工作流会将中英文 C++、Python 文档归档到 `gh-pages` 分支，保留旧版本，并通过 GitHub Actions 部署完整站点。首页始终打开已发布的最高版本的英文 C++ 参考。

在 **Settings → Pages → Source** 选择 **GitHub Actions**。保留 `gh-pages` 分支作为文档归档。`github-pages` 环境应允许匹配 `v*` 的发布标签和手动发布所用的 `main` 分支。

重建某个版本时，重新运行相应标签的文档工作流。从 `main` 手动运行时，只有勾选 `publish` 才会部署。
