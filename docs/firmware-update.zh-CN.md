# 安装已签名的固件

[English](firmware-update.md) · 简体中文 · [SDK 文档目录](README.zh-CN.md)

本文适用于已安装 v2 A/B 引导程序、且板上公钥与固件签名匹配的 H7C 控制板。一个 `infrabot_firmware.ifw` 包含 A、B 两个槽位的应用镜像。空板首装、旧版引导程序迁移或更换发布者公钥，请先阅读固件仓库的[首装与恢复说明](https://github.com/YaolinDong/infrabot-firmware/blob/main/docs/flashing.md)。

请在 Linux 下进入 SDK 源码根目录执行命令。通过 pip 安装的 Python 包自带验签公钥，`flash-net` 和 `flash-swd` 启动脚本则随源码和[独立升级工具包](update-kit.zh-CN.md)提供。从源码运行需要 Python 3 和 OpenSSL 3。网口升级还需要 CMake、C++17 编译器和 OpenSSL 开发头文件。独立工具包已包含编译好的升级程序。

## 1. 下载并验签，暂不连接控制板

在[固件发布页](https://github.com/YaolinDong/infrabot-firmware/releases)选择版本。下面以固件 `v0.3.1` 为例。SDK 和固件分别管理版本号。

```bash
./flash-net --prepare --download v0.3.1
```

`--prepare` 使用 `firmware/release.pub` 验证签名，完成后直接退出，不连接控制板。验证通过的文件保存在 `firmware/cache/v0.3.1/infrabot_firmware.ifw`。再次指定同一版本时，工具会重新验签并复用缓存。省略版本号可下载最新版，每次都会访问服务器。

```bash
./flash-net --prepare --download
```

已有 IFW 文件时，可以直接离线验签。第 3 步安装时使用同一个文件。

```bash
./flash-net --prepare --package /path/to/infrabot_firmware.ifw
```

两个脚本都支持 `--download` 和 `--package`，每次只能选其中一个。两者都省略时，默认查找 `firmware/infrabot_firmware.ifw`，只有该文件不存在时才尝试旧文件名 `firmware/fdcantest.ifw`。下载支持 `https_proxy`。使用镜像站时，将 `--url` 和 `--download` 一起传入。镜像站需提供 `download/<版本号>/infrabot_firmware.ifw`，并将 `latest/download/infrabot_firmware.ifw` 重定向到带版本号的路径。

## 2. 核对控制板

**先可靠支撑机械臂和末端负载，失能全部驱动，物理断开电机动力电源。升级期间保持控制板供电。** 使用网口时，将电脑和控制板接入同一子网，按实际配置替换示例 IP。以下命令只读查询当前槽位和镜像标识。

```bash
./flash-net --probe 192.168.0.50
```

记录升级前已确认的槽位和镜像标识。如果查询失败，先检查 IP、子网和维护端口（默认 UDP 5002）。只用 SWD 时可以跳过网口查询。

## 3. 选择一种方式安装

### 网口升级

指定与第 1 步一致的版本。离线安装时，将 `--download v0.3.1` 换成 `--package` 和已验签文件的路径。

```bash
./flash-net 192.168.0.50 --download v0.3.1
```

1. 确认现场满足上述条件后，在终端按回车或输入 `yes` 继续。输入 `no` 可取消。
2. 对比终端与触摸屏显示的镜像标识。一致时，在 60 秒内点击**允许**。拒绝或超时会取消本次请求。
3. 传输达到 100% 后继续等待试启动，直到终端显示 `Confirmed application is running.`。如果当前镜像已匹配，工具显示 `The board already runs this firmware; nothing was sent.`，控制板不会再弹出授权提示。
4. 再次查询，确认当前槽位已通过启动确认，镜像标识与本次选择的一致。

```bash
./flash-net --probe 192.168.0.50
```

引导程序将新应用写入备用槽位。试启动未确认时，复位后会回到此前已确认的应用。如果终端无法确定确认结果，请继续支撑机械臂、保持电机动力断开，先核对正在运行的槽位。

### SWD 升级

连接 CMSIS-DAP 调试器，安装支持 STM32H7 的 OpenOCD。使用已验签的本地文件即可，无需通过网口连接控制板。

```bash
./flash-swd --package /path/to/infrabot_firmware.ifw
```

工具会先将 Flash 备份到 `~/infrabot-flash-backups/`，再执行写入，并通过 SWD 检查试启动和确认结果。等待终端显示 `SWD completed; keep before.bin private.`。请妥善保存备份，不要公开。

## 为其他用户制作升级包

发布固件时，将已签名的 `infrabot_firmware.ifw` 作为附件上传到对应标签的 GitHub Release。请保留这个文件名，下载链接依赖它。要为当前 Linux 主机架构制作独立升级工具包，请在 SDK 源码根目录运行以下命令。

```bash
python3 -B tools/update/package_update.py --package /path/to/infrabot_firmware.ifw
```

生成的压缩包位于 `build/releases/`，包含升级程序、已签名的 IFW、公钥、校验和以及[离线使用说明](update-kit.zh-CN.md)。
