# InfraBot 固件升级工具包

[English](update-kit.md) · 简体中文

本工具包适用于已安装 v2 A/B 引导程序的 STM32H743 控制板，板上信任的发布者公钥需与包内公钥一致。请完整解压，在 `infrabot-update/` 目录下执行以下命令。将 IFW 文件和 `release.pub` 保留在 `firmware/` 目录中。

Linux 主机的 CPU 架构应与工具包一致，并具备兼容的 glibc、libstdc++、Python 3 和 OpenSSL 3（命令行程序及 libcrypto）。使用 SWD 时还需安装支持 CMSIS-DAP 和 STM32H7 的 OpenOCD。工具包已包含编译好的升级程序。

## 离线校验

```sh
sha256sum -c SHA256SUMS
./flash-net --prepare
```

确认文件校验和与固件签名都通过后再继续。这两个命令都不会连接控制板。

## 准备控制板

可靠支撑机械臂和末端负载，失能全部驱动，物理断开电机动力电源。升级期间保持控制板供电。使用网口时，将电脑接入控制板所在子网，并按实际配置替换示例 IP。

## 选择一种升级方式

### 网口升级

查询当前槽位和镜像标识，记录后再启动升级。

```sh
./flash-net --probe 192.168.0.50
./flash-net 192.168.0.50
```

在终端按回车或输入 `yes` 继续，输入 `no` 取消。核对触摸屏和终端显示的镜像标识，一致时在 60 秒内点**允许**。拒绝或超时会取消本次请求。

传输结束后，等待终端显示 `Confirmed application is running.`。若显示 `The board already runs this firmware; nothing was sent.`，说明当前镜像已经匹配。再次查询，核对已确认的槽位和镜像标识。

```sh
./flash-net --probe 192.168.0.50
```

### SWD 升级

连接 CMSIS-DAP 调试器，运行 SWD 升级脚本。在终端确认现场条件后再继续。

```sh
./flash-swd
```

工具先备份 Flash，再执行写入。等待终端显示 `SWD completed; keep before.bin private.`。请妥善保存 `~/infrabot-flash-backups/` 下的备份，不要公开。

## 回退到上一个已确认的应用

如果控制板保留了上一个已确认的镜像，保持机械臂有支撑、电机动力断开和控制板供电。通过网口请求回退，在控制板上批准，完成后再次查询。

```sh
bin/infrabot_update --rollback 192.168.0.50 firmware/release.pub
bin/infrabot_update --probe 192.168.0.50 firmware/release.pub
```

本工具包用于更新应用程序。空板首装、旧引导程序迁移和更换发布者公钥需要使用配套的 SWD 首装流程。
