# Install a signed firmware release

English · [简体中文](firmware-update.zh-CN.md) · [SDK guides](README.md)

Use this guide for an H7C controller with the matching v2 A/B loader. Each signed `infrabot_firmware.ifw` contains application images for both slots. For a blank board, an earlier loader or a change of publisher key, follow [factory provisioning and recovery](https://github.com/YaolinDong/infrabot-firmware/blob/main/docs/flashing.md).

Run the commands from the SDK checkout on Linux. The Python wheel includes the verification key, but the `flash-net` and `flash-swd` launchers belong to the checkout and the [standalone update kit](update-kit.md). From source, use Python 3, OpenSSL 3 and, for Ethernet, CMake, a C++17 compiler and OpenSSL development headers. The kit already contains the compiled updater.

## 1. Download and verify without contacting the board

Choose a [firmware release](https://github.com/YaolinDong/infrabot-firmware/releases). The examples use firmware `v0.3.1`. The SDK and firmware have independent versions.

```bash
./flash-net --prepare --download v0.3.1
```

`--prepare` verifies the package against `firmware/release.pub` and exits without connecting to the controller. The verified file is cached at `firmware/cache/v0.3.1/infrabot_firmware.ifw`. A pinned version reuses the cached file after verifying it again. For the latest release, omit the version. This contacts the server each time.

```bash
./flash-net --prepare --download
```

If you already have the IFW, verify it locally. Pass the same file to the installer in step 3.

```bash
./flash-net --prepare --package /path/to/infrabot_firmware.ifw
```

Both launchers accept either `--download` or `--package`. Without either option they look for `firmware/infrabot_firmware.ifw`, falling back to the previous name `firmware/fdcantest.ifw` only when the new file is absent. Downloads honor `https_proxy`. Use `--url` with `--download` for a mirror that serves `download/<version>/infrabot_firmware.ifw` and redirects `latest/download/infrabot_firmware.ifw` through the versioned path.

## 2. Check the controller

**Support the arm and its load, disable all drives and physically disconnect motor power. Keep the controller powered throughout the update.** For Ethernet, connect the PC to the board's subnet. Replace the example address with the configured board IP. This read-only probe reports the current slot and image ID.

```bash
./flash-net --probe 192.168.0.50
```

Record the confirmed slot and image ID before updating. If the probe fails, check the IP, subnet and maintenance port (default UDP 5002). For an SWD-only update, skip the network probe.

## 3. Choose one installation method

### Ethernet

Use the same pinned version as in step 1. To work offline, use `--package` with your verified file instead of `--download v0.3.1`.

```bash
./flash-net 192.168.0.50 --download v0.3.1
```

1. Confirm the physical setup at the terminal. Press Enter or enter `yes` to proceed, or enter `no` to cancel.
2. Match the image ID printed in the terminal with the ID on the touchscreen. Select **Allow** within 60 seconds only if they match. Rejection or timeout cancels the request.
3. Wait for `Confirmed application is running.` after transfer and trial boot. If the current image already matches, the updater reports `The board already runs this firmware; nothing was sent.` and skips the approval prompt on the board.
4. Probe again and compare the confirmed image ID with the selected image.

```bash
./flash-net --probe 192.168.0.50
```

The loader writes the inactive slot. An unconfirmed trial rolls back on reset. If confirmation is uncertain, keep the arm supported and motor power disconnected while you check the running slot.

### SWD

Connect a CMSIS-DAP probe and install OpenOCD with STM32H7 support. Use the verified local file. Network access to the board is optional.

```bash
./flash-swd --package /path/to/infrabot_firmware.ifw
```

The tool backs up flash under `~/infrabot-flash-backups/` before programming and verifies the trial and confirmation via SWD. Wait for `SWD completed; keep before.bin private.` Store the backup privately.

## Package a release for others

Attach the signed `infrabot_firmware.ifw` to the firmware tag's GitHub Release. The download URLs depend on that exact name. To create a Linux kit for the build host's architecture, run the packager from the SDK checkout.

```bash
python3 -B tools/update/package_update.py --package /path/to/infrabot_firmware.ifw
```

The archive in `build/releases/` includes the updater, signed IFW, public key, checksums and [offline instructions](update-kit.md).
