# InfraBot firmware update kit

English · [简体中文](update-kit.zh-CN.md)

Use this kit on an STM32H743 controller with a v2 A/B loader that trusts the included publisher key. Extract the whole archive and run the following commands from its `infrabot-update/` directory. Keep the IFW file and `release.pub` in `firmware/`.

The host needs Linux on the kit's CPU architecture, compatible glibc and libstdc++, Python 3 and OpenSSL 3 (CLI and libcrypto). SWD also needs OpenOCD with CMSIS-DAP and STM32H7 support. The kit includes the compiled updater.

## Verify offline

```sh
sha256sum -c SHA256SUMS
./flash-net --prepare
```

Both checks must succeed. Neither command contacts the board.

## Prepare the controller

Support the arm and its load, disable every drive and physically disconnect motor power. Keep the controller powered during the update. For Ethernet, connect the PC to the controller's subnet. Replace the example address with the configured board IP.

## Choose one update method

### Ethernet

Check the current slot and image ID, then start the update.

```sh
./flash-net --probe 192.168.0.50
./flash-net 192.168.0.50
```

Press Enter or type `yes` to continue, or `no` to cancel. Match the image ID on the touchscreen and select **Allow** within 60 seconds. Rejection or timeout cancels the request.

After transfer, wait for `Confirmed application is running.` If the tool reports `The board already runs this firmware; nothing was sent.`, the installed image already matches. Probe again and verify the confirmed slot and image ID.

```sh
./flash-net --probe 192.168.0.50
```

### SWD

Connect a CMSIS-DAP probe and run the SWD launcher. Confirm the physical setup in the terminal before continuing.

```sh
./flash-swd
```

The tool backs up flash before programming. Wait for `SWD completed; keep before.bin private.` and keep the backup under `~/infrabot-flash-backups/` private.

## Return to the previous confirmed application

If a confirmed previous image is available, keep the same physical precautions in place, request rollback over Ethernet, approve the request on the controller, then probe again.

```sh
bin/infrabot_update --rollback 192.168.0.50 firmware/release.pub
bin/infrabot_update --probe 192.168.0.50 firmware/release.pub
```

This kit updates the application. Blank boards, legacy loaders and changes to the publisher key require factory SWD provisioning.
