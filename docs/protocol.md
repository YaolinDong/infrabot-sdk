# Controller protocol

English · [简体中文](protocol.zh-CN.md) · [SDK guides](README.md)

The firmware repository owns `protocol/infrabot/protocol.h`. The [SDK copy](../include/infrabot/protocol.h) defines the packed little-endian wire types and size assertions. CRC-protected packets end in a CRC-32 of the preceding bytes.

| UDP port | Purpose |
| --- | --- |
| 5000 | Telemetry registration, DMTL telemetry, maintenance/info replies and clock synchronization |
| 5001 | DMIF info requests, DMCP commands, DMOV/DMOS motion sessions, DMPR/DMPA parameters, DMDR/DMDA diagnostics, DMTQ/DMTP tool queries and DMTC/DMTA tool control |
| 5002 | Firmware update service |
| 5003 | On-board run log download |

## Discovery and compatibility

SDK 0.2.2 implements protocol 1.2. A 16-byte DMIF query is sent from the host command socket. The MCU sends DMIO from its telemetry port back to that socket. The SDK validates source endpoint, request sequence, length and CRC before starting the heartbeat. V2 (218 bytes) reports the protocol major/minor, firmware build string, board and arm model. `RobotInfo.protocol_version` identifies the DMIO envelope. `protocol_major` and `protocol_minor` identify the overall protocol.

The SDK first queries V2 twice with a 25 ms wait per attempt, then allows 450 ms for V1. A V1-only MCU counts those two unsupported V2 requests as invalid packets and drops them; neither executes a motor command. Its 154-byte V1 reply is interpreted as protocol 1.0 and its firmware string as `unknown`. An old SDK can continue to request V1 directly from current firmware.

A different major or a handshake timeout fails `connect`; C++ returns `false` with an error and Python raises `RuntimeError`. Minor revisions are additive. Select optional features using the received capability mask.

| Mask | `INFRABOT_CAP_` suffix | Feature |
| --- | --- | --- |
| `0x0001` | `JOINT_RT` | RT joint targets |
| `0x0002` | `JOINT_NRT` | NRT joint moves |
| `0x0004` | `MAINTENANCE` | Drive and register maintenance |
| `0x0008` | `PERSISTENCE` | Persistent configuration |
| `0x0010` | `CARTESIAN_NRT` | NRT Cartesian moves |
| `0x0020` | `CARTESIAN_RT` | RT Cartesian pose stream |
| `0x0040` | `GROUPS` | Independent arm and gripper enable groups |
| `0x0080` | `TELEMETRY_V3` | Per-drive feedback and command fields |
| `0x0100` | `CONTROLLED_STOP` | Stop and safety status, brake to hold |
| `0x0200` | `SELFCHECK` | Motor profile parameter self-check |
| `0x0400` | `RESUME` | Resume a controlled stop |
| `0x0800` | `LOCAL_GRAVITY` | On-controller gravity compensation |
| `0x1000` | `ADMITTANCE` | Joint and Cartesian admittance |
| `0x2000` | `RUN_LOG` | SDRAM text and telemetry log download |
| `0x4000` | `PARAMETERS` | Parameter service (DMPR/DMPA), protocol 1.1 |
| `0x8000` | `DIAGNOSTICS` | Diagnostic snapshot (DMDR/DMDA) |
| `0x10000` | `TOOL` | Applied TCP and saved profiles (DMTQ/DMTP), Cartesian mode entry check |
| `0x20000` | `TOOL_CONTROL` | Library edits and profile activation (DMTC/DMTA), requires `TOOL` |

## Tool snapshot

The controller answers DMTQ (16 bytes) on UDP 5001 with DMTP (524 bytes). This read-only request does not claim control. The V1 info reply is unchanged. Only the V2 handshake advertises this capability.

- DMTQ carries magic, version 1, zero reserved field, request ID and CRC.
- DMTP carries magic, version 1, active ID, flags, echoed ID, frame key, the applied record and eight saved records, then the CRC. The applied revision can differ from the saved revision at the same ID. Slots 0–7 hold user tools. ID 8 denotes Flange. Empty records are zero. Flag bits 0 and 1 indicate pending and failed flash writes for the library.
- Each 56-byte record contains the NUL-terminated name (14 bytes), a 16-bit revision and ten float32 values. The order is mass, CoM XYZ, TCP XYZ and roll, pitch, yaw. The vectors are relative to the flange. Units are kg, m and rad.

For PC Cartesian entry, DMCP v4 SET_CONTROL_MODE carries `register_id=0x54` and the returned frame key in `register_value`. Identity has key zero. Other keys are the CRC-32 of TCP XYZ and RPY (24 bytes), with zero remapped to one. A changed frame returns DMAR status 10 before the mode changes. The key detects inconsistent transforms and provides no authentication. Old clients sending zero in both fields can enter only with an identity TCP on supporting firmware. Use `switch_mode()` for these transitions.

## Tool operations

DMTC (424 bytes) and DMTA (168 bytes) use UDP 5001 and preserve the original record offsets. See [the shared header](../include/infrabot/protocol.h). The four operations are add (1), update including rename (2), remove (3) and switch (4). Operations 5–7 are retired. The controller rejects unsupported operations and nonzero reserved request fields before issuing a ticket.

1. Read the active and saved records via DMTQ. The library key is the CRC-32 of all nine wire records in order, XOR the active ID. A concurrent change invalidates the request.
2. Prepare an edit with a fresh request ID, zero ticket and zero serial. A valid reply includes a short-lived ticket bound to the command body and source endpoint.
3. Echo the ticket with serial 1. Retries keep the same serial. A running reply permits one increment. A queued edit expires after 500 ms. The controller gives priority to local edits, STOP and DISABLE.
4. The terminal reply carries the saved record after add/update or the applied record after switch/remove. A timed-out write may already have reached RAM. Read back before retrying. The pending and failed flags describe the library as a whole.

Tickets, CRCs and endpoint checks detect inconsistencies. Use an isolated control network.

## Parameter service

Protocol 1.1 adds one request and one reply on the command port, answered to the sender. A DMPR (24 bytes) carries an operation, a request id and a parameter id. A DMPA (80 bytes) echoes the request id and describes the addressed parameter: name, unit, minimum, maximum, default, slew rate, and the requested and applied values. The parameter id is the group in the high byte (1 gravity, 2 impedance, 3 admittance) and the index in the low byte. INFO takes a list position instead and also returns the parameter count, so the PC lists every parameter without a table of its own and a firmware that adds parameters needs no new protocol version.

| Operation | Meaning |
| --- | --- |
| `INFO` | Descriptor of the parameter at a list position |
| `GET` | Descriptor of a parameter by id |
| `SET` | Store a requested value; the reply shows the state after the write |
| `SAVE` | Reserved; answered `UNSUPPORTED` |

A write never steps a gain: the controller slews the applied value toward the requested one at the parameter rate. Values live in RAM and return to their defaults at reboot. INFO and GET are open to every PC. SET needs the PC that controls the arm, or no controlling PC, and is otherwise answered `BUSY`. A value that is not finite or lies outside the range is answered `RANGE` and changes nothing. Firmware without `INFRABOT_CAP_PARAMETERS` does not answer, and the SDK refuses before it sends.

## Diagnostic snapshot

A DMDR (16 bytes) carries a request id; the board answers the sender with a DMDA (108 bytes) that echoes it. The DMDA holds the status task's last one-second window, totals since boot, the CAN error state, free heap now and lowest, the least free stack of the control, status and Ethernet tasks, the eight drive states, the controller status and the reason of the last rejected command. Its layout is `InfrabotDiagReply` in the protocol header. The request takes no ownership and is answered for every PC. A request with a wrong version, CRC or a nonzero reserved field is not answered. Firmware without `INFRABOT_CAP_DIAGNOSTICS` does not answer, and the SDK refuses before it sends.

## Verify a checkout

Set `INFRABOT_FIRMWARE_DIR` to the firmware root when configuring the SDK tests. `ctest --test-dir build-tests -R '^shared_protocol$' --output-on-failure` compares the headers byte for byte. If you omit the firmware checkout, CTest reports a skip. Apply coordinated updates with `tools/sync_protocol.sh /path/to/infrabot-firmware`.

For a coordinated change, push the firmware branch first and use the same branch name in the SDK repository. The shared protocol check resolves that firmware branch to a commit for same-repository pull requests and non-default branch pushes. Other runs and branches without a match use firmware `main`. Merge the firmware change before merging its SDK counterpart.
