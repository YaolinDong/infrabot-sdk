# SPDX-License-Identifier: Apache-2.0
"""Installed SDK -> UDP -> real firmware tool library with simulated, disabled drives."""
import ctypes as c
import math
from pathlib import Path
import select
import socket
import subprocess
import sys
import tempfile
import threading

from infrabot import Robot, Tool, ToolParams

# The board fixture starts with a saved and active LCD profile.
BRIDGE = r"""
#include "tool_fixture.h"
#include "app_tool_service.h"
#include "app_info.h"
#include "app_control_mode.h"
uint8_t AppControlMode_Profile(void) {return 1;}
uint8_t AppControlMode_ProfileReady(void) {return 1;}
void setup(void) {
  enabled=0;
  dm_motor_runtime.zero_valid=1;
  AppTool_Load();
  publish_arm();
  ArmToolProfile tool={.mass_kg=.62f,.com_m={.015f,-.02f,.07f},
                       .tcp_m={.025f,-.018f,.083f},.rpy_rad={.1f,.25f,-.4f}};
  assert(AppTool_Name("Gripper",1)==TOOL_EDIT_OK);
  assert(AppTool_Manual(&tool)==TOOL_EDIT_OK);
  assert(AppTool_Store()==TOOL_EDIT_OK && AppTool_Use(0)==TOOL_EDIT_OK);
}
int telemetry(InfrabotTelemetryV3 *out) {
  static unsigned seq;
  memset(out,0,sizeof(*out));
  InfrabotTelemetry *h=&out->head;
  h->magic=INFRABOT_MAGIC_TELEMETRY; h->version=INFRABOT_TELEMETRY_V3;
  h->motor_count=8; h->sequence=++seq; h->mcu_timestamp_us=1000ULL*seq;
  h->mode=INFRABOT_MODE_FLAG_SUPPORTED|INFRABOT_MODE_FLAG_PROFILE_READY|0x10|eth_udp_command.control_mode;
  h->status=INFRABOT_STATUS_FLAG_ZERO_VALID|(INFRABOT_STATUS_DISABLED<<2);
  for(unsigned i=0;i<7;++i) h->motor[i].feedback_count=seq;
  return sizeof(*out);
}
int respond(const void *buf,unsigned size,unsigned port,void *response) {
  if (size==sizeof(InfrabotInfoRequest)) {
    int n=AppInfo_Reply(buf,response);
    if(n) return -n; /* handshake comes from the telemetry port */
  }
  if (size==sizeof(InfrabotToolRequest)) return AppToolInfo_Reply(buf,response);
  if (size!=sizeof(InfrabotToolCommand)) return 0;
  const InfrabotToolCommand *q=buf;
  int n=AppToolService_Handle(q,1,port,1,response);
  feedback_frame();
  AppToolService_Tick(0);
  assert(!AppTool_AutoActive() && !move_count && !enabled);
  for(unsigned i=0;i<APP_LOCAL_ACTIONS;++i) assert(!local_requests[i]);
  return n;
}
"""


def build(directory, firmware, cc, cxx):
    dirs = ("tests/mocks/info", "tests/mocks", "tests", "app", "control", "drivers/damiao",
            "drivers/can", "drivers/net", "drivers/display", "ui", "protocol", "boards/fire-h743-challenger-v2")
    flags = ["-O2", "-fPIC", *["-I" + d for d in dirs]]
    sources = ("app/app_tool.c", "app/app_tool_service.c", "drivers/net/app_tool_info.c",
               "drivers/net/app_info.c", "control/infrabot_ik_mcu.c", "control/tool_calibration.c",
               "drivers/damiao/dm_runtime.c", "drivers/net/eth_state.c")
    # Like run_host_tests.sh, search the mock headers before co-located board headers.
    paths = []
    for src in sources:
        path = directory / Path(src).name
        path.symlink_to(firmware / src)
        paths.append(path)
    gravity = directory / "gravity.o"
    subprocess.run([cxx, "-std=c++17", *flags, "-c", "control/arm_gravity.cpp", "-o", gravity],
                   cwd=firmware, check=True)
    lib = directory / "tool.so"
    subprocess.run([cc, "-std=c11", *flags, "-shared", *paths, gravity, "-x", "c", "-", "-lm", "-o", lib],
                   cwd=firmware, input=BRIDGE, text=True, check=True)
    return c.CDLL(str(lib))


def run(lib, cmd, tel, stop):
    peer = None
    out = c.create_string_buffer(1024)
    while not stop.is_set():
        for sock in select.select([cmd, tel], [], [], .002)[0]:
            data, source = sock.recvfrom(2048)
            if source[0] not in ("127.0.0.1", "127.0.0.2"):
                continue
            if sock is tel:
                peer = source
            else:
                length = lib.respond(data, len(data), source[1], out)
                if length:
                    (tel if length < 0 else cmd).sendto(out.raw[:abs(length)], source)
        if peer:
            length = lib.telemetry(out)
            tel.sendto(out.raw[:length], peer)


def check(robot):
    robot.set_heartbeat(False)
    robot.connect()
    try:
        tools = Tool(robot)
        p = tools.params()
        assert p.name == "Gripper" and p.active and not p.flash_pending
        assert math.isclose(p.mass_kg, .62, abs_tol=1.e-6)
        assert math.dist(p.tcp_m, [.025, -.018, .083]) < 1.e-6
        assert math.dist(p.rpy_rad, [.1, .25, -.4]) < 1.e-6
        assert tools.list() == ["Flange", "Gripper"]
        initial = tools.add("Hand", p)
        assert not initial.active and initial.id == 1 and initial.revision == 1
        assert initial.com_m == p.com_m and initial.tcp_m == p.tcp_m
        assert tools.switch("Hand").active
        edited = tools.params("Hand")
        edited.mass_kg = .8
        edited.tcp_m = [0, .02, .1]
        saved = tools.update("Hand", edited)
        assert not saved.active and saved.revision == 2 and not saved.flash_failed
        assert tools.params().mass_kg == p.mass_kg
        assert tools.params().revision == 1
        assert tools.params("Hand").mass_kg == edited.mass_kg
        try:
            tools.update("Hand", initial)
        except RuntimeError as error:
            assert "修订" in str(error)
        else:
            raise AssertionError("Stale source revision accepted")
        assert tools.rename("Hand", "Clamp").revision == 3
        assert tools.switch("Clamp").tcp_m == edited.tcp_m
        assert tools.switch("Gripper").revision == p.revision
        tools.remove("Clamp")
        assert tools.list() == ["Flange", "Gripper"]
        assert tools.params().tcp_location == p.tcp_location
        assert not tools.params().flash_pending
        print("Tool library PASS: on-board profile, copy, edit, switch, rename and remove")
    finally:
        robot.disconnect()


if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as work, socket.socket(type=socket.SOCK_DGRAM) as cmd, \
            socket.socket(type=socket.SOCK_DGRAM) as tel:
        lib = build(Path(work), Path(sys.argv[1]).resolve(), sys.argv[2], sys.argv[3])
        lib.setup()
        ip = "127.0.0.2"
        cmd.bind((ip, 0))
        tel.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        tel.bind((ip, 0))
        stop = threading.Event()
        worker = threading.Thread(target=run, args=(lib, cmd, tel, stop))
        worker.start()
        try:
            check(Robot(ip, cmd.getsockname()[1], tel.getsockname()[1]))
        finally:
            stop.set()
            worker.join()
