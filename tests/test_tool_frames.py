# SPDX-License-Identifier: Apache-2.0
"""Cross-check the real MCU FK and tracker against the public Python SDK, offline."""
import ctypes as c
import math
from pathlib import Path
import random
import subprocess
import sys
import tempfile

from _infrabot_test_mcu import FakeMcu
from infrabot import Robot, Tool

TRACKER = """
#include "arm_motion.h"
#include <math.h>
#include <string.h>

float displacement(const float q[7], const float wire[12]) {
    ArmCartesianTracker tracker;
    ArmCartesianLimits limits;
    ArmIkPose target, start, end;
    memcpy(&target, wire, sizeof(target));
    ArmIk_Forward(q, &start);
    const uint16_t defaults[4] = {0};
    ArmMotion_CartesianLimitsFromWire(defaults, &limits);
    ArmCartesianTracker_Start(&tracker, q, 0, 0);
    for (int i = 0; i < 100; ++i)
        ArmCartesianTracker_Step(&tracker, &target, &limits, ARM_MOVE_PERIOD_S);
    ArmIk_Forward(tracker.q, &end);
    float d = 0;
    for (int i = 0; i < 3; ++i) {
        float dx = end.position[i] - start.position[i];
        d += dx * dx;
    }
    return sqrtf(d);
}
"""


def check(lib):
    ptr = c.POINTER(c.c_float)
    v3, v7, pose = c.c_float * 3, c.c_float * 7, c.c_float * 12
    for fn in (lib.ArmIk_SetToolFrame, lib.ArmIk_Forward, lib.displacement):
        fn.argtypes = [ptr, ptr]
        fn.restype = None
    lib.displacement.restype = c.c_float
    board = FakeMcu()
    rng = random.Random(710)
    neutral = [0, .7, 0, .8, 0, 0, 0]
    poses = [[0.] * 7, neutral] + [
        [rng.uniform(-1., 1.) if j not in (1, 3) else rng.uniform(.1, 2.8)
         for j in range(7)] for _ in range(98)]
    zero = [0.] * 3
    for xyz, rpy in [(zero, zero), (zero, [0., 0., math.pi / 6]),
                     ([.16136, .00533, -.01815], [.05, -.02, .7]), ([0., 0., .1], zero)]:
        board.set_frame(xyz, rpy)
        p = Tool.read_active("127.0.0.2", board.command_port, board.telemetry_port)
        lib.ArmIk_SetToolFrame(v3(*xyz), v3(*rpy))
        peak = 0.
        for q in poses:
            wire = pose()
            lib.ArmIk_Forward(v7(*q), wire)
            tcp = Robot.forward_tcp(q, p)
            peak = max(peak, math.dist(wire[:3], tcp[:3]))
            assert math.dist(wire[3:], tcp[3:]) < 2e-6
            assert math.dist(p.to_flange(tcp), Robot.forward(q)) < 2e-6
        print(f"{xyz} {rpy} peak TCP position difference {peak * 1000:.6f} mm")
        assert peak < 1e-6
    # Reproduce the 100 mm Z-offset regression without a device or command socket to hardware.
    old = lib.displacement(v7(*neutral), pose(*Robot.forward(neutral)))
    fixed = lib.displacement(v7(*neutral), pose(*Robot.forward_tcp(neutral, p)))
    print(f"100 tracker ticks, commanded displacement {1000*old:.5f} -> {1000*fixed:.5f} mm")
    assert old > .001 and fixed < 1e-6
    assert board.telemetry_registrations == board.heartbeat_count == board.enabled_mask == 0


if __name__ == "__main__":
    firmware, cc = Path(sys.argv[1]).resolve(), sys.argv[2]
    with tempfile.TemporaryDirectory() as d:
        binary = Path(d) / "tracker.so"
        subprocess.run([cc, "-std=c11", "-O2", "-shared", "-fPIC", "-Icontrol", "-Iprotocol",
                        "-x", "c", "-", "control/infrabot_ik_mcu.c", "control/arm_motion.c",
                        "-lm", "-o", binary], input=TRACKER, text=True, cwd=firmware, check=True)
        check(c.CDLL(str(binary)))
