# SPDX-License-Identifier: Apache-2.0
"""Read the active tool without registering for telemetry. Optionally export it for ROS 2."""
import json
from pathlib import Path

import infrabot
from example_common import arguments


def extra(parser):
    parser.add_argument("--export", type=Path, help="Create a new ROS 2 tool profile JSON file")


if __name__ == "__main__":
    args = arguments(extra=extra)
    p = infrabot.Tool.read_active(args.ip, args.command_port, args.telemetry_port)
    print(f"Active: {p.name} (slot {p.id}, r{p.revision})")
    print(f"Mass [kg]: {p.mass_kg:.4f}")
    print("CoM [m]:", p.com_m)
    print("TCP [m]:", p.tcp_m)
    print("RPY [rad]:", p.rpy_rad)
    print("Flash:", "write failed" if p.flash_failed else "pending" if p.flash_pending else "saved")
    if args.export:
        fields = ("id", "name", "revision", "mass_kg", "com_m", "tcp_m", "rpy_rad")
        with args.export.open("x", encoding="utf-8") as output:
            json.dump({key: getattr(p, key) for key in fields}, output, indent=2, allow_nan=False)
            output.write("\n")
