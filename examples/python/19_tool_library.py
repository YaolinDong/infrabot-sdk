# SPDX-License-Identifier: Apache-2.0
"""List tools by default. Each write is explicit and never enables drives."""
from infrabot import Tool, ToolParams
from example_common import arguments, connected


def extra(parser):
    action = parser.add_mutually_exclusive_group()
    for name in ("add", "update", "switch", "remove"):
        action.add_argument("--" + name, metavar="NAME")
    action.add_argument("--rename", nargs=2, metavar=("OLD", "NEW"))
    parser.add_argument("--mass-kg", type=float)
    for name in ("com-m", "tcp-m", "rpy-rad"):
        parser.add_argument("--" + name, nargs=3, type=float)
    parser.add_argument("--write", action="store_true", help="Confirm this single library operation")


def show(p):
    print(f"{p.name} r{p.revision}  mass={p.mass_kg:g} kg  CoM={p.com_m} m")
    print(f"  TCP={p.tcp_m} m  RPY={p.rpy_rad} rad")
    if p.flash_pending:
        print("Flash write failed" if p.flash_failed else "Flash pending until all drives are disabled")


def run(args):
    fields = {k: getattr(args, k) for k in ("mass_kg", "com_m", "tcp_m", "rpy_rad")
              if getattr(args, k) is not None}
    action = args.add or args.update or args.switch or args.remove or args.rename
    if bool(action) != args.write:
        raise SystemExit("Choose one operation and add --write, or omit both to list tools")
    if (fields and not (args.add or args.update)) or (args.update and not fields):
        raise SystemExit("Supply geometry for --update. Only --add and --update accept geometry")
    with connected(args) as robot:
        tool = Tool(robot)
        if args.add:
            show(tool.add(args.add, ToolParams(**fields)))
        elif args.update:
            p = tool.params(args.update)
            for key, value in fields.items():
                setattr(p, key, value)
            show(tool.update(args.update, p))
        elif args.rename:
            show(tool.rename(*args.rename))
        elif args.switch:
            show(tool.switch(args.switch))
        elif args.remove:
            show(tool.remove(args.remove))
        else:
            print("Active")
            show(tool.params())
            print("Saved")
            for name in tool.list():
                show(tool.params(name))


if __name__ == "__main__":
    run(arguments(extra=extra))
