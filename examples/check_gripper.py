"""Try the gripper alone through examples/gripper_server.py on the UPC. Moves only the gripper fingers.

    ssh -p 2222 -L 5555:127.0.0.1:5555 nvidia@192.168.1.30     # keep open, with gripper_server.py running on the UPC
    python examples/check_gripper.py --remote 127.0.0.1:5555

Switch the gripper power (tool flange 12 V) on by hand first. Then: init (the fingers move end to end) -> close / open -> quit.
If the server drops the connection (e.g. 12 V switched off), the next command connects again; run init again after power returns.
"""

import argparse
import json
import sys

from rby1_3d_mouse_teleop import Gripper

HELP = """commands:
  init                      homing, then both open
  close [right|left|both]   default both
  open  [right|left|both]   default both
  status
  quit                      release the gripper (torque off) and exit"""


def main(remote):
    gripper = Gripper(remote=remote)
    closed = {"right": False, "left": False}
    print(HELP)

    try:
        while True:
            try:
                words = input("gripper> ").split()
            except EOFError:
                break

            if not words:
                continue

            command, sides = words[0], words[1:] or ["both"]

            try:
                if command == "quit":
                    break
                elif command == "init":
                    print("Homing: the fingers move end to end.")
                    gripper.connect()
                    closed = {"right": False, "left": False}
                elif command in ("close", "open") and len(sides) == 1 and sides[0] in ("right", "left", "both"):
                    targets = ("right", "left") if sides[0] == "both" else (sides[0],)
                    wanted = {**closed, **{side: command == "close" for side in targets}}
                    gripper.set_closed(wanted)
                    closed = wanted
                elif command == "status":
                    print(json.dumps(gripper.status(), indent=2))
                    continue
                else:
                    print(HELP)
                    continue
            except (RuntimeError, ConnectionError) as error:
                print(f"Error: {error}")
                continue

            print("ok")
    finally:
        gripper.disconnect()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--remote", default="127.0.0.1:5555", help="gripper server host:port (default 127.0.0.1:5555, the SSH tunnel)")
    args = parser.parse_args()

    try:
        main(args.remote)
    except (RuntimeError, ConnectionError) as error:
        sys.exit(f"Error: {error}")
    except KeyboardInterrupt:
        print()
