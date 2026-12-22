"""Try the gripper alone through examples/gripper_server.py on the UPC. Moves only the gripper fingers.

    python examples/check_gripper.py --rpc_ip 192.168.1.40                  # SSH tunnel to nvidia@192.168.1.40 port 2222
    python examples/check_gripper.py --rpc_ip 192.168.1.40 --user other     # another SSH user
    python examples/check_gripper.py --remote 127.0.0.1:5555                # direct, e.g. through a tunnel opened by hand

gripper_server.py must be running on the UPC. ssh asks for the password on this terminal (an SSH key avoids it).
Switch the gripper power (tool flange 12 V) on by hand first. Then: init (the fingers move end to end) -> close / open -> quit.
If the server drops the connection (e.g. 12 V switched off), the next command connects again; run init again after power returns.
"""

import argparse
import json
import sys

from rby1_3d_mouse_teleop_pc import Gripper

HELP = """commands:
  init                      homing, then both open
  close [right|left|both]   default both
  open  [right|left|both]   default both
  status
  quit                      release the gripper (torque off) and exit"""


def main(remote=None, rpc_ip=None, user="nvidia"):
    gripper = Gripper(remote=remote, rpc_ip=rpc_ip, user=user)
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
    target = parser.add_mutually_exclusive_group(required=True)
    target.add_argument("--rpc_ip", help="RPC address: opens an SSH tunnel to the server through port 2222")
    target.add_argument("--remote", help="gripper server host:port, connected directly (no SSH)")
    parser.add_argument("--user", default="nvidia", help="SSH user for --rpc_ip (default nvidia)")
    args = parser.parse_args()

    try:
        main(args.remote, args.rpc_ip, args.user)
    except (RuntimeError, ConnectionError) as error:
        sys.exit(f"Error: {error}")
    except KeyboardInterrupt:
        print()
