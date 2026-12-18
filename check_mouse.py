"""Check that the SpaceMouse is detected and its input can be read. Sends no robot commands."""

import argparse
import os
import sys
import time
from contextlib import ExitStack

import pyspacemouse

AXES = ("x", "y", "z", "roll", "pitch", "yaw")
ACTIVE_THRESHOLD = 0.08
PRINT_PERIOD_S = 0.1
# HID location (report, byte, bit) of the left/right buttons. Button numbers vary by device config; these locations do not.
BUTTON_BITS = ((3, 1, 0), (3, 1, 1))


def button_indices(device):
    """Indices of the left/right buttons in the device button list, found the same way as in rby1_3d_mouse_teleop.py."""
    specs = [(spec.channel, spec.byte, spec.bit) for spec in device.info.button_specs]
    return tuple(specs.index(bits) for bits in BUTTON_BITS)


def open_devices(stack, paths):
    devices = {}

    for path, name in paths.items():
        try:
            devices[path] = stack.enter_context(
                pyspacemouse.open_by_path(
                    path,
                    nonblocking=True,
                    axis_convention=pyspacemouse.AxisConvention.HID_Z_UP,
                )
            )
            print(f"Opened: {path} ({name})")
        except Exception as exc:
            print(f"Open failed: {path} ({name}) — {exc}")

            if not os.access(path, os.R_OK | os.W_OK):
                print(
                    f"  → no read/write permission on {path}. "
                    "Check the udev rule (hidraw permissions)."
                )

    return devices


def read_latest(device):
    # Drain queued reports so the printed state is the latest one.
    last_t = None

    for _ in range(64):
        state = device.read()

        if state.t == last_t:
            break

        last_t = state.t

    return state


def format_state(state, device):
    axes = " ".join(f"{axis}={getattr(state, axis):+.2f}" for axis in AXES)
    pressed = [i for i, value in enumerate(state.buttons) if value]
    # Button numbers vary by device config (the dongle reports the right button as 14). Teleop uses only left/right.
    left, right = (state.buttons[index] for index in button_indices(device))
    active = max(abs(getattr(state, axis)) for axis in AXES) > ACTIVE_THRESHOLD

    return f"{axes} buttons={pressed} (left {left}, right {right}) {'active' if active else ''}"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--seconds",
        type=float,
        default=0.0,
        help="How long to show live values [s]. 0 runs until Ctrl+C",
    )
    args = parser.parse_args()

    paths = pyspacemouse.get_connected_devices_by_path()

    if not paths:
        print("No SpaceMouse found. Check the receiver/cable connection.")
        return 1

    print(f"SpaceMouse detected: {len(paths)} device(s)")

    for path, name in paths.items():
        print(f"  {path}: {name}")

    with ExitStack() as stack:
        devices = open_devices(stack, paths)

        if not devices:
            print("No device could be opened.")
            return 1

        print("\nMove a mouse or press a button. Ctrl+C to quit.\n")

        deadline = time.monotonic() + args.seconds if args.seconds > 0 else None
        next_print = 0.0

        try:
            while deadline is None or time.monotonic() < deadline:
                states = {path: read_latest(device) for path, device in devices.items()}
                now = time.monotonic()

                if now >= next_print:
                    for path, state in states.items():
                        print(f"{path}: {format_state(state, devices[path])}")
                    print(flush=True)
                    next_print = now + PRINT_PERIOD_S

                time.sleep(0.005)
        except KeyboardInterrupt:
            pass

    return 0


if __name__ == "__main__":
    sys.exit(main())
