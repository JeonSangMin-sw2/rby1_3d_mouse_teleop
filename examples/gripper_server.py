"""Run on the robot UPC: owns /dev/rby1_gripper and takes gripper commands over TCP. Gripper power (tool flange 12 V) is switched by hand.

    python examples/gripper_server.py                                    # on the UPC, listens on 127.0.0.1:5555
    python examples/check_gripper.py --rpc_ip 192.168.1.40               # on the other PC: opens the SSH tunnel itself

Protocol: one UTF-8 line per command, one line per reply, "ok [json]" or "error <message>".
    init                     homing (the fingers move end to end), then both open
    closed <right> <left>    1 closed, 0 open
    status                   {"initialized", "closed", "encoder", "range"}
    release                  torque off and release the port (Gripper.disconnect sends it)
One client at a time; a second one gets an error and is closed. A client that drops without release leaves the gripper holding.
While initialized the server reads the encoders every CHECK_PERIOD_S. After CHECK_FAILURES misses in a row (e.g. 12 V switched off)
it releases the gripper, sends "error gripper lost ..." to the client, closes that connection and waits for the next one.
Do not run it together with the teleop on the gripper: both would drive /dev/rby1_gripper.
"""

import argparse
import json
import socket
import sys
import threading
import time

from rby1_3d_mouse_teleop_pc import Gripper

DEFAULT_PORT = Gripper.SERVER_PORT  # where Gripper(rpc_ip=...) points its SSH tunnel
CHECK_PERIOD_S = 0.2
# 2026-12-21 user: "release when the signal stops (12 V off) and wait again". 5 x 0.2 s = 1 s was proposed and the plan approved.
CHECK_FAILURES = 5
# A client that reconnects right after leaving (release, gripper lost) can arrive before the old session has seen the close;
# wait this long for it before refusing the new client as a second one.
SESSION_HANDOVER_S = 1.0


class GripperServer:
    def __init__(self, gripper, listener, log=print):
        self.gripper = gripper
        self.listener = listener
        self.log = log
        self.stop = threading.Event()
        self._gripper_lock = threading.Lock()  # one gripper call at a time: client commands and the response check
        self._client_lock = threading.Lock()
        self._client = None  # (conn, "host:port") of the connected client

    def handle(self, line):
        """Run one command line on the gripper and return the reply line (without newline)."""
        words = line.split()

        try:
            with self._gripper_lock:
                if words == ["init"]:
                    self.gripper.connect()
                    return "ok"

                if len(words) == 3 and words[0] == "closed" and set(words[1:]) <= {"0", "1"}:
                    self.gripper.set_closed({"right": words[1] == "1", "left": words[2] == "1"})
                    return "ok"

                if words == ["status"]:
                    return "ok " + json.dumps(self.gripper.status())

                if words == ["release"]:
                    self.gripper.disconnect()
                    return "ok"
        except RuntimeError as error:
            return f"error {' '.join(str(error).split())}"

        return f"error unknown command {line.strip()!r} (init, closed <0|1> <0|1>, status, release)"

    def check_gripper(self):
        """Release the gripper and drop the client when the initialized gripper stops answering."""
        misses = 0

        while not self.stop.wait(CHECK_PERIOD_S):
            with self._gripper_lock:
                status = self.gripper.status()

                if not status["initialized"]:
                    misses = 0
                    continue

                misses = misses + 1 if status["encoder"] is None else 0

                if misses < CHECK_FAILURES:
                    continue

                misses = 0
                reason = f"gripper lost: no encoder reply for {CHECK_FAILURES * CHECK_PERIOD_S:.1f} s (power off?), released"
                self.log(reason)
                self.gripper.disconnect()

            self._drop_client(reason)

    def _drop_client(self, reason):
        with self._client_lock:
            if self._client is None:
                return

            conn, name = self._client

        self.log(f"{name} dropped: {reason}")

        # The client may already be gone: log and still shut down, which ends its session thread.
        try:
            conn.sendall(f"error {reason}\n".encode("utf-8"))
        except OSError as error:
            self.log(f"{name} could not be told: {error}")

        try:
            conn.shutdown(socket.SHUT_RDWR)
        except OSError as error:
            self.log(f"{name} shutdown: {error}")

    def _serve_client(self, conn, name):
        try:
            with conn, conn.makefile("r", encoding="utf-8", newline="\n") as reader:
                for line in reader:
                    if not line.strip():
                        continue

                    reply = self.handle(line)
                    self.log(f"{name} {line.strip()} -> {reply}")
                    conn.sendall((reply + "\n").encode("utf-8"))
        except OSError as error:
            self.log(f"{name} connection error: {error}")
        finally:
            with self._client_lock:
                self._client = None

            self.log(f"{name} disconnected")

    def _take_slot(self, conn, name):
        """Make this the connected client, once the previous session ended (waits up to SESSION_HANDOVER_S)."""
        deadline = time.monotonic() + SESSION_HANDOVER_S

        while True:
            with self._client_lock:
                if self._client is None:
                    self._client = (conn, name)
                    return True

            if time.monotonic() > deadline:
                return False

            time.sleep(0.02)

    def serve(self):
        """Accept clients until stop is set; with no client it just waits."""
        threading.Thread(target=self.check_gripper, daemon=True).start()
        self.listener.settimeout(0.5)

        while not self.stop.is_set():
            try:
                conn, address = self.listener.accept()
            except TimeoutError:
                continue

            name = f"{address[0]}:{address[1]}"

            if not self._take_slot(conn, name):
                self.log(f"{name} refused: another client is connected")

                with conn:
                    conn.sendall(b"error another client is connected\n")

                continue

            self.log(f"{name} connected")
            threading.Thread(target=self._serve_client, args=(conn, name), daemon=True).start()


def main(host, port):
    gripper = Gripper()

    try:
        with socket.create_server((host, port)) as listener:
            print(f"Gripper server on {host}:{port}. Ctrl+C to stop (gripper torque off).", flush=True)
            GripperServer(gripper, listener).serve()
    except KeyboardInterrupt:
        print("\nExiting.", flush=True)
    finally:
        gripper.disconnect()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    # Default is loopback: reach it through the UPC's SSH (port 2222) tunnel. 0.0.0.0 lets anyone on the network move the gripper.
    parser.add_argument("--host", default="127.0.0.1", help="address to listen on (default 127.0.0.1)")
    parser.add_argument("--port", type=int, default=DEFAULT_PORT, help=f"port to listen on (default {DEFAULT_PORT})")
    args = parser.parse_args()

    try:
        main(args.host, args.port)
    except (RuntimeError, OSError) as error:
        sys.exit(f"Error: {error}")
