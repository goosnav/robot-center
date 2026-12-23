"""Run from the Robot Center root with python3 -m examples.custom."""

import argparse
import json
import threading

from brain.controller import Controller

from .loopback import serve
from .rover import Rover


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--serve",
        action="store_true",
        help="Keep the endpoint open for your own client",
    )
    args = parser.parse_args()
    with serve(Rover()) as (url, code):
        if args.serve:
            print(f"Local virtual rover at {url}\nOne-time code: {code}", flush=True)
            try:
                threading.Event().wait()
            except KeyboardInterrupt:
                return
        with Controller(url, robot="rover", revision="rover-v1") as board:
            board.pair(code)
            board.arm()
            for label, forward, turn in (
                ("straight", 0.5, 0),
                ("left", 0, 0.5),
                ("arc", 0.5, -0.2),
            ):
                board.hold(0.3, forward=forward, turn=turn)
                print(label, json.dumps(board.telemetry()["pose"]))
        print("stopped", json.dumps(board.telemetry()))


if __name__ == "__main__":
    main()
