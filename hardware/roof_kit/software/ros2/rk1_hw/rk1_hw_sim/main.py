# SPDX-License-Identifier: Apache-2.0
"""Runs both simulated boards until Ctrl-C or SIGTERM."""
import argparse
import os
import signal
import threading

from .boards import NavBoard, PowerBoard
from .rk_proto import TimeState


def main():
    a = argparse.ArgumentParser(description=__doc__)
    a.add_argument('--power', default='/tmp/rk1_sim/rk_pwr', help='name of the device that plays RK-PWR')
    a.add_argument('--nav', default='/tmp/rk1_sim/rk_nav', help='name of the device that plays RK-NAV')
    a.add_argument('--time-state', default='LOCKED', choices=[s.name for s in TimeState])
    args, _ = a.parse_known_args()    # ros2 launch adds its own arguments
    done = threading.Event()
    for s in (signal.SIGINT, signal.SIGTERM):
        signal.signal(s, lambda *_: done.set())
    for path in (args.power, args.nav):
        os.makedirs(os.path.dirname(path), exist_ok=True)
    boards = [PowerBoard(args.power), NavBoard(args.nav, TimeState[args.time_state])]
    for b in boards:
        b.start_thread()
    print(f'simulated boards on {args.power} and {args.nav}', flush=True)
    done.wait()
    for b in boards:
        b.stop()
    return 0
