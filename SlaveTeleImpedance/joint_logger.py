#!/usr/bin/env python3
"""Records the 100 Hz joint diagnostics of slave_ti (UDP, logging only) to a CSV file until Ctrl+C.

python3 joint_logger.py [out.csv] [--port 11063]
Columns: t_s, q1..q7 (rad), dq1..dq7 (rad/s), tau1..tau7 (measured, Nm), cmd1..cmd7 (commanded, Nm),
ext1..ext7 (external torque estimate, Nm); from slave_ti_fb also fb1..fb7 (joint torque feedback, part of cmd, Nm).
"""
import argparse
import socket
import struct

BASE = ["t_s"] + [f"{p}{i}" for p in ("q", "dq", "tau", "cmd", "ext") for i in range(1, 8)]
WITH_FEEDBACK = BASE + [f"fb{i}" for i in range(1, 8)]

parser = argparse.ArgumentParser()
parser.add_argument("out", nargs="?", default="joint_log.csv")
parser.add_argument("--port", type=int, default=11063)
args = parser.parse_args()
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.bind(("127.0.0.1", args.port))
with open(args.out, "w") as f:
    fields = None  # set by the first packet: slave_ti or slave_ti_fb
    try:
        while True:
            data = sock.recv(1024)
            if fields is None and len(data) in (8 * len(BASE), 8 * len(WITH_FEEDBACK)):
                fields = BASE if len(data) == 8 * len(BASE) else WITH_FEEDBACK
                f.write(",".join(fields) + "\n")
            if fields and len(data) == 8 * len(fields):
                f.write(",".join(f"{v:.6g}" for v in struct.unpack(f"<{len(fields)}d", data)) + "\n")
    except KeyboardInterrupt:
        pass
