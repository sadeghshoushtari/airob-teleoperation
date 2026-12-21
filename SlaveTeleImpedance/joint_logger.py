#!/usr/bin/env python3
"""Records the 100 Hz joint diagnostics of slave_ti (UDP, logging only) to a CSV file until Ctrl+C.

python3 joint_logger.py [out.csv] [--port 11063]
Columns: t_s, q1..q7 (rad), dq1..dq7 (rad/s), tau1..tau7 (measured, Nm), cmd1..cmd7 (commanded, Nm),
ext1..ext7 (external torque estimate, Nm).
"""
import argparse
import socket
import struct

FIELDS = ["t_s"] + [f"{p}{i}" for p in ("q", "dq", "tau", "cmd", "ext") for i in range(1, 8)]

parser = argparse.ArgumentParser()
parser.add_argument("out", nargs="?", default="joint_log.csv")
parser.add_argument("--port", type=int, default=11063)
args = parser.parse_args()
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.bind(("127.0.0.1", args.port))
with open(args.out, "w") as f:
    f.write(",".join(FIELDS) + "\n")
    try:
        while True:
            data = sock.recv(1024)
            if len(data) == 8 * len(FIELDS):
                f.write(",".join(f"{v:.6g}" for v in struct.unpack(f"<{len(FIELDS)}d", data)) + "\n")
    except KeyboardInterrupt:
        pass
