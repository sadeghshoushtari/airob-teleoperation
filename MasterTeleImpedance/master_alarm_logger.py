#!/usr/bin/env python3
"""Records the VIRTUOSE alarm bits of master_ti (UDP, 100 Hz, logging only) to a CSV file until Ctrl+C.

python3 master_alarm_logger.py [out.csv] [--port 11062]

Fields: time since the master started (s), teleoperation active, alarm bits (0x4000 overheat: the device reduces the
force; 0x8000 saturate: a command exceeded its limits).
"""
import argparse
import socket
import struct

FIELDS = ("t_s", "active", "virtuose_alarm")

parser = argparse.ArgumentParser()
parser.add_argument("out", nargs="?", default="master_alarm_log.csv")
parser.add_argument("--port", type=int, default=11062)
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
                f.flush()
    except KeyboardInterrupt:
        pass
