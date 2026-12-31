#!/usr/bin/env python3
"""Closed loop without robot: simulated hand -> VIRTUOSE -> master -> slave -> FR3 (3 kg) against a wall, real UDP links.
  unshare -rn sh -c "ip link set lo up; python3 closed_loop.py <slave> <master> <work dir> <kt> <delay ms> <grip>"
The hand presses 4 cm (and turns 20 deg) into the wall at 5-6 s, holds, slides to the side at 9-12 s, releases at 14 s; free
strokes from 17 s. Prints force and moment in the hand: mean in the hold, swing (1 s high-passed peak to peak), free motion."""
import math, os, socket, struct, subprocess, sys, time
from pathlib import Path
import numpy as np
slave, master, work, kt, delay, grip = sys.argv[1], sys.argv[2], Path(sys.argv[3]), float(sys.argv[4]), sys.argv[5], sys.argv[6]
work.mkdir(parents=True, exist_ok=True); pose, env = work / "pose.txt", work / "env.txt"
env.write_text("8000 0 0 0 0 0 0 0 0 20 0 0 0 20 0 0 0 20\n"); pose.write_text("0 0 0 0 0 0 1\n")
GRIP = {"light": "0.8 6 150 0.004 0.08 1.5", "firm": "2.0 25 600 0.010 0.30 6"}[grip]   # kg Ns/m N/m kgm2 Nms/rad Nm/rad
for f in ("master_force.txt", "slave_force.txt"): (work / f).unlink(missing_ok=True)
E = dict(os.environ, FRANKA_STUB_HAND=str(env), TI_STUB_POSE=str(pose), TI_STUB_FORCE_LOG=str(work / "master_force.txt"),
         FRANKA_STUB_FORCE_LOG=str(work / "slave_force.txt"), FRANKA_STUB_MOMENT_COUPLING="0.3 0 0.5", FRANKA_STUB_FORCE_DELAY_MS=delay, TI_STUB_HAND=GRIP)
s = subprocess.Popen([slave, "x"], stdin=subprocess.PIPE, cwd=work, env=E, stdout=open(work / "slave.log", "w"), stderr=subprocess.STDOUT, text=True); s.stdin.write("\n"); s.stdin.flush()
m = subprocess.Popen([master], cwd=work, env=E, stdout=open(work / "master.log", "w"), stderr=subprocess.STDOUT)
b = lambda t, a, c: (lambda u: u * u * (3 - 2 * u))(min(max((t - a) / (c - a), 0), 1)); out = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); t0 = time.monotonic(); last = -1
while (t := time.monotonic() - t0) < 26:
    if t - last > .2: out.sendto(struct.pack("<2d", kt, 20 + (kt - 500) / 25), ("127.0.0.1", 4500)); last = t
    a = b(t, 5, 6) * (1 - b(t, 14, 14.5)); f = b(t, 17, 18) * (1 - b(t, 24, 25))
    x, y, r = .04 * a, .08 * a * math.sin(2 * math.pi * .5 * (t - 9)) * b(t, 9, 9.5) * (1 - b(t, 11.5, 12)) + .10 * f * math.sin(2 * math.pi * .7 * t), math.radians(20) * a + math.radians(25) * f * math.sin(2 * math.pi * .5 * t)
    tmp = work / "p.tmp"; tmp.write_text(f"{x:.6f} {y:.6f} 0 0 0 {math.sin(r / 2):.6f} {math.cos(r / 2):.6f}\n"); tmp.replace(pose); time.sleep(.01)
for p in (m, s): p.send_signal(2)
for p in (m, s):
    try: p.wait(5)
    except subprocess.TimeoutExpired: p.kill(); print("KILLED")
d = np.array([[float(v) for v in l.split()] for l in (work / "master_force.txt").read_text().splitlines() if len(l.split()) == 7]); t = d[:, 0]; F, M = np.linalg.norm(d[:, 1:4], axis=1), np.linalg.norm(d[:, 4:], axis=1)
def swing(v, a, c):
    i = (t > a) & (t < c); w = v[i]; k = 100; q = w - np.convolve(np.pad(w, (k // 2, k // 2 - 1), "edge"), np.ones(k) / k, "valid"); return np.ptp(q[20:-20])
w = lambda v, a, c: v[(t > a) & (t < c)]
print(f"hold {w(F,7,9).mean():5.2f} N {w(M,7,9).mean():4.2f} Nm | swing hold {swing(F,7,9):5.2f} N {swing(M,7,9):4.2f} Nm | after sliding {swing(F,12.3,13.9):5.2f} N {swing(M,12.3,13.9):4.2f} Nm | free after release {w(F,15,17).max():5.2f} N | strokes {w(F,19,24).mean():4.2f} N {w(M,19,24).mean():5.3f} Nm, swing {swing(F,19,24):4.2f} N")
