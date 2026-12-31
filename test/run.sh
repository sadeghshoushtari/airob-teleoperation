#!/usr/bin/env bash
# Compares both programs with the longer version tested on the robot (f5cc3ca, branch tele-impedance-sensors), without robot and VIRTUOSE:  test/run.sh [work dir]
# 1. master and 2. slave: the same scripted signals (80 s, every ms), largest difference of the output
set -e
here=$(cd "$(dirname "$0")/.." && pwd); A=$here; W=${1:-/tmp/teleop_short_test}; mkdir -p $W; cd $here
for f in SlaveTeleImpedance/{slave_ti.cpp,slave_config.hpp,energy_tank.hpp,slave_control_utils.hpp,examples_common.h,examples_common.cpp} \
         MasterTeleImpedance/{master_ti.cpp,master_config.hpp,master_runtime.hpp} Common/{teleop_common,teleop_math,teleop_runtime}.hpp; do
  git -C $A show f5cc3ca:$f > $W/$(basename $f); done
g="g++ -std=c++17 -O2 -I/usr/include/eigen3 -pthread"
$g -DOLD $W/master_ti.cpp test/virtuose_script.cpp -I$W -I. -Itest -o $W/master_frozen
$g -DPARTS=127 master.cpp test/virtuose_script.cpp -I. -Itest -o $W/master_short
$g -DOLD $W/slave_ti.cpp $W/examples_common.cpp -I$W -Itest/scripted -o $W/slave_frozen
$g slave.cpp examples_common.cpp -I. -Itest/scripted -o $W/slave_short
cd $W
for p in master_frozen master_short slave_frozen slave_short; do  # each in its own network, so the ports do not clash
  (echo | SCRIPT_OUT=$W/$p.txt unshare -rn sh -c "ip link set lo up; $W/$p x" > $p.log 2>&1) & done; wait
python3 - <<'P'
import numpy as np
for a in ("master", "slave"):
    x, y = np.loadtxt(a + "_frozen.txt"), np.loadtxt(a + "_short.txt"); n = min(len(x), len(y)); d = np.abs(x[:n, 1:] - y[:n, 1:]).max(1)
    print(f"{a}: {n} cycles, largest value {np.abs(x[:, 1:]).max():.1f}, largest difference {d.max():.4f} (N, Nm), above 0.03 in {(d > .03).sum()} cycles")
P
