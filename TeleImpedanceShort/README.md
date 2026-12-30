# Short teleoperation programs (local, not the version of the thesis)

**Test version, branch `short-version`. The thesis describes the frozen version (`tele-impedance-sensors`, f5cc3ca) until the author decides
after the robot test of 7 January 2027.**

`master.cpp` (VIRTUOSE) and `slave.cpp` (FR3), each complete in one file. `examples_common.*` is Franka's example code.
The block "Connection between master and slave" stands in both files and has to be the same; `test/check_names.py` checks it.
The two only work together, not with the frozen programs (other packets). Ctrl+C ends a program; each one then writes its log (`master_<time>.csv`, `slave_<time>.csv`, 100 Hz, unix time).

## Build and run (robot PC, copy `virtuoseAPI.so` into this folder first)

    g++ -std=c++17 -O2 -Wall -Wextra slave.cpp examples_common.cpp -I/usr/include/eigen3 -o slave -lfranka -pthread
    g++ -std=c++17 -O2 -Wall -Wextra master.cpp -I/usr/include/eigen3 ./virtuoseAPI.so -Wl,-rpath,$PWD -o master
    ./slave 169.254.105.210        # terminal 1, Enter moves the robot to the start pose
    ./master                       # terminal 2, wait for "constant force error removed", then press the deadman switch

Stiffness: MOSAIC, or `python3 stiffness_sender.py` from the old folder. Without it: 500 N/m, 30 Nm/rad.

## Test on the robot, one change per step

Same movements every time: free motion slow and fast, press at 500 and 1000 N/m, press and slide, turn free and in contact.
If a step is worse, go back one step and keep that part.

| Step | Build | Change |
|---|---|---|
| 0 | `master.cpp -DPARTS=127` | behaves like the frozen version |
| 1 | `-DPARTS=126` | saturation hold off |
| 2 | `-DPARTS=124` | second low pass filter off |
| 3 | `-DPARTS=120` | coupling off for moving |
| 4 | `-DPARTS=96` | coupling and old moment damping off for turning, one simple turning damping instead |
| 5 | `-DPARTS=64` | same damping in all directions. Watch fast strokes: they may get a little rougher |
| 6 | no option | contact weight of the moment from the filtered force |
| 7 | `slave.cpp -DFRICTION=1` | help against the stick-slip along x, only in free motion (fades out at 4-8 N). First 500 N/m free, slow strokes along x, then light contact with a relaxed hand |

After the tests the options that lost are deleted: `PARTS` and `FRICTION` disappear from the code.

`test/run.sh` compares both programs with the frozen ones without a robot, `test/closed_loop.py` runs them against a simulated hand and wall.

Names: the constants have the words of the parameter tables of the thesis (2.1.2, 2.1.3), the variables the symbols of its
equations. `python3 test/check_names.py` compares both tables with the code (reads only).

Stiffness commands: two doubles (N/m, Nm/rad) to UDP 4500, from MOSAIC or from `TeleImpedanceTest/stiffness_sender.py`, only one of them at a time.
Packets of another length are ignored.
