# Test on the robot, one change per step

Step 0 behaves like the version tested on the robot (f5cc3ca). Each step leaves one more part out.
Same movements every time: free motion slow and fast, press at 500 and 1000 N/m, press and slide, turn free and in contact.
If a step is worse, go back one step and keep that part.

Build of each step, for example step 1: `cmake -B build -DPARTS=126 -DFRICTION=0 && cmake --build build`. CMake remembers the last numbers, so always
give both and check the printed line `PARTS=126 FRICTION=0`.

| Step | Build | Change |
|---|---|---|
| 0 | `-DPARTS=127` | behaves like the version f5cc3ca |
| 1 | `-DPARTS=126` | saturation hold off |
| 2 | `-DPARTS=124` | second low pass filter off |
| 3 | `-DPARTS=120` | coupling off for moving |
| 4 | `-DPARTS=96` | coupling and old moment damping off for turning, one simple turning damping instead |
| 5 | `-DPARTS=64` | same damping in all directions. Watch fast strokes: they may get a little rougher |
| 6 | `-DPARTS=0` | contact weight of the moment from the filtered force |
| 7 | `-DPARTS=0 -DFRICTION=1` | help against the stick-slip along x, only in free motion (fades out at 4-8 N). First 500 N/m free, slow strokes along x, then light contact with a relaxed hand |

After the tests the options that are not needed are deleted: `PARTS` and `FRICTION` disappear from the code.
