# Bilateral tele-impedance control

Controller of my Master's thesis. The operator moves a Franka Research 3 (FR3) with a Haption VIRTUOSE 6D and feels the contact forces and
torques of the robot. The stiffness of the robot can be changed online, in the thesis by the stiffness of the operator's own arm, which a
wearable sensor device estimates ([fr3-hand-stiffness-perturbation](https://github.com/sadeghshoushtari/fr3-hand-stiffness-perturbation)).

```text
 VIRTUOSE  --> master.cpp  -- handle pose, 1 kHz ----------------------->  slave.cpp --> FR3
 (hand)    <-- (feedback)  <- external wrench, pose, velocity, stiffness -  (impedance)
                                                                              ^
                             stiffness command, N/m and Nm/rad (UDP 4500) ----+
```

## Status

- The controller was tested on the robot in a longer version (branch `tele-impedance-sensors`, commit f5cc3ca, December 2026).
- This is the same controller, rewritten to be short: one file per program. With all parts switched on and the same scripted signals, both
  programs give the same forces and torques as the longer version, except for about 20 of 80,000 cycles in the slave, most likely because the
  longer version reads its packets in separate threads (`test/run.sh`).
- Some parts of the longer master are left out by default (saturation hold, coupling to the pose of the robot, second filter). They can be
  switched on with `-DPARTS`. **This version has not run on the robot yet**; the test is planned for January 2027 (`test/robot_test_steps.md`).

## Slave: Cartesian impedance control (`slave.cpp`)

1. **Desired pose:** motion of the handle since the start, added to the pose of the robot at that time. Speed limits, and a guard that pulls the
   desired pose back near the joint velocity limits.
2. **Wrench:** `F = [ -Kt e_p - Dt v ;  -Kr e_o - Dr (omega - omega_d) ]`, spring force limited to 30 N, orientation error from quaternions,
   damping scaled with the square root of the stiffness.
3. **Joint torques:** `tau = J^T F + N tau_ns + c`, with a null space term that keeps the elbow in place and the Coriolis torques.
4. **Variable stiffness:** 500 to 1000 N/m and 20 to 40 Nm/rad, with rate limits and an energy tank: an increase is only applied if the energy
   dissipated before pays for it. Without a command for 0.5 s the stiffness goes to 500 N/m and 30 Nm/rad.

## Master: force and torque feedback (`master.cpp`)

1. **Estimated wrench** of the FR3 without its constant error, moment moved to the flange.
2. **Reflection:** small gain in free motion (0.1), larger gain in contact (0.6), so that friction and inertia of the robot are hardly felt.
3. **Damping in contact**, proportional to the felt stiffness. It cancels the energy that the delay of the feedback would give to the hand.
4. **Limits:** 30 N, 1.5 Nm and the change per cycle.

The slave follows only while the deadman switch is pressed, the packets are newer than 50 ms, and the switch was open once after the start.
The settings of the controller are named constants at the top of the two files.

## Build and run

Linux, C++17, CMake, Eigen 3, libfranka, and the Haption library `virtuoseAPI.so` (not in this repository) copied into this folder.

```bash
cmake -B build && cmake --build build
./build/slave                  # terminal 1, Enter moves the robot to its start pose
./build/master                 # terminal 2, wait for "constant force error removed", then press the deadman switch
python3 stiffness_sender.py    # terminal 3, optional: stiffness by hand instead of the sensors
```

If CMake does not find libfranka: `cmake -B build -DFranka_DIR=<build folder of libfranka>`. Without CMake: the `g++` commands at the top of the
two programs.

Ctrl+C ends a program and writes its log (CSV, 100 Hz). `examples_common.*` is example code of Franka.

## Other versions

| Branch | Content |
|---|---|
| `tele-impedance-sensors` | longer version, tested on the robot, basis of the thesis text |
| `contact-saturation-hold` | first version, October 2026, stiffness set with the trigger of the VIRTUOSE |
