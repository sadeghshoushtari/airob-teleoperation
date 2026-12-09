# Tele-impedance from the operator's arm (branch `tele-impedance-sensors`)

This branch replaces the VIRTUOSE trigger with the stiffness of the operator's arm, measured by the wearable
elastography device and computed by the MOSAIC run pipeline of
[fr3-hand-stiffness-perturbation](https://github.com/sadeghshoushtari/fr3-hand-stiffness-perturbation)
(`mosaic/session_run.json`). The baseline controller (`Master/`, `Slave/`) is on branch `main`; this branch holds only the tele-impedance versions.

```text
  board (biceps, triceps) -> MOSAIC run pipeline -> UDP 4500: Kt (N/m), Kr (Nm/rad) -> SlaveTeleImpedance
                                                                                         | energy tank
                                                                     feedback[21] = applied Kt
                                                                                         v
                                                       MasterTeleImpedance: backward coupling follows Kt,
                                                       spring continued beyond the slave's 30 N force limit
```

## SlaveTeleImpedance

`slave_ti.cpp` is the baseline `Slave/slavev.cpp` (branch `main`) with four changes:

1. **Input.** Two doubles on UDP port 4500 from MOSAIC (block `ToSlave`, 5 Hz): translational stiffness (N/m) and
   rotational stiffness (Nm/rad, effective). The rotational gain of the slave's quaternion law is twice the
   effective stiffness (for small angles the law acts with half its gain), so 20-40 Nm/rad = gain 40-80. The
   translation and the rotation are set separately (the trigger version derived the rotation from the translation).
   Both are clamped to the slave's ranges (500-1000 N/m since 2026-12-09, before 300-700; gain 40-80) and pass the existing rate limits
   (200 N/m/s, 20 gain/s).
2. **Fallback.** Without a valid command for 0.5 s (2.5 MOSAIC periods: MOSAIC stopped, sensors off), the slave
   goes to 500 N/m and gain 60 (30 Nm/rad), through the same rate limits and the tank.
3. **Energy tank** (`energy_tank.hpp`, Ferraguti, Secchi and Fantuzzi, ICRA 2013). The impedance stores
   V = 1/2 Kt |e|^2 + 2 Kg (1 - w). Raising a stiffness while the robot is away from its reference adds
   1/2 dKt |e|^2 + 2 dKg (1 - w) without energy entering through the robot: the only way a variable stiffness makes
   the controller non-passive. The damping of the impedance fills the tank with the energy it dissipates; each
   stiffness change takes its energy from the tank (a decrease returns it); an increase the tank cannot pay for is
   scaled down so that the tank stops at its minimum. The storage V + T then grows at most by the energy that enters
   through the robot. Tank: 0.5 J at start, 0.01-1.0 J. One step 300 -> 700 N/m at the largest error the 35 N
   collision threshold allows (5 cm) needs 0.5 J.

4. **Force limit, continued on the master.** The translational spring force is limited to `kMaxSpringForceN`
   (`slave_config.hpp`, 30 N, below the 35 N collision threshold): beyond the offset 30 N / Kt the slave keeps
   30 N, so the robot never reaches its collision reflex (without the limit it stopped repeatedly on
   2026-12-09). The limited spring is the gradient of a potential, so it stays passive. With the limit alone the
   force went flat and the operator's hand sank into the contact (step 0 logs); so the master adds the spring
   force the slave may not apply (`kEnableBeyondLimitSpring`, `master_config.hpp`): force gain x Kt x (offset -
   30 N / Kt) along the master-slave offset, up to the VIRTUOSE's 30 N ceiling. The felt wall keeps its
   stiffness (0.6 x Kt, e.g. 420 N/m at 700) beyond the limit. The rotation is not limited (contact moments of about 6 Nm
   on 2026-11-23, threshold 35 Nm).

Switch: `kEnableEnergyTank` (build with `-DTI_ENERGY_TANK=0` to run without it; the log still integrates the tank,
so it shows the energy the stiffness changes inject).

Diagnostics: 100 Hz UDP packet to port 11061 (logging only). Record it with
`python3 SlaveTeleImpedance/tank_logger.py run.csv`: time, input live, MOSAIC commands, rate-limited targets, applied
stiffnesses, tank energy, energy injected and harvested, spring energy, tank holding an increase, teleoperation
active, energy that entered through the robot. The terminal prints the input state, the commanded and applied
stiffnesses and the tank once per second.

The energy tank is the passivity controller of the variable stiffness. The force feedback has its own passivity layer
at the master (below): even with master and slave on one workstation and no network delay, the loop has lags (the
external-wrench estimate, the master's filter and slew limit, sampling) that can make the feedback give the operator
energy.

## MasterTeleImpedance

`master_ti.cpp` is the baseline `Master/masterv.cpp` (branch `main`) without the trigger: the backward coupling (the spring that lets the FR3 move
the VIRTUOSE) follows the translational stiffness the slave applies (feedback[21]) over the same ranges as the
trigger did: 500..1000 N/m (300..700 until 2026-12-09) -> 5..15 N/m and 0.5..1.5 Nm/rad, with the existing rate limits. Slot 11 of the command
packet carries the slave's stiffness for the logs; SlaveTeleImpedance does not read it.

### Passivity

Master and slave run on one PC and exchange their packets over loopback (127.0.0.1), so there is no communication
delay. A passivity layer on both sides (the two-layer tanks of Franken et al., IEEE T-RO 2011) or on both ports (time
domain passivity, used by Laghi et al., IROS 2017 and IJRR 2019, for tele-impedance with force feedback) is there for
that delay. What can create energy here is the slave's changing stiffness, and the slave's energy tank pays for it
(Ferraguti et al., ICRA 2013). The master is the baseline wrench (reflection gain 0.6, backward coupling, directional
damping, filter, slew limit, saturation hold) plus the spring beyond the slave's force limit and, since step 7, a
contact damping along the contact force that grows with the felt wall (0.05 s x 0.6 x Kt: 15 Ns/m at 500 N/m, 30 Ns/m
at 1000 N/m, faded in at 3.5-6 N). The feedback lags the hand by some tens of ms, and without it a relaxed arm
bounced on the wall at about 2.3 Hz at 750-1000 N/m (step 6).

A master feedback tank and a buzz-band damper (commit 277786d) were removed on 2026-12-09. On the robot the tank's cut
switched on and off on an empty tank and shook the VIRTUOSE at 25-40 Hz (step 3), and without both the contacts at
500-1000 N/m were steady (steps 4 to 5b). In the simulation with a light grip, force reflection 0.8 oscillated
without them (table below), so a higher gain needs a robot test first.

Diagnostics: the VIRTUOSE alarm bits (0x4000 overheat, 0x8000 saturate) at 100 Hz on UDP port 11062 (logging only),
recorded with `python3 MasterTeleImpedance/master_alarm_logger.py master_alarm.csv`. The terminal line every 0.2 s
ends with the overheat and saturate time. The 106-double diagnostics for the teleop logger are unchanged.

## Build (robot PC)

In VS Code: File > Open Workspace from File > `thesis.code-workspace` (this repository next to
`fr3-hand-stiffness-perturbation`, `mosaic-2.0`, `mosaic_models` and `mosaic_logs` in the thesis folder);
Ctrl+Shift+B builds slave_ti, master_ti, perturbation and MOSAIC with our blocks. On the command line:

```bash
cd SlaveTeleImpedance
g++ -std=c++17 -O2 -Wall -Wextra slave_ti.cpp examples_common.cpp -I. -I../Common -I/usr/include/eigen3 \
    -o slave_ti -lfranka -pthread
cd ../MasterTeleImpedance
cp <path>/virtuoseAPI.so .   # the VIRTUOSE library is not in git
g++ -std=c++17 -O2 -Wall -Wextra master_ti.cpp -I. -I../Common -I/usr/include/eigen3 ./virtuoseAPI.so \
    -Wl,-rpath,$(pwd) -o master_ti -pthread
```

## Run

1. MOSAIC with `session_run.json` (fr3-hand-stiffness-perturbation; sensors on, session reference set).
2. `./slave_ti <franka-ip>`, then `./master_ti`, as with the baseline.
3. Optional: `python3 SlaveTeleImpedance/tank_logger.py run.csv` and
   `python3 MasterTeleImpedance/master_alarm_logger.py master_alarm.csv`.

Without MOSAIC the slave runs at the fallback stiffness (500 N/m, 30 Nm/rad) and prints `input FALLBACK`.

Hardware test of the stiffness input and the tank without the sensors (the trigger no longer sets the stiffness):
`python3 TeleImpedanceTest/stiffness_sender.py` sends a level typed by hand (0 = 500 N/m, 20 Nm/rad; 1 = 1000 N/m,
40 Nm/rad) at 5 Hz to port 4500, as MOSAIC does; `--steps 4` alternates 0 and 1 every 4 s. When it stops, the slave
returns to the fallback 0.5 s later.

## Tests (no robot)

`python3 TeleImpedanceTest/run_tank_tests.py [work dir]` builds master_ti against a VIRTUOSE stub and slave_ti
against a libfranka stub (end effector as a 3 kg body, identity Jacobian, environment spring from a file) and runs
the real UDP links with the commands at 5 Hz. The stub's reported moment contains the force-to-moment coupling the
master compensates (`FRANKA_STUB_MOMENT_COUPLING`); the VIRTUOSE stub can simulate the
operator's hand (`TI_STUB_HAND`: a light grip of 0.5 kg, 8 Ns/m, 200 N/m around the intended pose) and the robot stub
can report its external wrench late (`FRANKA_STUB_FORCE_DELAY_MS`). It takes about 8 minutes:

The scenarios still command 300-700 N/m (the slave's range until 2026-12-09).

| Scenario | Result (2026-11-23) |
|---|---|
| free space, commands 300 <-> 700 N/m, 20 <-> 40 Nm/rad | applied 700 N/m / gain 80 and back, rate 200 N/m/s, input live between packets |
| commands stop, then resume | fallback 500 N/m, gain 60, 0.4 s after the last packet; resumes at 600 N/m |
| contact 3 cm into 3000 N/m, operator alternates every 2.5 s | tank 0.47-0.5 J, never below its minimum |
| tank of 0.05 J, step 300 -> 700 N/m 4 cm into a 10000 N/m wall | tank holds the step at 353 N/m and stops at 0.01 J; without the tank the step goes through and the integrated tank goes to -0.24 J (energy created) |
| master 7 cm into a 10000 N/m wall, step 300 -> 700 N/m | slave force rises to 30.0 N and stays there for the whole contact (without the limit: 34.4 N, the tank holding the stiffness at 517 N/m) |
| master moving 4 cm / 15 deg at 0.5 Hz, commands jumping | stable, tank 0.5-1.0 J, master force below 0.1 N |
| every scenario | storage (spring + tank) grew at most by the energy entering through the robot (largest excess 0.02 mJ) |
| hand presses 3 cm (light grip), no delay | steady hold force, 4.02 N, not dropped |

Higher reflection gains (simulation of 2026-11-23, the same press with a light grip; force / torque gain; "with it" =
the master tank and buzz-band damper removed on 2026-12-09):

| Gains | Without the passivity layer | With it |
|---|---|---|
| 0.6 / 0.5 (current) | steady | steady, the same force; the layer stays idle |
| 0.8 / 0.75 | oscillates (slave force swing 22 N) | passive; residual swing 0.9-1.0 N at 8 Hz on the VIRTUOSE |
| 1.0 / 1.0 | oscillates (slave force swing 29 N) | passive; residual swing 0.9-1.6 N at 8 Hz |

With 5 ms extra delay the result is the same. With a firm grip (1 kg, 15 Ns/m, 500 N/m) all three are steady
without the layer, and the layer stays idle. The hand parameters are assumptions; on the robot the gains should be
raised in steps on the robot, with the loggers recording.

Real data through the real pipeline (2026-11-21): the board recording of the calibration run of 2026-11-19 replayed
in real time into the MOSAIC run pipeline (with that run's model), its commands into slave_ti and master_ti in
simulation. The slave applied the commands continuously (no fallback in 258 s), always within 300-700 N/m and
20-40 Nm/rad; mean applied stiffness per trial: relaxed 318 / 301 N/m, medium 656 / 506 N/m, max 647 / 670 N/m
(rotation 20.9 / 20.0, 37.8 / 30.3, 37.3 / 38.5 Nm/rad).

Both slaves compile against the libfranka 0.13.3 headers; master_ti against the VIRTUOSE header in `MasterTeleImpedance/`.

Hardware test (2026-11-23, `stiffness_sender.py`, contact with foam): the commands reached the slave and the fallback
worked; in contact the tank paid 2.4 J of stiffness increases and held one at 596 N/m at its minimum. Two reflex
stops: a joint velocity violation during light, making-and-breaking contact, and a Cartesian reflex when the force
reached 35.5 N while the stiffness rose in deep contact (the force limit, change 4, came after this test).
