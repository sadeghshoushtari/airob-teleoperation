#!/usr/bin/env python3
"""Compares the parameter tables of the thesis (2.1.2, 2.1.3) with the constants of the short programs. Reads only."""
import math, re, sys
REPORT = "/mnt/c/Users/Sadegh/Desktop/Thesis Report/overleaf/sections/02_Methodology.tex"
CODE = sys.path[0] + "/../"
OLD = "old part"  # only compiled with -DPARTS
TABLE = {  # words at the start of the table row: names in the code
    "slave": {
        "Translational stiffness $K": "kKtMin kKtMax", "Spring force limit": "kSpringForceLimit", "Translational damping at": "kDt",
        "Translational stiffness rate limit": "kKtRateLimit", "Rotational gain $K": "kKrMin kKrMax",
        "Effective rotational": "kKrMin/2 kKrMax/2", "Rotational damping at": "kDr", "Rotational gain rate limit": "kKrRateLimit",
        "Stiffness command timeout": "kStiffnessTimeout", "Fallback": "kFallbackKt kFallbackKr", "Translation limit": "",
        "Relative rotation limit": "kRelativeRotationLimit/kDeg", "Reference speed limits": "kReferenceSpeedLimit kReferenceAngularSpeedLimit/kDeg",
        "Velocity guard": "kVelocityGuardStart kVelocityGuardStop", "Null space": "kNullSpaceStiffness kNullSpaceDamping",
        "Damped inverse factor": "kDampedInverseFactor", "Torque change limit": "kTorqueChangeLimit",
        "Master command timeout": "kPacketTimeout*1000", "Collision thresholds": "kCollisionThreshold"},
    "master": {
        "Constant error": "kConstantErrorWait kConstantErrorSamples", "Force reflection gain": "kForceGainFree kForceGainContact",
        "Moment reflection gain": "kMomentGainFree kMomentGainContact", "Transition of $g_\\mathrm{t}$": "kForceGainStart kForceGainEnd",
        "Transition of $g_\\mathrm{r}$": "kMomentGainForceStart kMomentGainForceEnd kMomentGainMomentStart kMomentGainMomentEnd",
        "Low pass filter": "kLowPass", "Transition of the spring": "kBeyondLimitStart kBeyondLimitEnd",
        "Coupling stiffness $K_\\mathrm{c}$": "kKcMin kKcMax", "Coupling stiffness $K_\\mathrm{c,r}$": "kKcrMin kKcrMax",
        "Coupling damping": "kDc kDcr", "Coupling error limits": "kCouplingErrorLimit kRotationalCouplingErrorLimit/kDeg",
        "Rotational coupling dead zone": "kRotationalCouplingDeadZone/kDeg", "Damping time": "kDampingTime",
        "Damping without contact": "kDampingWithoutContact kMomentDamping", "Transition of the perpendicular": "kPerpendicularStart kPerpendicularEnd",
        "Damping thresholds": "kForceDampingThreshold kMomentDampingThreshold", "Filter factor": "kOutputFilterFactor",
        "Rate limits of the output": "kForceRateLimit kMomentRateLimit", "Output limits": "kForceLimit kMomentLimit",
        "Feedback timeout": "kPacketTimeout*1000"}}

def constants(name):
    values, old = {}, set()
    for file in ("common.hpp", name + ".cpp"):
        in_old = False
        for line in open(CODE + file):
            if line.startswith("#"): in_old = line.startswith("#if PARTS")
            if not re.match(r"constexpr (double|int|float) ", line): continue
            for n, v in re.findall(r"(k[A-Z]\w*) = ([^,;]+)", line):
                values[n] = eval(v.replace("M_PI", str(math.pi)).rstrip("f"), {}, values)
                if in_old: old.add(n)
    return values, old

report, bad = open(REPORT).read(), 0
for name, rows in TABLE.items():
    t = report[report.index(f"Parameters of the {name} controller."):]
    t = t[t.index(r"\hline"):t.index(r"\end{tabular}")]
    values, old = constants(name)
    for row in re.findall(r"^\s*(\S.*?) & (.*?) & .*?\\\\", t, re.M):
        if row[0].startswith("Parameter"): continue
        key = max((k for k in rows if row[0].startswith(k)), key=len, default=None)
        if key is None: print(f"{name}: NOT IN THE LIST  {row[0]}"); bad += 1; continue
        want = [float(x) for x in re.findall(r"\d+(?:\.\d+)?", row[1])]
        have = [eval(e, {}, values) for e in rows[key].split()]
        ok = not have or len(have) == len(want) and all(abs(a - b) < 1e-9 for a, b in zip(want, have))
        bad += not ok
        note = "removed in the short version" if not have else OLD if set(re.findall(r"k[A-Z]\w*", rows[key])) & old else ""
        print(f"{name:6s} {'ok ' if ok else 'BAD'} {row[0][:52]:52s} {row[1][:22]:22s} {rows[key]}  {note}")
print("all rows agree" if not bad else f"{bad} rows differ")
sys.exit(bad > 0)
