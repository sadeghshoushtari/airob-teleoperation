#pragma once

#include <array>
#include <cstdint>

#include "teleop_common.hpp"

namespace {

// Communication
constexpr double kControlRateHz = 1000.0;
constexpr uint64_t kMasterStaleNs = 50ULL * 1000ULL * 1000ULL;
constexpr int kFeedbackSendPeriodUs = 1000;
constexpr int kReceiveIdleSleepUs = 100;

// Tool on the flange (load cell + handle), given to the robot with setLoad() before the first motion, so the robot's
// own gravity compensation and its external-force estimate include it (without it the robot sank under the tool,
// 2026-12-09). Centre of mass on the flange axis (+z, out of the flange); inertia about the centre of mass from a
// solid cylinder of this length and radius. kToolMassKg = 0 leaves the robot's load as it is (handle without the
// load cell).
constexpr double kToolMassKg = 0.62;           // kg, weighed on Max 2026-12-14: tool 6.17-6.25 N - no-tool 0.10 N (z)
constexpr double kToolCenterOfMassZM = 0.13;   // m from the flange face, ESTIMATE (half of 26 cm), balance point
constexpr double kToolLengthM = 0.26;          // m
constexpr double kToolRadiusM = 0.04;          // m, ESTIMATE

// Translational impedance
constexpr double kMinimumTranslationalStiffness = 500.0;   // N/m (300 until 2026-12-09)
constexpr double kBaselineTranslationalStiffness = 500.0;  // N/m
constexpr double kMaximumTranslationalStiffness = 1000.0;  // N/m (700 until 2026-12-09)
constexpr double kBaselineTranslationalDamping = 20.0;     // Ns/m
// Since 2026-12-21 (step 19) in free motion on the flange velocity relative to the target velocity (10 Hz low-pass,
// as the rotational damping), on the absolute velocity in contact (fade 6-10 N slave force): on the absolute
// velocity it was a 6 N drag at 0.3 m/s (500 N/m), 2-3x the x joint friction (data/passivity_20261221u).
constexpr double kMaximumStiffnessRate = 200.0;            // N/m/s

// Rotational impedance
constexpr double kMinimumRotationalStiffness = 40.0;       // Nm/rad
constexpr double kBaselineRotationalStiffness = 80.0;      // Nm/rad
constexpr double kMaximumRotationalStiffness = 80.0;       // Nm/rad
constexpr double kBaselineRotationalDamping = 0.5;         // Nms/rad
constexpr double kMaximumRotationalStiffnessRate = 20.0;   // Nm/rad/s

// Tele-impedance input: the stiffness commands of the operator's arm, from the MOSAIC run pipeline
// (fr3-hand-stiffness-perturbation, session_run.json, block ToSlave): 2 doubles, translational stiffness (N/m) and
// rotational stiffness (Nm/rad, effective: the quaternion law above acts with half its gain, so the gain is twice
// the command). They replace the VIRTUOSE trigger. Without a valid command for kStiffnessStaleNs (MOSAIC stopped,
// sensors off), the slave goes to the fallback stiffness, through the same rate limits and energy tank. MOSAIC sends
// at the board's update rate, 5 Hz (one packet every 200 ms), so the timeout is 2.5 packet periods.
constexpr int kStiffnessCommandPort = 4500;
constexpr uint64_t kStiffnessStaleNs = 500ULL * 1000ULL * 1000ULL;
constexpr double kFallbackTranslationalStiffness = kBaselineTranslationalStiffness;  // N/m
constexpr double kFallbackRotationalStiffness = 60.0;  // gain, middle of the range (30 Nm/rad effective)

// Energy tank (energy_tank.hpp): keeps the stiffness changes passive. The impedance's damping fills it; a
// stiffness increase while the robot is away from its reference is paid from it and held when it is empty.
// Scale: raising 300 -> 700 N/m at a 2 cm error needs 0.08 J.
// Switch: build with -DTI_ENERGY_TANK=0 to run without it (stiffness never held; the log still integrates the tank).
#ifndef TI_ENERGY_TANK
#define TI_ENERGY_TANK 1
#endif
constexpr bool kEnableEnergyTank = TI_ENERGY_TANK != 0;
// Capacity: one step 300 -> 700 N/m at the largest error the 35 N collision threshold allows (35 N / 700 N/m =
// 5 cm) needs 1/2 * 400 * 0.05^2 = 0.5 J. -DTI_TANK_INITIAL_J / -DTI_TANK_MAXIMUM_J override for tests.
#ifndef TI_TANK_INITIAL_J
#define TI_TANK_INITIAL_J 0.5
#endif
#ifndef TI_TANK_MAXIMUM_J
#define TI_TANK_MAXIMUM_J 1.0
#endif
constexpr double kTankInitialEnergyJ = TI_TANK_INITIAL_J;
constexpr double kTankMinimumEnergyJ = 0.01;
constexpr double kTankMaximumEnergyJ = TI_TANK_MAXIMUM_J;

// Largest translational spring force (N), below the 35 N collision threshold. Beyond the offset
// kMaxSpringForceN / Kt the spring force stays at this value (saturated spring, still passive).
constexpr double kMaxSpringForceN = 30.0;

// Diagnostics: 100 Hz UDP packet for SlaveTeleImpedance/tank_logger.py (logging only, never read by control).
constexpr int kTeleImpedanceDiagnosticPort = 11061;
constexpr int kTeleImpedanceDiagnosticEveryCycles = 10;
// Joint diagnostics (2026-12-21, step 17a; logging only): 100 Hz packet of 36 doubles for
// SlaveTeleImpedance/joint_logger.py: time, q (7), dq (7), measured torque tau_J (7), commanded torque (7),
// external torque estimate tau_ext_hat_filtered (7). Used to size the joint friction compensation.
constexpr int kJointDiagnosticPort = 11063;

// Joint friction compensation (2026-12-21, step 17b): stick-slip staircase in trans x and rot x/y at 500 N/m.
// Friction measured on Max (data/passivity_20261221m, free motion): Coulomb as seen by the command j1-j7
// 1.66 1.19 2.11 0.92 0.70 0.65 0.40 Nm, breakaway 2.13 1.24 1.38 1.70 0.79 0.62 0.40 Nm. Compensation =
// 60 % of the smaller of the two, times tanh(dq / 0.03 rad/s): always below the real friction, so friction plus
// compensation still dissipates, and it fades to zero at standstill.
constexpr bool kEnableJointFrictionCompensation = true;
// j2 and j4 at 90 % of their sliding friction (2026-12-21, step 18d): the remaining staircase is along x, which j2
// and j4 carry (50 % / 46 %); at 60 % the slave still stuck in 14-29 % of slow x strokes at 500 N/m
// (data/passivity_20261221r-t). Was {1.00, 0.71, 0.83, 0.55, 0.42, 0.37, 0.24}.
constexpr std::array<double, 7> kJointFrictionCompensationNm = {1.00, 1.07, 0.83, 0.83, 0.42, 0.37, 0.24};
constexpr double kJointFrictionVelocityScaleRadps = 0.03;
// Direction from the target motion (2026-12-21, step 18): with tanh(dq) the compensation was zero while a joint was
// stuck, so every stick still needed the full breakaway torque (no reproducible gain, data/passivity_20261221p).
// Now tanh(dq_ref / 0.03 rad/s), dq_ref = damped pseudo-inverse of the Jacobian times the target twist low-passed at
// 10 Hz. Power c * tanh(dq_ref) * dq stays below the friction power when the joint moves with the target, is negative
// when it moves against it, and zero while stuck.
constexpr double kReferenceTwistLowpassAlpha = 0.0609;  // 10 Hz at 1 kHz
// Free motion only (2026-12-21, step 18b, on the step 17a state the user found good apart from the staircase):
// weight 1 - smoothstep(6-10 N) on the slave's external force (10 Hz low-pass). Free strokes stay below 5.4 N in 99 %
// of the samples (data/passivity_20261221k); contact is above 10 N.
constexpr double kFrictionCompensationContactStartN = 6.0;   // N
constexpr double kFrictionCompensationContactEndN = 10.0;    // N
// Fade out with joint speed (2026-12-21, step 18c): with step 18b the joint-velocity guard cut the drive 395 times in
// fast strokes (216 without compensation; data/passivity_20261221r): Franka stays behind, then catches up. Weight
// 1 - smoothstep(30-60 % of the joint's guard limit) on max(|dq_ref|, |dq|); the staircase happens well below 30 %.
constexpr double kFrictionCompensationFadeStartRatio = 0.30;
constexpr double kFrictionCompensationFadeEndRatio = 0.60;
constexpr int kTeleImpedanceConsoleEveryCycles = 1000;

// Forward teleoperation
constexpr bool kEnableTranslationFollowing = true;
constexpr bool kEnableRotationFollowing = true;
constexpr double kPositionScaleX = 1.0;
constexpr double kPositionScaleY = 1.0;
constexpr double kPositionScaleZ = 1.0;
constexpr double kMaxTranslationPerAxisM = 0.80;
constexpr double kMaxRelativeRotationRad = 60.0 * kPi / 180.0;
constexpr double kMaxDesiredLinearSpeedMps = 1.50;
constexpr double kMaxDesiredAngularSpeedRadps = 120.0 * kPi / 180.0;

// Joint-velocity soft guard.
// These are Franka's suggested conservative rectangular FR3 velocity limits.
// The guard starts before those values are reached and smoothly removes the
// Cartesian tracking drive as measured joint speed approaches the stop ratio.
constexpr std::array<double, 7> kJointVelocityGuardLimitsRadps = {
    2.0,
    1.0,
    1.5,
    1.25,
    3.0,
    1.5,
    3.0};
constexpr double kJointVelocityGuardStartRatio = 0.70;
constexpr double kJointVelocityGuardStopRatio = 0.85;

// Nullspace / numerical regularization
constexpr double kNullspaceStiffness = 8.0;
constexpr double kNullspaceDamping = 2.5;
constexpr double kDampedInverseLambda = 0.05;

// Torque / callback limits
constexpr double kMaxDeltaTorquePerCycleNm = 1.0;
constexpr double kMinimumCallbackDtS = 0.0005;

// Franka startup
constexpr std::array<double, 7> kInitialJointConfiguration = {
    0.0,
    -kPi / 4.0,
    0.0,
    -3.0 * kPi / 4.0,
    0.0,
    kPi / 2.0,
    kPi / 4.0};

constexpr double kInitialMotionSpeedFactor = 0.35;
constexpr double kCollisionThreshold = 35.0;

}  // namespace