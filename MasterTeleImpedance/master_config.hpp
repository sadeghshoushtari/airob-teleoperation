#pragma once

#include <array>
#include <cstddef>

#include "teleop_common.hpp"

namespace {

// Timing / communication
constexpr double kLoopHz = 1000.0;
constexpr double kFeedbackStaleMs = 50.0;
constexpr float kVirtuoseApiTimeoutS = 0.05f;

// Backward controller enables
constexpr bool kEnableBackwardPositionCoupling = true;
constexpr bool kEnableBackwardRotationCoupling = true;
constexpr bool kEnableDirectionalForceDamping = true;
constexpr bool kEnableDirectionalTorqueDamping = true;
constexpr bool kEnableForceReflection = true;
constexpr bool kEnableTorqueReflection = true;

// Backward translational coupling
constexpr double kMinimumBackwardPositionStiffness = 5.0;      // N/m
constexpr double kBaselineBackwardPositionStiffness = 10.0;    // N/m
constexpr double kMaximumBackwardPositionStiffness = 15.0;     // N/m
constexpr double kBaselineBackwardPositionDamping = 1.0;       // Ns/m
constexpr double kMaximumBackwardPositionStiffnessRate = 5.0;  // N/m/s
constexpr double kMaxBackwardPositionErrorM = 0.10;            // m

// Backward rotational coupling
constexpr double kMinimumBackwardRotationStiffness = 0.5;      // Nm/rad
constexpr double kBaselineBackwardRotationStiffness = 1.00;    // Nm/rad
constexpr double kMaximumBackwardRotationStiffness = 1.50;     // Nm/rad
constexpr double kBaselineBackwardRotationDamping = 0.15;      // Nms/rad
constexpr double kMaximumBackwardRotationStiffnessRate = 0.5;  // Nm/rad/s
constexpr double kMaxBackwardRotationErrorRad = 30.0 * kPi / 180.0;
constexpr double kMinBackwardRotationErrorRad = 2.0 * kPi / 180.0;

// Selective directional damping
constexpr double kDirectionalLinearDamping = 1.0;       // Ns/m
constexpr double kDirectionalAngularDamping = 0.25;      // Nms/rad
constexpr double kDirectionalForceThresholdN = 0.5;     // N
constexpr double kDirectionalTorqueThresholdNm = 1.5;   // Nm
// Contact damping along the contact force, added to kDirectionalLinearDamping (since 2026-12-09, step 7): the felt
// wall (gain x Kt) times this time, faded in with the contact detector (3.5-6 N): 15 Ns/m at 500 N/m, 30 Ns/m at
// 1000 N/m. The force feedback lags the hand by some tens of ms, so a relaxed arm bounced on the wall at about 2.3 Hz
// at 750-1000 N/m (step 6 logs); the damping must exceed wall stiffness x lag. On the worst bounce of step 6, 0.05 s
// takes out the energy the feedback gave (1.33 vs 1.35 J); the arm's own damping is the margin.
// 0.05 -> 0.10 s (2026-12-14, step 9): firm 5-9 s holds at 1000 N/m with the tool on the slave grew a 2 Hz swing
// (0.5 -> 3.7 N); in those holds the felt force lagged the hand by about 70 ms and the feedback gave 1.0-1.5 J while
// 0.05 s took out 0.17-0.32 J. Now 30 Ns/m at 500 N/m, 60 Ns/m at 1000 N/m, in contact only.
// Every direction (2026-12-21, step 10): press-and-slide runs at 500-875 N/m (data/passivity_20261221b, c) shook in
// the sliding direction; in the 1.5-5 Hz band the feedback gave the hand +0.33 / +0.91 J sideways, +0.11 / +0.14 J
// along the force, and both runs ended in a Franka joint-velocity stop while sliding. Sliding in contact now feels a
// drag of this damping x speed (about 10 N at 875 N/m and 0.2 m/s).
constexpr double kContactDampingTimeS = 0.10;           // s
// Sideways part only in clear contact (2026-12-21, step 11): with step 10 the 3.5-6 N weight let the force estimate of
// fast free motion (0.3-0.4 m/s strokes: above 3.5 N in 21 % of the samples, up to 9.8 N) switch the damping on, in
// bursts of about 6.5 N that the force step limit turned into steps (data/passivity_20261221e). In contact the slave
// force was 13.6 N median; below 8 N sliding keeps only the damping along the force.
constexpr double kSidewaysContactDampingStartN = 8.0;   // N
constexpr double kSidewaysContactDampingEndN = 12.0;    // N
// Along the force from 6-10 N (2026-12-21, step 15; it used the torque reflection ramp, 3.5-6 N): after step 14 the
// filtered force of fast free strokes was still above 3.5 N in 23 % of the samples (slave lag), and the damping
// switched on slowly in free motion (0.7-1.0 N ripple; data/passivity_20261221j). Light touches below 6 N keep only
// kDirectionalLinearDamping.
constexpr double kAlongContactDampingStartN = 6.0;      // N
constexpr double kAlongContactDampingEndN = 10.0;       // N

// Wrench reflection (-DTI_FORCE_REFLECTION_GAIN overrides for tests)
#ifndef TI_FORCE_REFLECTION_GAIN
#define TI_FORCE_REFLECTION_GAIN 0.6
#endif
constexpr double kForceReflectionGain = TI_FORCE_REFLECTION_GAIN;
// Contact-weighted force reflection (2026-12-21, step 16): after step 15 the felt ripple in free strokes was the
// reflected slave force itself, 1.6 N mean + 0.5-0.6 N below 10 Hz (the slave's lag, inertia and joint sticking in
// the Franka estimate; data/passivity_20261221k). Gain 0.1 in free motion, kForceReflectionGain in contact, smoothstep
// on the 10 Hz low-passed slave force (free strokes: 99 % below 5.4 N; contact median 25 N). The beyond-limit spring
// and the contact damping keep the full gain.
constexpr double kFreeSpaceForceReflectionGain = 0.10;
constexpr double kForceReflectionContactStartN = 6.0;   // N
constexpr double kForceReflectionContactEndN = 10.0;    // N

// 100 Hz UDP packet of the VIRTUOSE alarm bits (logging only), recorded by master_alarm_logger.py.
constexpr int kAlarmDiagnosticPort = 11062;
constexpr int kAlarmDiagnosticEveryCycles = 10;

// Empirical force-to-moment cross-coupling compensation.
// Identified from the locked-orientation translation test.
// The vector is expressed in the Franka O frame and is an empirical
// compensation model, not physical tool geometry.
constexpr bool kEnableMomentCompensation = true;
constexpr double kMomentCompensationScale = 1.0;
constexpr std::array<double, 3> kMomentCompensationVectorO = {
    0.405,
    0.071,
    0.205};
// Lever = live flange position (2026-12-21, step 12). In contact (data/passivity_20261221f, g) the moment rms left
// after r x F was 4.5-5.4 Nm with the fixed vector above and 1.6-1.8 Nm with r = flange + tool tip: the moment is
// taken about the base origin. With r = flange position the fed-back moment is the moment about the flange, which
// correlated 0.94-0.96 with the moment of a tool-tip contact. The fixed vector is used only without valid feedback.
constexpr bool kMomentCompensationUseFlangePosition = true;

// Contact-aware rotational reflection.
// Free-space residuals receive only the minimum gain.
// Strong force or moment contact smoothly raises the gain to the maximum.
constexpr double kMinimumTorqueReflectionGain = 0.05;
#ifndef TI_TORQUE_REFLECTION_GAIN_MAX
#define TI_TORQUE_REFLECTION_GAIN_MAX 0.50
#endif
constexpr double kMaximumTorqueReflectionGain = TI_TORQUE_REFLECTION_GAIN_MAX;  // -D overrides for tests

// Raised from the first experiment so free-space estimator excursions do not
// falsely look like contact. These thresholds are applied to the debiased
// Franka wrench estimate.
constexpr double kTorqueReflectionForceRampStartN = 3.5;    // N
constexpr double kTorqueReflectionForceRampEndN = 6.0;      // N
constexpr double kTorqueReflectionMomentRampStartNm = 2.3;  // Nm
constexpr double kTorqueReflectionMomentRampEndNm = 3.5;    // Nm

// Virtuose command limits
// Beyond the slave's spring force limit (kMaxSpringForceN in SlaveTeleImpedance/slave_config.hpp; keep the two
// equal) the slave's force stays flat, so the hand would sink into the contact. The master adds the spring force the
// slave may not apply: force gain x Kt x (offset - limit / Kt), along the master-slave offset. The wall keeps the
// stiffness felt below the limit, up to the device ceiling; the robot never pushes harder than the limit.
constexpr bool kEnableBeyondLimitSpring = true;
constexpr double kSlaveSpringForceLimitN = 30.0;
// Only while the slave really pushes at its limit: faded in by the slave's measured force (2026-12-14). In fast free
// motion the slave lags the VIRTUOSE by more than limit / Kt (30 mm at 1000 N/m), and without this gate the term
// pulled the hand with up to 30 N without any contact (push test at 1000 N/m, fast release from a 30 N press).
constexpr double kBeyondLimitGateStartN = 21.0;  // N, 0.7 x the limit
constexpr double kBeyondLimitGateEndN = 27.0;    // N, 0.9 x the limit

constexpr double kDeviceForceCeilingN = 30.0;
constexpr double kDeviceTorqueCeilingNm = 1.5;

// Contact saturation hold.
// This does not change the baseline wrench calculation. If the already
// rendered baseline command reaches a device ceiling during detected contact,
// only the command sent to the Virtuose is held at that ceiling. The force or
// torque direction is captured at the instant saturation is reached and kept
// fixed for that contact episode. The hold is released immediately when the
// existing contact detector returns to zero.
constexpr bool kEnableContactSaturationHold = true;
constexpr double kMaxForceStepN = 0.075;    // N/cycle @ 1 kHz
constexpr double kMaxTorqueStepNm = 0.010;  // Nm/cycle @ 1 kHz
constexpr double kForceFilterAlpha = 0.5;
constexpr double kTorqueFilterAlpha = 0.5;
// Low-pass on the reflected slave wrench only (2026-12-21, step 13): in free strokes the Franka force estimate carries a
// 10-25 Hz ripple (0.53 N at 500, 1.15 N at 1000 N/m) that reached the hand at 0.34 / 0.51 N with 10-19 mm/s velocity
// jitter (data/passivity_20261221h); the filter above (alpha 0.5 per cycle) cuts only above about 110 Hz.
// First order, 10 Hz at the 1 kHz loop: alpha = 1 - exp(-2 pi 10 Hz 1 ms); about 16 ms delay of the reflection.
constexpr double kReflectionLowpassHz = 10.0;
constexpr double kReflectionLowpassAlpha = 0.0609;
// The same low-pass gives the force the damping weights and direction are taken from (2026-12-21, step 14): after
// step 13 the damping term was the largest ripple in free strokes (2.7 N at 1000 N/m, 1.3 N at 500 N/m;
// data/passivity_20261221i), because the raw force estimate crossed the 3.5-6 N ramp 20-27 % of the time.

// Startup wrench bias: fixed after startup; no online adaptation.
// Ignore the Slave's zero-filled startup feedback and allow the Franka
// external-wrench estimate to settle before collecting calibration samples.
constexpr double kBiasWarmupS = 2.0;
constexpr int kBiasSamplesRequired = 500;

// Virtuose API scaling
constexpr float kVirtuoseForceFactor = 1.0f;
constexpr float kVirtuoseSpeedFactor = 1.0f;

// Analogue trigger
constexpr std::size_t kStiffnessAnalogChannel = 0;
constexpr double kAnalogReleasedValue = 0.0;
constexpr double kAnalogFullyPressedValue = 1.0;
constexpr double kAnalogLowDeadzone = 0.03;
constexpr double kAnalogFilterTimeConstantS = 0.030;

// Slave translational stiffness command
constexpr double kMinimumTranslationalStiffness = 500.0;   // N/m, the slave's range
constexpr double kMaximumTranslationalStiffness = 1000.0;  // N/m

// Diagnostic telemetry for the final validation logger.
// Logging-only path: never used by the Slave and never read back by control.
// 100 Hz at the current 1 kHz controller rate keeps timing overhead small.
constexpr bool kEnableDiagnosticTelemetry = true;
constexpr int kDiagnosticTelemetryPort = 11057;
constexpr int kDiagnosticTelemetryDecimation = 10;
constexpr std::size_t kDiagnosticTelemetryPacketSize = 106;

// Console
constexpr int kConsolePrintEveryCycles = 200;

}  // namespace