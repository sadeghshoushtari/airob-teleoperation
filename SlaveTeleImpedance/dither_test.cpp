// Dither test (2026-12-22): does a small zero-mean torque oscillation on j2 and j4 remove the x stick-slip of the
// slave? Stand-alone program, no master, no MOSAIC; slave_ti is not changed.
//
// The robot is held with the slave's own Cartesian impedance (same law, damping, null space, Coriolis, tool load and
// collision thresholds as slave_ti) at 500 N/m and 20 Nm/rad (level 0 of stiffness_sender), plus
//   tau_dither_j = a * sin(2 pi f t)   on j2,   a * cos(2 pi f t)   on j4.
// Phase A (hold): target fixed; a steps through the amplitude list, 4 s each with 0.5 s ramps (vibration check).
// Phase B (sweep): for each amplitude the target moves along base x at a constant 2 cm/s: +3 cm, back, -3 cm, back,
//   twice (repeatable stick-slip measurement, the same for every amplitude).
// Everything is logged at 1 kHz to the CSV given on the command line, written after the motion ends.
// Stops by itself if the flange is more than 2 cm from the target, the flange is faster than 0.15 m/s or a joint is
// faster than 0.5 rad/s. HANDS OFF the robot during the test; emergency stop in reach.
//
//   ./dither_test <robot ip> <out.csv> [frequency Hz, default 30] [amplitudes Nm, default 0,0.4,0.8,1.2,1.6]

#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <franka/exception.h>
#include <franka/model.h>
#include <franka/robot.h>

#include "examples_common.h"
#include "slave_config.hpp"
#include "slave_control_utils.hpp"

namespace {

using Vector6d = Eigen::Matrix<double, 6, 1>;
using Vector7d = Eigen::Matrix<double, 7, 1>;
using Matrix6d = Eigen::Matrix<double, 6, 6>;
using Matrix7d = Eigen::Matrix<double, 7, 7>;
using Matrix67d = Eigen::Matrix<double, 6, 7>;

constexpr double kDefaultStiffness = 500.0;    // N/m, translational, argument 5 overrides (300..1000)
constexpr double kTestRotationalGain = 40.0;   // slave gain units: 20 Nm/rad effective (0.5 x gain)
constexpr double kMaxAmplitudeNm = 2.0;        // hard cap for every amplitude
constexpr double kHoldS = 4.0, kRampS = 0.5;   // phase A, per amplitude
constexpr double kDefaultSweepSpeed = 0.02;    // m/s, argument 9 overrides (0.01..0.08)
constexpr double kSweepStroke = 0.03;          // m
constexpr double kDefaultSweepPauseS = 0.5;    // still target between strokes, argument 10 overrides (0.5..5 s)
constexpr double kSweepEdgeS = 0.2;            // smooth start / stop of each stroke
constexpr int kSweepCycles = 2;
// Breakaway push (argument 7, cap in N, 0 = off): only while the flange is stuck (speed below kPushStuckSpeedMps)
// and more than kPushMinErrorM from the target, an extra force grows at kPushRateNps along the spring direction, up
// to the cap; it fades with kPushFadeS as soon as the flange moves, and is dropped at once if the target is crossed.
constexpr double kMaxPushN = 4.0;
constexpr double kPushRateNps = 30.0;
constexpr double kPushStuckSpeedMps = 0.002;
constexpr double kPushMinErrorM = 0.002;
constexpr double kPushFadeS = 0.015;
// Joint torque feedback (argument 8, gain in 1/s, 0 = off), as in libfranka's force_control example: the part of the
// commanded torque that does not reach the link-side torque sensor (friction of motor and gearbox) is integrated and
// added to the command. Only the joints that move the flange along x (j2, j4, j6); limits near the measured loss.
constexpr double kMaxTorqueFeedbackGain = 60.0;
constexpr std::array<double, 7> kTorqueFeedbackLimitNm = {0.0, 0.9, 0.0, 0.9, 0.0, 0.5, 0.0};
constexpr double kAbortErrorM = 0.02, kAbortSpeedMps = 0.15, kAbortJointSpeedRadps = 0.5;

struct Row {
  double t, phase, amp, xd[3], x[3], v[3], q[7], dq[7], tau[7], cmd[7], ext[7], f[6], dither[2], push[3], feedback[3];
};

// target x offset of one sweep cycle at time s (constant speed with smooth edges); also returns the cycle length
double sweep_offset(double s, double speed, double pause, double* length) {
  const double move = kSweepStroke / speed + kSweepEdgeS;  // time per stroke
  const double seg = move + pause;
  *length = 4.0 * seg;
  const double from[4] = {0.0, kSweepStroke, 0.0, -kSweepStroke};
  const double to[4] = {kSweepStroke, 0.0, -kSweepStroke, 0.0};
  const int k = std::min(3, static_cast<int>(s / seg));
  const double u = std::min(s - k * seg, move);
  // velocity profile: linear ramp over kSweepEdgeS at both ends, constant in between; position = integral
  const double T = move, e = kSweepEdgeS, vmax = kSweepStroke / (T - e);
  double p;
  if (u < e) p = 0.5 * vmax * u * u / e;
  else if (u < T - e) p = 0.5 * vmax * e + vmax * (u - e);
  else p = kSweepStroke - 0.5 * vmax * (T - u) * (T - u) / e;
  return from[k] + (to[k] > from[k] ? p : -p);
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 3) {
    std::cerr << "usage: " << argv[0] << " <robot ip> <out.csv> [frequency Hz] [amplitudes Nm, comma separated]"
                 " [stiffness N/m, 300..1000] [translational damping Ns/m, 10..60] [breakaway push cap N, 0..4]"
                 " [torque feedback gain 1/s, 0..60]"
                 " [sweep speed m/s, 0.01..0.08] [pause between strokes s, 0.5..5]\n";
    return 1;
  }
  const double freq = argc > 3 ? std::stod(argv[3]) : 30.0;
  std::vector<double> amps;
  {
    std::stringstream ss(argc > 4 ? argv[4] : "0,0.4,0.8,1.2,1.6");
    std::string item;
    while (std::getline(ss, item, ',')) amps.push_back(std::stod(item));
  }
  const double kTestStiffness = argc > 5 ? std::stod(argv[5]) : kDefaultStiffness;
  // default damping = the slave law (kBaselineTranslationalDamping scaled with sqrt(K / baseline K))
  const double d_t = argc > 6 ? std::stod(argv[6])
                              : kBaselineTranslationalDamping *
                                    std::sqrt(kTestStiffness / kBaselineTranslationalStiffness);
  const double push_cap = argc > 7 ? std::stod(argv[7]) : 0.0;
  if (push_cap < 0.0 || push_cap > kMaxPushN) {
    std::cerr << "breakaway push cap must be 0.." << kMaxPushN << " N\n";
    return 1;
  }
  const double feedback_gain = argc > 8 ? std::stod(argv[8]) : 0.0;
  if (feedback_gain < 0.0 || feedback_gain > kMaxTorqueFeedbackGain) {
    std::cerr << "torque feedback gain must be 0.." << kMaxTorqueFeedbackGain << " 1/s\n";
    return 1;
  }
  const double sweep_speed = argc > 9 ? std::stod(argv[9]) : kDefaultSweepSpeed;
  const double sweep_pause = argc > 10 ? std::stod(argv[10]) : kDefaultSweepPauseS;
  if (sweep_speed < 0.01 || sweep_speed > 0.08 || sweep_pause < 0.5 || sweep_pause > 5.0) {
    std::cerr << "sweep speed must be 0.01..0.08 m/s and pause 0.5..5 s\n";
    return 1;
  }
  if (kTestStiffness < 300.0 || kTestStiffness > 1000.0 || d_t < 10.0 || d_t > 60.0) {
    std::cerr << "stiffness must be 300..1000 N/m and damping 10..60 Ns/m\n";
    return 1;
  }
  if (freq < 10.0 || freq > 80.0) {
    std::cerr << "frequency must be 10..80 Hz\n";
    return 1;
  }
  for (double a : amps) {
    if (a < 0.0 || a > kMaxAmplitudeNm) {
      std::cerr << "amplitudes must be 0.." << kMaxAmplitudeNm << " Nm\n";
      return 1;
    }
  }
  const double hold_len = amps.size() * (kHoldS + 2.0 * kRampS);
  double cycle_len = 0.0;
  sweep_offset(0.0, sweep_speed, sweep_pause, &cycle_len);
  const double sweep_len = amps.size() * (kSweepCycles * cycle_len + 2.0 * kRampS);
  const double total = hold_len + sweep_len + 1.0;
  std::vector<Row> log;
  log.reserve(static_cast<std::size_t>((total + 5.0) * 1000.0));

  std::printf("[DITHER] %.0f Hz on j2 (sin) and j4 (cos), amplitudes", freq);
  for (double a : amps) std::printf(" %.2f", a);
  std::printf(" Nm | K %.0f N/m, D %.1f Ns/m, %.0f Nm/rad | phase A hold %.0f s, phase B x sweeps %.0f s at %.0f cm/s\n",
              kTestStiffness, d_t, 0.5 * kTestRotationalGain, hold_len, sweep_len, 100.0 * sweep_speed);

  std::printf("[DITHER] breakaway push %s (cap %.1f N, %.0f N/s while stuck)\n", push_cap > 0.0 ? "ON" : "off",
              push_cap, kPushRateNps);

  std::printf("[DITHER] joint torque feedback on j2, j4, j6 %s (gain %.0f 1/s)\n", feedback_gain > 0.0 ? "ON" : "off",
              feedback_gain);

  std::string stop_reason = "schedule done";
  try {
    franka::Robot robot(argv[1]);
    setDefaultBehavior(robot);
    if (kToolMassKg > 0.0) {
      const double m = kToolMassKg;
      const double i_xy = m * (3.0 * kToolRadiusM * kToolRadiusM + kToolLengthM * kToolLengthM) / 12.0;
      const double i_z = 0.5 * m * kToolRadiusM * kToolRadiusM;
      robot.setLoad(m, {{0.0, 0.0, kToolCenterOfMassZM}}, {{i_xy, 0.0, 0.0, 0.0, i_xy, 0.0, 0.0, 0.0, i_z}});
    }
    std::cout << "WARNING: Franka moves to the initial pose of the slave. HANDS OFF the robot for the whole test. "
                 "Emergency stop in reach. Press Enter to continue..." << std::endl;
    std::cin.get();
    MotionGenerator motion_generator(kInitialMotionSpeedFactor, kInitialJointConfiguration);
    robot.control(motion_generator);
    std::cout << "[FRANKA] Initial pose reached. Test starts (about " << static_cast<int>(total) << " s).\n";

    franka::Model model = robot.loadModel();
    std::array<double, 7> joint_thresholds{};
    joint_thresholds.fill(kCollisionThreshold);
    std::array<double, 6> cartesian_thresholds{};
    cartesian_thresholds.fill(kCollisionThreshold);
    robot.setCollisionBehavior(joint_thresholds, joint_thresholds, cartesian_thresholds, cartesian_thresholds);

    const Vector7d q_goal = Eigen::Map<const Vector7d>(kInitialJointConfiguration.data());
    const double d_r = kBaselineRotationalDamping * std::sqrt(kTestRotationalGain / kBaselineRotationalStiffness);
    bool have_start = false;
    Eigen::Vector3d start_position;
    Eigen::Quaterniond start_orientation;
    double time = 0.0;
    Eigen::Vector3d push = Eigen::Vector3d::Zero();
    Vector7d feedback = Vector7d::Zero();

    robot.control([&](const franka::RobotState& state, franka::Duration period) -> franka::Torques {
      time += period.toSec();
      const std::array<double, 42> jacobian_array = model.zeroJacobian(franka::Frame::kEndEffector, state);
      const std::array<double, 7> coriolis_array = model.coriolis(state);
      Eigen::Map<const Matrix67d> jacobian(jacobian_array.data());
      Eigen::Map<const Vector7d> coriolis(coriolis_array.data());
      Eigen::Map<const Vector7d> q(state.q.data());
      Eigen::Map<const Vector7d> dq(state.dq.data());
      const Eigen::Affine3d transform(Eigen::Matrix4d::Map(state.O_T_EE.data()));
      const Eigen::Vector3d position(transform.translation());
      Eigen::Quaterniond orientation(transform.rotation());
      if (!have_start) {
        start_position = position;
        start_orientation = orientation;
        have_start = true;
      }

      // schedule: phase (1 hold, 2 sweep), amplitude with ramps, target x offset
      double phase = 1.0, amp = 0.0, offset = 0.0;
      if (time < hold_len) {
        const double per = kHoldS + 2.0 * kRampS;
        const int k = std::min(static_cast<int>(amps.size()) - 1, static_cast<int>(time / per));
        const double s = time - k * per;
        const double w = s < kRampS ? s / kRampS : (s > per - kRampS ? (per - s) / kRampS : 1.0);
        amp = amps[k] * std::max(0.0, std::min(1.0, w));
      } else if (time < hold_len + sweep_len) {
        phase = 2.0;
        const double per = kSweepCycles * cycle_len + 2.0 * kRampS;
        const double tb = time - hold_len;
        const int k = std::min(static_cast<int>(amps.size()) - 1, static_cast<int>(tb / per));
        const double s = tb - k * per;
        double w = 1.0;
        if (s < kRampS) w = s / kRampS;  // dither ramps up while the target is still, then the sweeps
        else if (s > per - kRampS) w = (per - s) / kRampS;
        else offset = sweep_offset(std::fmod(s - kRampS, cycle_len), sweep_speed, sweep_pause, &cycle_len);
        amp = amps[k] * std::max(0.0, std::min(1.0, w));
      } else {
        phase = 3.0;
      }

      const Eigen::Vector3d desired_position = start_position + Eigen::Vector3d(offset, 0.0, 0.0);
      const Vector6d velocity = jacobian * dq;
      const Eigen::Vector3d position_error = position - desired_position;
      if (orientation.coeffs().dot(start_orientation.coeffs()) < 0.0) orientation.coeffs() *= -1.0;
      Eigen::Quaterniond error_quaternion = orientation.inverse() * start_orientation;
      error_quaternion.normalize();
      const Eigen::Vector3d orientation_error =
          -transform.rotation() * Eigen::Vector3d(error_quaternion.x(), error_quaternion.y(), error_quaternion.z());

      // breakaway push: grows only while stuck away from the target, fades as soon as the flange moves
      const double dt = std::max(period.toSec(), kMinimumCallbackDtS);
      const double error_norm = position_error.norm();
      const bool stuck = velocity.head<3>().norm() < kPushStuckSpeedMps && error_norm > kPushMinErrorM;
      if (push_cap <= 0.0 || error_norm <= kPushMinErrorM || push.dot(-position_error) < 0.0) {
        push.setZero();
      } else if (stuck) {
        push += kPushRateNps * dt * (-position_error / error_norm);
        if (push.norm() > push_cap) push *= push_cap / push.norm();
      } else {
        push *= std::exp(-dt / kPushFadeS);
      }

      Vector6d wrench;
      wrench.head<3>() = -kTestStiffness * position_error - d_t * velocity.head<3>() + push;
      wrench.tail<3>() = -kTestRotationalGain * orientation_error - d_r * velocity.tail<3>();
      Matrix6d jj = jacobian * jacobian.transpose();
      jj.diagonal().array() += kDampedInverseLambda * kDampedInverseLambda;
      const Matrix6d jj_inverse = jj.ldlt().solve(Matrix6d::Identity());
      const Matrix7d nullspace = Matrix7d::Identity() - jacobian.transpose() * jj_inverse * jacobian;
      const Vector7d nullspace_torque = nullspace * (kNullspaceStiffness * (q_goal - q) - kNullspaceDamping * dq);

      Vector7d dither = Vector7d::Zero();
      dither[1] = amp * std::sin(2.0 * kPi * freq * time);
      dither[3] = amp * std::cos(2.0 * kPi * freq * time);
      const Vector7d intended = jacobian.transpose() * wrench + nullspace_torque + coriolis;
      if (feedback_gain > 0.0) {
        // the sensor should read the intended torque plus gravity; integrate what is missing
        const std::array<double, 7> gravity = model.gravity(state);
        for (int i = 0; i < 7; ++i) {
          const double missing = intended[i] + gravity[i] - state.tau_J[i];
          feedback[i] = std::max(-kTorqueFeedbackLimitNm[i],
                                 std::min(kTorqueFeedbackLimitNm[i], feedback[i] + feedback_gain * dt * missing));
        }
      }
      const Vector7d desired = intended + feedback + dither;
      const std::array<double, 7> torque = saturate_torque_rate(desired, state.tau_J_d);

      if (log.size() < log.capacity()) {
        Row r{};
        r.t = time;
        r.phase = phase;
        r.amp = amp;
        for (int i = 0; i < 3; ++i) {
          r.xd[i] = desired_position[i];
          r.x[i] = position[i];
          r.v[i] = velocity[i];
        }
        for (int i = 0; i < 7; ++i) {
          r.q[i] = state.q[i];
          r.dq[i] = state.dq[i];
          r.tau[i] = state.tau_J[i];
          r.cmd[i] = torque[i];
          r.ext[i] = state.tau_ext_hat_filtered[i];
        }
        for (int i = 0; i < 6; ++i) r.f[i] = state.O_F_ext_hat_K[i];
        r.dither[0] = dither[1];
        r.dither[1] = dither[3];
        for (int i = 0; i < 3; ++i) r.push[i] = push[i];
        for (int i = 0; i < 3; ++i) r.feedback[i] = feedback[2 * i + 1];
        log.push_back(r);
      }

      franka::Torques out(torque);
      double max_dq = 0.0;
      for (int i = 0; i < 7; ++i) max_dq = std::max(max_dq, std::abs(state.dq[i]));
      if (position_error.norm() > kAbortErrorM) stop_reason = "STOP: flange more than 2 cm from the target";
      else if (velocity.head<3>().norm() > kAbortSpeedMps) stop_reason = "STOP: flange faster than 0.15 m/s";
      else if (max_dq > kAbortJointSpeedRadps) stop_reason = "STOP: a joint faster than 0.5 rad/s";
      if (phase > 2.5 || stop_reason != "schedule done") return franka::MotionFinished(out);
      return out;
    });
  } catch (const franka::Exception& e) {
    stop_reason = std::string("Franka exception: ") + e.what();
  }
  std::cout << "[DITHER] " << stop_reason << " after " << (log.empty() ? 0.0 : log.back().t) << " s\n";

  FILE* f = std::fopen(argv[2], "w");
  if (!f) {
    std::cerr << "cannot write " << argv[2] << "\n";
    return 1;
  }
  std::fprintf(f, "t,phase,amp,xd,yd,zd,x,y,z,vx,vy,vz");
  for (const char* n : {"q", "dq", "tau", "cmd", "ext"})
    for (int i = 1; i <= 7; ++i) std::fprintf(f, ",%s%d", n, i);
  std::fprintf(f, ",Fx,Fy,Fz,Mx,My,Mz,dither2,dither4,pushx,pushy,pushz,fb2,fb4,fb6\n");
  for (const Row& r : log) {
    std::fprintf(f, "%.4f,%.0f,%.3f", r.t, r.phase, r.amp);
    for (double v : r.xd) std::fprintf(f, ",%.6f", v);
    for (double v : r.x) std::fprintf(f, ",%.6f", v);
    for (double v : r.v) std::fprintf(f, ",%.5f", v);
    for (const double* a : {r.q, r.dq, r.tau, r.cmd, r.ext})
      for (int i = 0; i < 7; ++i) std::fprintf(f, ",%.5f", a[i]);
    for (double v : r.f) std::fprintf(f, ",%.4f", v);
    std::fprintf(f, ",%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f\n", r.dither[0], r.dither[1], r.push[0], r.push[1],
                 r.push[2], r.feedback[0], r.feedback[1], r.feedback[2]);
  }
  std::fclose(f);
  std::cout << "[DITHER] " << log.size() << " rows written to " << argv[2] << "\n";
  return 0;
}
