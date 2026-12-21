// slave_ti.cpp: the slave of Slave/slavev.cpp with the tele-impedance input. The Cartesian stiffness comes from
// the operator's arm (MOSAIC stiffness commands on kStiffnessCommandPort) instead of the VIRTUOSE trigger, the
// translational and the rotational stiffness separately, and every stiffness change goes through the energy tank
// (energy_tank.hpp). Everything else (bilateral packets, reference handling, guards, torque limits) is unchanged.

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <iostream>
#include <string>
#include <thread>

#include <arpa/inet.h>
#include <fcntl.h>
#include <unistd.h>

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include <franka/control_types.h>
#include <franka/duration.h>
#include <franka/exception.h>
#include <franka/model.h>
#include <franka/robot.h>

#include "examples_common.h"
#include "teleop_common.hpp"
#include "teleop_math.hpp"
#include "slave_config.hpp"
#include "teleop_runtime.hpp"
#include "slave_control_utils.hpp"
#include "energy_tank.hpp"

namespace {
using Vector6d = Eigen::Matrix<double, 6, 1>;
using Vector7d = Eigen::Matrix<double, 7, 1>;
using Matrix6d = Eigen::Matrix<double, 6, 6>;
using Matrix7d = Eigen::Matrix<double, 7, 7>;
using Matrix67d = Eigen::Matrix<double, 6, 7>;

double smoothstep_between(double value, double start, double end) {
  if (!std::isfinite(value) || end <= start) {
    return 0.0;
  }

  const double x =
      std::clamp((value - start) / (end - start), 0.0, 1.0);
  return x * x * (3.0 - 2.0 * x);
}
}

int main(int argc, char** argv) {
  if (argc != 2) {
    std::cerr << "Usage: " << argv[0] << " <franka-ip>\n";
    return 1;
  }

  std::signal(SIGINT, sigint_handler);

  const std::string robot_ip = argv[1];
  const Eigen::Matrix3d v_to_f = create_frame_map();

  std::array<std::atomic<double>, kCommandPacketSize> master_packet{};
  std::array<std::atomic<double>, kFeedbackPacketSize> feedback_packet{};

  for (auto& value : master_packet) {
    value.store(0.0, std::memory_order_relaxed);
  }
  for (auto& value : feedback_packet) {
    value.store(0.0, std::memory_order_relaxed);
  }

  std::atomic<uint64_t> last_master_receive_ns{0};

  const int receive_socket = socket(AF_INET, SOCK_DGRAM, 0);
  if (receive_socket < 0) {
    std::perror("command socket");
    return 1;
  }

  int reuse = 1;
  setsockopt(receive_socket, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));

  sockaddr_in receive_address{};
  receive_address.sin_family = AF_INET;
  receive_address.sin_addr.s_addr = htonl(INADDR_ANY);
  receive_address.sin_port = htons(kCommandReceivePort);

  if (bind(receive_socket,
           reinterpret_cast<sockaddr*>(&receive_address),
           sizeof(receive_address)) < 0) {
    std::perror("command bind");
    close(receive_socket);
    return 1;
  }

  const int receive_flags = fcntl(receive_socket, F_GETFL, 0);
  if (receive_flags < 0 ||
      fcntl(receive_socket, F_SETFL, receive_flags | O_NONBLOCK) < 0) {
    std::perror("command fcntl");
    close(receive_socket);
    return 1;
  }

  std::thread receive_thread([&]() {
    while (!g_stop_requested) {
      double buffer[kCommandPacketSize]{};
      const ssize_t received = recvfrom(
          receive_socket,
          reinterpret_cast<char*>(buffer),
          sizeof(buffer),
          0,
          nullptr,
          nullptr);

      if (received == static_cast<ssize_t>(sizeof(buffer))) {
        for (std::size_t i = 0; i < kCommandPacketSize; ++i) {
          master_packet[i].store(buffer[i], std::memory_order_relaxed);
        }
        last_master_receive_ns.store(now_ns(), std::memory_order_relaxed);
      } else {
        std::this_thread::sleep_for(
            std::chrono::microseconds(kReceiveIdleSleepUs));
      }
    }
  });

  std::thread feedback_thread([&]() {
    const int feedback_socket = socket(AF_INET, SOCK_DGRAM, 0);
    if (feedback_socket < 0) {
      std::perror("feedback socket");
      g_stop_requested = 1;
      return;
    }

    sockaddr_in destination{};
    destination.sin_family = AF_INET;
    destination.sin_port = htons(kFeedbackSendPort);

    if (inet_pton(AF_INET, kFeedbackDestinationIp, &destination.sin_addr) != 1) {
      std::cerr << "ERROR: invalid feedback destination.\n";
      close(feedback_socket);
      g_stop_requested = 1;
      return;
    }

    auto next_send = std::chrono::steady_clock::now();
    const auto send_period =
        std::chrono::microseconds(kFeedbackSendPeriodUs);

    while (!g_stop_requested) {
      next_send += send_period;

      double packet[kFeedbackPacketSize]{};
      for (std::size_t i = 0; i < kFeedbackPacketSize; ++i) {
        packet[i] = feedback_packet[i].load(std::memory_order_relaxed);
      }

      sendto(
          feedback_socket,
          packet,
          sizeof(packet),
          0,
          reinterpret_cast<sockaddr*>(&destination),
          sizeof(destination));

      const auto now = std::chrono::steady_clock::now();
      if (now > next_send + std::chrono::milliseconds(5)) {
        next_send = now;
      }
      std::this_thread::sleep_until(next_send);
    }

    close(feedback_socket);
  });

  // Tele-impedance input: 2 doubles from MOSAIC (translational N/m, rotational Nm/rad effective).
  std::atomic<double> stiffness_command_t{kFallbackTranslationalStiffness};
  std::atomic<double> stiffness_command_r{0.5 * kFallbackRotationalStiffness};
  std::atomic<uint64_t> last_stiffness_receive_ns{0};

  const int stiffness_socket = socket(AF_INET, SOCK_DGRAM, 0);
  if (stiffness_socket < 0) {
    std::perror("stiffness socket");
    g_stop_requested = 1;
  } else {
    sockaddr_in stiffness_address{};
    stiffness_address.sin_family = AF_INET;
    stiffness_address.sin_addr.s_addr = htonl(INADDR_ANY);
    stiffness_address.sin_port = htons(kStiffnessCommandPort);
    if (bind(stiffness_socket, reinterpret_cast<sockaddr*>(&stiffness_address), sizeof(stiffness_address)) < 0) {
      std::perror("stiffness bind");
      g_stop_requested = 1;
    }
    const int flags = fcntl(stiffness_socket, F_GETFL, 0);
    if (flags >= 0) {
      fcntl(stiffness_socket, F_SETFL, flags | O_NONBLOCK);
    }
  }

  std::thread stiffness_thread([&]() {
    while (!g_stop_requested) {
      double buffer[2]{};
      const ssize_t received = recvfrom(
          stiffness_socket, reinterpret_cast<char*>(buffer), sizeof(buffer), 0, nullptr, nullptr);
      if (received == static_cast<ssize_t>(sizeof(buffer)) &&
          std::isfinite(buffer[0]) && std::isfinite(buffer[1]) && buffer[0] > 0.0 && buffer[1] > 0.0) {
        stiffness_command_t.store(buffer[0], std::memory_order_relaxed);
        stiffness_command_r.store(buffer[1], std::memory_order_relaxed);
        last_stiffness_receive_ns.store(now_ns(), std::memory_order_relaxed);
      } else {
        std::this_thread::sleep_for(std::chrono::microseconds(kReceiveIdleSleepUs));
      }
    }
  });

  const int diagnostic_socket = socket(AF_INET, SOCK_DGRAM, 0);
  sockaddr_in diagnostic_address{};
  diagnostic_address.sin_family = AF_INET;
  diagnostic_address.sin_port = htons(kTeleImpedanceDiagnosticPort);
  inet_pton(AF_INET, kLoopbackIp, &diagnostic_address.sin_addr);

  EnergyTank tank(kTankInitialEnergyJ, kTankMinimumEnergyJ, kTankMaximumEnergyJ, kEnableEnergyTank);

  // Joint state of the last control cycle (step 17a): logged at 100 Hz and printed after a Franka stop.
  sockaddr_in joint_diagnostic_address = diagnostic_address;
  joint_diagnostic_address.sin_port = htons(kJointDiagnosticPort);
  std::array<double, 7> last_q{}, last_dq{}, last_tau_measured{}, last_tau_commanded{};

  try {
    std::cerr << "[FRANKA] Connecting to " << robot_ip << "...\n";

    franka::Robot robot(robot_ip);
    std::cerr << "[FRANKA] Connected.\n";
    setDefaultBehavior(robot);
    if (kToolMassKg > 0.0) {
      const double m = kToolMassKg;
      const double i_xy = m * (3.0 * kToolRadiusM * kToolRadiusM + kToolLengthM * kToolLengthM) / 12.0;
      const double i_z = 0.5 * m * kToolRadiusM * kToolRadiusM;
      robot.setLoad(m, {{0.0, 0.0, kToolCenterOfMassZM}}, {{i_xy, 0.0, 0.0, 0.0, i_xy, 0.0, 0.0, 0.0, i_z}});
      std::cerr << "[FRANKA] Tool load set: " << m << " kg, centre of mass " << 100.0 * kToolCenterOfMassZM
                << " cm from the flange.\n";
    }

    std::cout
        << "[SLAVE] " << kControlRateHz << " Hz | "
        << "Kt=" << kMinimumTranslationalStiffness << ".."
        << kMaximumTranslationalStiffness << " N/m | "
        << "Kr=" << kMinimumRotationalStiffness << ".."
        << kMaximumRotationalStiffness << " (gain) | stiffness from MOSAIC on port "
        << kStiffnessCommandPort << " | energy tank "
        << (kEnableEnergyTank ? "ON" : "OFF (logged only)") << "\n"
        << "WARNING: Franka will move to the initial pose. "
        << "Keep emergency stop accessible. Press Enter to continue..."
        << std::endl;

    std::cin.get();

    MotionGenerator motion_generator(
        kInitialMotionSpeedFactor,
        kInitialJointConfiguration);
    robot.control(motion_generator);
    std::cout << "\n[FRANKA] Initial pose reached.\n";

    franka::Model model = robot.loadModel();

    const Vector7d q_goal_eigen =
        Eigen::Map<const Vector7d>(kInitialJointConfiguration.data());

    std::array<double, 7> joint_thresholds{};
    joint_thresholds.fill(kCollisionThreshold);
    std::array<double, 6> cartesian_thresholds{};
    cartesian_thresholds.fill(kCollisionThreshold);
    robot.setCollisionBehavior(
        joint_thresholds,
        joint_thresholds,
        cartesian_thresholds,
        cartesian_thresholds);

    const auto control_start = std::chrono::steady_clock::now();
    uint64_t feedback_id = 0;

    robot.control(
        [&](const franka::RobotState& state,
            franka::Duration period) -> franka::Torques {
          const double dt = std::max(period.toSec(), kMinimumCallbackDtS);

          const std::array<double, 42> jacobian_array =
              model.zeroJacobian(franka::Frame::kEndEffector, state);
          const std::array<double, 7> coriolis_array =
              model.coriolis(state);

          Eigen::Map<const Matrix67d> jacobian(jacobian_array.data());
          Eigen::Map<const Vector7d> coriolis(coriolis_array.data());
          Eigen::Map<const Vector7d> q(state.q.data());
          Eigen::Map<const Vector7d> dq(state.dq.data());

          double maximum_joint_velocity_ratio = 0.0;
          for (std::size_t i = 0; i < 7; ++i) {
            const double limit = kJointVelocityGuardLimitsRadps[i];
            if (limit > 1e-12) {
              maximum_joint_velocity_ratio = std::max(
                  maximum_joint_velocity_ratio,
                  std::abs(dq[static_cast<int>(i)]) / limit);
            }
          }

          const double joint_velocity_guard = smoothstep_between(
              maximum_joint_velocity_ratio,
              kJointVelocityGuardStartRatio,
              kJointVelocityGuardStopRatio);
          const double joint_velocity_motion_scale =
              1.0 - joint_velocity_guard;

          Eigen::Affine3d transform(
              Eigen::Matrix4d::Map(state.O_T_EE.data()));
          const Eigen::Vector3d position = transform.translation();

          Eigen::Quaterniond orientation(transform.rotation());
          orientation.normalize();

          const Vector6d cartesian_velocity = jacobian * dq;

          feedback_packet[0].store(
              static_cast<double>(feedback_id++),
              std::memory_order_relaxed);

          const double local_time_s =
              std::chrono::duration<double>(
                  std::chrono::steady_clock::now() - control_start)
                  .count();
          feedback_packet[1].store(
              local_time_s * 1e6,
              std::memory_order_relaxed);

          for (std::size_t i = 0; i < 3; ++i) {
            const int index = static_cast<int>(i);
            feedback_packet[2 + i].store(
                state.O_F_ext_hat_K[i],
                std::memory_order_relaxed);
            feedback_packet[5 + i].store(
                state.O_F_ext_hat_K[3 + i],
                std::memory_order_relaxed);
            feedback_packet[8 + i].store(
                position[index],
                std::memory_order_relaxed);
            feedback_packet[15 + i].store(
                cartesian_velocity[index],
                std::memory_order_relaxed);
            feedback_packet[18 + i].store(
                cartesian_velocity[3 + index],
                std::memory_order_relaxed);
          }

          feedback_packet[11].store(
              orientation.w(), std::memory_order_relaxed);
          feedback_packet[12].store(
              orientation.x(), std::memory_order_relaxed);
          feedback_packet[13].store(
              orientation.y(), std::memory_order_relaxed);
          feedback_packet[14].store(
              orientation.z(), std::memory_order_relaxed);

          double command[kCommandPacketSize]{};
          for (std::size_t i = 0; i < kCommandPacketSize; ++i) {
            command[i] = master_packet[i].load(std::memory_order_relaxed);
          }

          const uint64_t last_receive =
              last_master_receive_ns.load(std::memory_order_relaxed);
          const uint64_t current_ns = now_ns();
          const bool packet_live =
              last_receive != 0 &&
              current_ns >= last_receive &&
              current_ns - last_receive < kMasterStaleNs;

          const int deadman =
              static_cast<int>(std::round(command[12]));
          const int emergency_stop =
              static_cast<int>(std::round(command[13]));

          // Tele-impedance targets: the operator's commands while they are fresh, else the fallback; both
          // clamped to the slave's ranges and rate limited. The energy tank applies them further below, once
          // the errors of this cycle are known.
          const uint64_t last_stiffness =
              last_stiffness_receive_ns.load(std::memory_order_relaxed);
          const bool stiffness_live =
              last_stiffness != 0 &&
              current_ns >= last_stiffness &&
              current_ns - last_stiffness < kStiffnessStaleNs;
          const double k_requested = clamp_scalar(
              stiffness_live ? stiffness_command_t.load(std::memory_order_relaxed)
                             : kFallbackTranslationalStiffness,
              kMinimumTranslationalStiffness,
              kMaximumTranslationalStiffness);
          const double k_rot_requested = clamp_scalar(
              stiffness_live ? 2.0 * stiffness_command_r.load(std::memory_order_relaxed)
                             : kFallbackRotationalStiffness,
              kMinimumRotationalStiffness,
              kMaximumRotationalStiffness);

          static double k_applied = kFallbackTranslationalStiffness;
          static double k_rot_applied = kFallbackRotationalStiffness;
          static double k_target = kFallbackTranslationalStiffness;
          static double k_rot_target = kFallbackRotationalStiffness;
          k_target = rate_limit(
              k_requested,
              k_target,
              kMaximumStiffnessRate * dt);
          k_rot_target = rate_limit(
              k_rot_requested,
              k_rot_target,
              kMaximumRotationalStiffnessRate * dt);

          Eigen::Vector3d master_position(
              command[6], command[7], command[8]);
          Eigen::Quaterniond master_orientation(
              command[2],
              command[3],
              command[4],
              command[5]);

          const bool valid_master_pose =
              finite_vector3(master_position) &&
              finite_quaternion(master_orientation);

          if (valid_master_pose) {
            master_orientation.normalize();
          }

          static bool initialized = false;
          static bool reference_ready = false;
          static bool previous_active = false;
          static bool deadman_release_seen = false;

          static Eigen::Vector3d desired_position;
          static Eigen::Vector3d franka_position_reference;
          static Eigen::Vector3d master_position_reference;
          static Eigen::Quaterniond desired_orientation;
          static Eigen::Vector3d desired_angular_velocity =
              Eigen::Vector3d::Zero();
          static Eigen::Quaterniond franka_orientation_reference;
          static Eigen::Quaterniond master_orientation_reference;

          if (!initialized) {
            desired_position = position;
            franka_position_reference = position;
            master_position_reference = master_position;
            desired_orientation = orientation;
            desired_angular_velocity.setZero();
            franka_orientation_reference = orientation;
            master_orientation_reference =
                valid_master_pose
                    ? master_orientation
                    : Eigen::Quaterniond::Identity();
            initialized = true;
          }

          if (packet_live && deadman == 0) {
            deadman_release_seen = true;
          }

          const bool active =
              packet_live &&
              deadman_release_seen &&
              valid_master_pose &&
              deadman == 1 &&
              emergency_stop == 1;

          if (active && !previous_active) {
            desired_position = position;
            franka_position_reference = position;
            master_position_reference = master_position;
            desired_orientation = orientation;
            desired_angular_velocity.setZero();
            franka_orientation_reference = orientation;
            master_orientation_reference = master_orientation;
            reference_ready = true;
          }

          desired_angular_velocity.setZero();

          if (active && reference_ready) {
            if (kEnableTranslationFollowing) {
              const Eigen::Vector3d master_delta =
                  master_position - master_position_reference;
              const Eigen::Vector3d mapped_delta =
                  v_to_f * master_delta;

              const Eigen::Vector3d raw_target_delta(
                  kPositionScaleX * mapped_delta.x(),
                  kPositionScaleY * mapped_delta.y(),
                  kPositionScaleZ * mapped_delta.z());

              const Eigen::Vector3d target_position =
                  franka_position_reference +
                  clamp_components(
                      raw_target_delta,
                      kMaxTranslationPerAxisM);

              Eigen::Vector3d position_step =
                  target_position - desired_position;
              const double maximum_step =
                  kMaxDesiredLinearSpeedMps * dt;
              const double step_norm = position_step.norm();

              if (step_norm > maximum_step && step_norm > 1e-12) {
                position_step *= maximum_step / step_norm;
              }
              desired_position += position_step;
            } else {
              desired_position = franka_position_reference;
            }

            if (kEnableRotationFollowing) {
              const Eigen::Matrix3d master_delta_rotation =
                  master_orientation.toRotationMatrix() *
                  master_orientation_reference
                      .toRotationMatrix()
                      .transpose();

              Eigen::Matrix3d mapped_delta_rotation =
                  v_to_f *
                  master_delta_rotation *
                  v_to_f.transpose();

              mapped_delta_rotation = limit_relative_rotation(
                  mapped_delta_rotation,
                  kMaxRelativeRotationRad,
                  nullptr);

              const Eigen::Matrix3d target_rotation =
                  mapped_delta_rotation *
                  franka_orientation_reference.toRotationMatrix();

              Eigen::Quaterniond target_orientation(target_rotation);
              target_orientation.normalize();

              const Eigen::Quaterniond previous_desired_orientation =
                  desired_orientation;

              desired_orientation = step_quaternion_toward(
                  desired_orientation,
                  target_orientation,
                  kMaxDesiredAngularSpeedRadps * dt,
                  nullptr);

              const Eigen::Matrix3d desired_step_rotation =
                  desired_orientation.toRotationMatrix() *
                  previous_desired_orientation
                      .toRotationMatrix()
                      .transpose();

              const Eigen::AngleAxisd desired_step_aa(
                  desired_step_rotation);

              if (std::isfinite(desired_step_aa.angle()) &&
                  desired_step_aa.angle() > 1e-12) {
                desired_angular_velocity =
                    desired_step_aa.axis() *
                    (desired_step_aa.angle() / dt);
              }
            } else {
              desired_orientation = franka_orientation_reference;
              desired_angular_velocity.setZero();
            }
          } else {
            desired_position = position;
            desired_orientation = orientation;
            desired_angular_velocity.setZero();
          }

          // Target twist for the friction compensation direction (step 18), before the joint-velocity guard.
          static Eigen::Vector3d previous_desired_position = desired_position;
          static Vector6d reference_twist_lowpass = Vector6d::Zero();
          Vector6d reference_twist = Vector6d::Zero();
          if (active && reference_ready) {
            reference_twist.head<3>() = (desired_position - previous_desired_position) / dt;
            reference_twist.tail<3>() = desired_angular_velocity;
          }
          previous_desired_position = desired_position;
          reference_twist_lowpass =
              kReferenceTwistLowpassAlpha * reference_twist +
              (1.0 - kReferenceTwistLowpassAlpha) * reference_twist_lowpass;

          // Joint-velocity soft guard. In normal operation the scale is 1.
          // As any joint approaches the conservative FR3 velocity envelope,
          // smoothly pull the desired Cartesian state back toward the measured
          // state and reduce the desired angular velocity. This removes stored
          // tracking error instead of merely slowing future reference steps.
          if (active &&
              reference_ready &&
              joint_velocity_motion_scale < 1.0) {
            desired_position =
                position +
                joint_velocity_motion_scale *
                    (desired_position - position);

            Eigen::Quaterniond guarded_desired_orientation =
                desired_orientation;
            if (orientation.coeffs().dot(
                    guarded_desired_orientation.coeffs()) < 0.0) {
              guarded_desired_orientation.coeffs() *= -1.0;
            }

            desired_orientation = orientation.slerp(
                joint_velocity_motion_scale,
                guarded_desired_orientation);
            desired_orientation.normalize();

            desired_angular_velocity *=
                joint_velocity_motion_scale;
          }

          previous_active = active;

          const Eigen::Vector3d position_error =
              position - desired_position;

          Eigen::Quaterniond orientation_for_error = orientation;
          if (desired_orientation.coeffs().dot(
                  orientation_for_error.coeffs()) < 0.0) {
            orientation_for_error.coeffs() *= -1.0;
          }

          Eigen::Quaterniond error_quaternion =
              orientation_for_error.inverse() *
              desired_orientation;
          error_quaternion.normalize();

          const Eigen::Vector3d orientation_error =
              -transform.rotation() *
              Eigen::Vector3d(
                  error_quaternion.x(),
                  error_quaternion.y(),
                  error_quaternion.z());

          // Energy tank: fill with the damping of the previous cycle's stiffness, then move the stiffness
          // towards the rate-limited targets as far as the tank pays for the energy it adds.
          const double d_previous =
              kBaselineTranslationalDamping *
              std::sqrt(k_applied / kBaselineTranslationalStiffness);
          const double d_rot_previous =
              kBaselineRotationalDamping *
              std::sqrt(k_rot_applied / kBaselineRotationalStiffness);
          const Eigen::Vector3d relative_angular_velocity =
              cartesian_velocity.tail<3>() - desired_angular_velocity;
          // Energy that entered the impedance through the robot (passivity check in the log): the previous
          // cycle's wrench against this cycle's velocity.
          static Vector6d previous_wrench = Vector6d::Zero();
          static double port_energy = 0.0;
          port_energy -= previous_wrench.dot(cartesian_velocity) * dt;
          tank.harvest(
              d_previous * cartesian_velocity.head<3>().squaredNorm() +
                  d_rot_previous * relative_angular_velocity.squaredNorm(),
              dt);
          const double rotation_potential =
              2.0 * (1.0 - std::min(1.0, std::abs(error_quaternion.w())));
          tank.update(
              k_target,
              k_rot_target,
              std::min(position_error.squaredNorm(),
                       std::pow(kMaxSpringForceN / k_applied, 2)),
              rotation_potential,
              &k_applied,
              &k_rot_applied);

          // Spring offset limited so that k_applied * spring_error never exceeds kMaxSpringForceN.
          const double error_limit = kMaxSpringForceN / k_applied;
          const double error_norm = position_error.norm();
          const Eigen::Vector3d spring_error =
              error_norm > error_limit
                  ? Eigen::Vector3d(position_error * (error_limit / error_norm))
                  : position_error;

          const double d_applied =
              kBaselineTranslationalDamping *
              std::sqrt(k_applied / kBaselineTranslationalStiffness);
          const double d_rot_applied =
              kBaselineRotationalDamping *
              std::sqrt(k_rot_applied / kBaselineRotationalStiffness);

          feedback_packet[21].store(
              k_applied, std::memory_order_relaxed);
          feedback_packet[22].store(
              k_rot_applied, std::memory_order_relaxed);

          static uint64_t diagnostic_counter = 0;
          ++diagnostic_counter;
          if (diagnostic_socket >= 0 &&
              diagnostic_counter % kTeleImpedanceDiagnosticEveryCycles == 0) {
            const double spring_energy =
                (error_norm > error_limit
                     ? kMaxSpringForceN * error_norm - 0.5 * kMaxSpringForceN * error_limit
                     : 0.5 * k_applied * position_error.squaredNorm()) +
                k_rot_applied * rotation_potential;
            const double diagnostic[15] = {
                local_time_s,
                stiffness_live ? 1.0 : 0.0,
                stiffness_command_t.load(std::memory_order_relaxed),
                stiffness_command_r.load(std::memory_order_relaxed),
                k_target,
                k_applied,
                k_rot_target,
                k_rot_applied,
                tank.energy,
                tank.injected,
                tank.harvested,
                spring_energy,
                tank.limited ? 1.0 : 0.0,
                active ? 1.0 : 0.0,
                port_energy};
            sendto(diagnostic_socket, diagnostic, sizeof(diagnostic), 0,
                   reinterpret_cast<sockaddr*>(&diagnostic_address), sizeof(diagnostic_address));
          }
          if (diagnostic_counter % kTeleImpedanceConsoleEveryCycles == 0) {
            std::fprintf(stderr,
                         "[SLAVE-TI] input %s | Kt cmd %.0f -> %.0f N/m | Kr cmd %.1f -> %.1f Nm/rad | tank %.3f J%s\n",
                         stiffness_live ? "live" : "FALLBACK",
                         stiffness_command_t.load(std::memory_order_relaxed), k_applied,
                         stiffness_command_r.load(std::memory_order_relaxed), 0.5 * k_rot_applied,
                         tank.energy, tank.limited ? " (holding an increase)" : "");
          }

          // Free motion only (step 18b): faded out by the slave's own contact force (10 Hz low-pass), so contact
          // behaves exactly as without compensation.
          static double friction_contact_force_lowpass = 0.0;
          const double external_force_norm =
              std::sqrt(state.O_F_ext_hat_K[0] * state.O_F_ext_hat_K[0] +
                        state.O_F_ext_hat_K[1] * state.O_F_ext_hat_K[1] +
                        state.O_F_ext_hat_K[2] * state.O_F_ext_hat_K[2]);
          if (std::isfinite(external_force_norm)) {
            friction_contact_force_lowpass =
                kReferenceTwistLowpassAlpha * external_force_norm +
                (1.0 - kReferenceTwistLowpassAlpha) * friction_contact_force_lowpass;
          }
          const double friction_free_motion_weight =
              1.0 - smoothstep_between(friction_contact_force_lowpass,
                                       kFrictionCompensationContactStartN,
                                       kFrictionCompensationContactEndN);
          // Translational damping on the velocity relative to the target in free motion (step 19), on the absolute
          // velocity in contact (weight from the slave's contact force, as the friction compensation).
          const Eigen::Vector3d damping_reference_velocity =
              friction_free_motion_weight * joint_velocity_motion_scale * reference_twist_lowpass.head<3>();

          Vector6d cartesian_wrench;
          cartesian_wrench.head<3>() =
              -k_applied * spring_error -
              d_applied * (cartesian_velocity.head<3>() - damping_reference_velocity);
          cartesian_wrench.tail<3>() =
              -k_rot_applied * orientation_error -
              d_rot_applied *
                  (cartesian_velocity.tail<3>() -
                   desired_angular_velocity);

          previous_wrench = cartesian_wrench;

          const Vector7d task_torque =
              jacobian.transpose() * cartesian_wrench;

          Matrix6d jj_transpose =
              jacobian * jacobian.transpose();
          jj_transpose.diagonal().array() +=
              kDampedInverseLambda *
              kDampedInverseLambda;

          const Matrix6d jj_inverse =
              jj_transpose.ldlt().solve(Matrix6d::Identity());

          const Matrix7d nullspace_projector =
              Matrix7d::Identity() -
              jacobian.transpose() *
                  jj_inverse *
                  jacobian;

          const Vector7d nullspace_torque =
              nullspace_projector *
              (joint_velocity_motion_scale *
                   kNullspaceStiffness *
                   (q_goal_eigen - q) -
               kNullspaceDamping * dq);

          // joint friction compensation (step 17b levels, below the measured Coulomb friction); direction from the
          // target motion mapped to the joints (step 18), so it also acts while a joint is still stuck
          Vector7d friction_torque = Vector7d::Zero();
          if (kEnableJointFrictionCompensation) {
            const Vector7d reference_joint_velocity =
                jacobian.transpose() * jj_inverse * reference_twist_lowpass;
            for (std::size_t i = 0; i < 7; ++i) {
              // fade out at higher joint speed (step 18c), before the joint-velocity guard region
              const double speed_ratio =
                  std::max(std::abs(reference_joint_velocity[i]), std::abs(dq[i])) /
                  kJointVelocityGuardLimitsRadps[i];
              const double speed_weight =
                  1.0 - smoothstep_between(speed_ratio, kFrictionCompensationFadeStartRatio,
                                           kFrictionCompensationFadeEndRatio);
              friction_torque[i] = friction_free_motion_weight * speed_weight * kJointFrictionCompensationNm[i] *
                                   std::tanh(reference_joint_velocity[i] / kJointFrictionVelocityScaleRadps);
            }
          }

          const Vector7d desired_joint_torque =
              task_torque +
              nullspace_torque +
              coriolis +
              friction_torque;

          const std::array<double, 7> saturated_torque =
              saturate_torque_rate(
                  desired_joint_torque,
                  state.tau_J_d);

          // joint diagnostics (logging only): time, q, dq, measured torque tau_J, commanded torque, external torque
          last_q = state.q;
          last_dq = state.dq;
          last_tau_measured = state.tau_J;
          last_tau_commanded = saturated_torque;
          static uint64_t joint_diagnostic_counter = 0;
          if (diagnostic_socket >= 0 &&
              ++joint_diagnostic_counter % kTeleImpedanceDiagnosticEveryCycles == 0) {
            double joint_diagnostic[1 + 5 * 7];
            joint_diagnostic[0] = local_time_s;
            for (std::size_t i = 0; i < 7; ++i) {
              joint_diagnostic[1 + i] = state.q[i];
              joint_diagnostic[8 + i] = state.dq[i];
              joint_diagnostic[15 + i] = state.tau_J[i];
              joint_diagnostic[22 + i] = saturated_torque[i];
              joint_diagnostic[29 + i] = state.tau_ext_hat_filtered[i];
            }
            sendto(diagnostic_socket, joint_diagnostic, sizeof(joint_diagnostic), 0,
                   reinterpret_cast<sockaddr*>(&joint_diagnostic_address),
                   sizeof(joint_diagnostic_address));
          }

          if (g_stop_requested) {
            return franka::MotionFinished(
                franka::Torques(saturated_torque));
          }

          return franka::Torques(saturated_torque);
        });

  } catch (const franka::Exception& exception) {
    std::cerr << "\nFranka exception: "
              << exception.what()
              << '\n';
    std::fprintf(stderr, "[SLAVE] last control cycle before the stop:\n");
    for (std::size_t i = 0; i < 7; ++i) {
      std::fprintf(stderr, "  joint %zu: q %+.3f rad, dq %+.3f rad/s (guard %.2f), tau_J %+.2f Nm, tau_cmd %+.2f Nm\n",
                   i + 1, last_q[i], last_dq[i], kJointVelocityGuardLimitsRadps[i], last_tau_measured[i],
                   last_tau_commanded[i]);
    }
    g_stop_requested = 1;

  } catch (const std::exception& exception) {
    std::cerr << "\nException: "
              << exception.what()
              << '\n';
    g_stop_requested = 1;
  }

  g_stop_requested = 1;

  if (receive_thread.joinable()) {
    receive_thread.join();
  }
  if (feedback_thread.joinable()) {
    feedback_thread.join();
  }
  if (stiffness_thread.joinable()) {
    stiffness_thread.join();
  }

  close(receive_socket);
  if (stiffness_socket >= 0) {
    close(stiffness_socket);
  }
  if (diagnostic_socket >= 0) {
    close(diagnostic_socket);
  }
  return 0;
}