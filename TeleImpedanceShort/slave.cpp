// Slave: Cartesian impedance control of the Franka FR3 with the stiffness of the operator's arm (thesis 2.1.2, 2.6).
//   g++ -std=c++17 -O2 -Wall -Wextra slave.cpp examples_common.cpp -I/usr/include/eigen3 -o slave -lfranka -pthread
//   ./slave <robot ip>      Ctrl+C ends the program and writes slave_<time>.csv
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <string>
#include <vector>

#include <arpa/inet.h>
#include <fcntl.h>
#include <sys/socket.h>
#include <unistd.h>

#include <Eigen/Dense>

#include <franka/exception.h>
#include <franka/model.h>
#include <franka/robot.h>

#include "examples_common.h"

using Vec3 = Eigen::Vector3d;
using Vec6 = Eigen::Matrix<double, 6, 1>;
using Vec7 = Eigen::Matrix<double, 7, 1>;
using Quat = Eigen::Quaterniond;

// 1: help against joint friction (stick-slip along x) in free motion, fades out in contact between 4 and 8 N: joint torque
// feedback on joints 2, 4 and 6, damping on the speed relative to the desired speed.   g++ -DFRICTION=1 ...
#ifndef FRICTION
#define FRICTION 0
#endif

// Connection between master and slave, one computer, loopback interface. The same in master.cpp and slave.cpp.
constexpr int kCommandPort = 11056, kFeedbackPort = 11055;
constexpr double kPacketTimeout = 0.05;                                        // s, master command timeout, feedback timeout
constexpr double kSpringForceLimit = 30;                                       // N, of the slave; the master continues the spring
struct Command { double p[3], Q[4], follow; };                       // master pose (m; w x y z), 1 = the slave follows
struct Feedback { double t, wrench[6], p[3], Q[4], v[6], Kt, Kr; };  // s; N, Nm; flange pose and velocity; N/m; gain, Nm/rad
// Stiffness command, from MOSAIC or stiffness_sender.py
constexpr int kStiffnessPort = 4500;
struct Stiffness { double Kt, Kr; };                                 // K_t,cmd and K_r,cmd: N/m, Nm/rad

// Names as in thesis 2.1.2
constexpr double kDeg = M_PI / 180.0;
constexpr double kTiny = 1e-9;                                                 // against a division by zero
constexpr int kPrintEvery = 1000;                                              // cycles, one line per second in the terminal
// Kr is the rotational gain: half of it acts, so 40..80 are 20..40 Nm/rad.
constexpr double kKtMin = 500, kKtMax = 1000, kKtRateLimit = 200;              // N/m, N/m/s
constexpr double kKrMin = 40, kKrMax = 80, kKrRateLimit = 20;                  // Nm/rad, Nm/rad/s
constexpr double kFallbackKt = 500, kFallbackKr = 60;                          // N/m, Nm/rad, without a valid command from MOSAIC
constexpr double kStiffnessTimeout = 0.5;                                      // s
// Damping, grows with the square root of the stiffness
constexpr double kDt = 20, kDtAt = 500;                                        // Ns/m at 500 N/m
constexpr double kDr = 0.5, kDrAt = 80;                                        // Nms/rad at a gain of 80 Nm/rad
double D_t(double Kt) { return kDt * std::sqrt(Kt / kDtAt); }
double D_r(double Kr) { return kDr * std::sqrt(Kr / kDrAt); }
// Energy tank
constexpr double kTankStart = 0.5, kTankMin = 0.01, kTankMax = 1.0;            // J
// Desired pose
constexpr double kReferenceSpeedLimit = 1.5, kReferenceAngularSpeedLimit = 120 * kDeg; // m/s, rad/s
constexpr double kRelativeRotationLimit = 60 * kDeg;                           // rad
constexpr double kQuatTolerance = 0.01;                                        // norm of a valid orientation: 1 +- this
// Joint velocity guard: starts and stops at these shares of the joint velocity limits that Franka suggests
constexpr double kVelocityGuardStart = 0.70, kVelocityGuardStop = 0.85;
const Vec7 kJointVelocityLimit = (Vec7() << 2.0, 1.0, 1.5, 1.25, 3.0, 1.5, 3.0).finished(); // rad/s
// Null space: the elbow stays near the initial joint configuration. k_n, d_n, lambda
constexpr double kNullSpaceStiffness = 8.0, kNullSpaceDamping = 2.5;           // Nm/rad, Nms/rad
constexpr double kDampedInverseFactor = 0.05;                                  // lambda
// Robot
constexpr double kTorqueChangeLimit = 1.0;                                     // Nm, largest change per cycle
constexpr double kCollisionThreshold = 35.0;                                   // N, Nm
constexpr double kMinCycle = 0.0005;                                           // s, the first cycle has no duration
constexpr double kToolMass = 0.62, kToolCentre = 0.13;                         // kg, m below the flange (load cell and handle)
constexpr double kToolInertiaXY = 0.00374, kToolInertiaZ = 0.0005;             // kg m^2, cylinder of 26 cm x 8 cm
constexpr double kStartSpeed = 0.35;                                           // share of the full speed
const std::array<double, 7> kInitialJoints{0, -M_PI_4, 0, -3 * M_PI_4, 0, M_PI_2, M_PI_4}; // rad, q_0
#if FRICTION  // help against joint friction
constexpr double kHelpStart = 4, kHelpEnd = 8;                                 // N, full help below, none above
constexpr double kSpeedLowPass = 30, kForceLowPass = 10;                       // Hz
constexpr double kTorqueGain = 20;                                             // 1/s
const Vec7 kMaxHelp = (Vec7() << 0, 0.9, 0, 0.9, 0, 0.5, 0).finished();        // Nm
constexpr double kCycle = 0.001;                                               // s
// Factor of a first-order low pass filter: y += low_pass(cut-off in Hz) * (x - y) in every cycle
double low_pass(double hz) { return 1 - std::exp(-2 * M_PI * hz * kCycle); }
#endif

volatile std::sig_atomic_t g_stop = 0;  // set by Ctrl+C or when the terminal is closed
int udp_socket(int port) {  // does not wait for packets
  const int s = socket(AF_INET, SOCK_DGRAM, 0), yes = 1;
  setsockopt(s, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof yes);
  fcntl(s, F_SETFL, O_NONBLOCK);
  sockaddr_in a{};
  a.sin_family = AF_INET, a.sin_port = htons(port);
  if (bind(s, reinterpret_cast<sockaddr*>(&a), sizeof a)) std::perror("UDP port"), std::exit(1);
  return s;
}
void send(int s, const Feedback& packet) {
  sockaddr_in a{};
  a.sin_family = AF_INET, a.sin_port = htons(kFeedbackPort), a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  sendto(s, &packet, sizeof packet, 0, reinterpret_cast<sockaddr*>(&a), sizeof a);
}
template <class T> bool receive_newest(int s, T& packet) {  // false: nothing new
  bool any = false;
  T p;
  for (ssize_t n; (n = recv(s, &p, sizeof p, MSG_TRUNC)) >= 0;)  // n: real length; packets of another length are ignored
    if (static_cast<std::size_t>(n) == sizeof p) packet = p, any = true;
  return any;
}
double smoothstep(double x, double a, double b) {  // 0 below a, 1 above b
  const double u = std::clamp((x - a) / (b - a), 0.0, 1.0);
  return u * u * (3.0 - 2.0 * u);
}
double toward(double from, double to, double step) { return from + std::clamp(to - from, -step, step); }

// --- Log at 100 Hz: kept in memory, written at the end. Only for the tests; remove this block and the lines with "log" in main ---
constexpr int kLogEvery = 10, kLogRows = 180000;  // cycles; 30 min
struct Log {
  std::vector<std::array<double, 40>> rows;
  Log() { rows.resize(kLogRows), rows.clear(); }  // the memory is ready before the robot moves
  static double unix_time() {  // as in the logs of MOSAIC
    return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
  }
  void add(const std::array<double, 40>& r) { if (rows.size() < rows.capacity()) rows.push_back(r); }
  void write() const {
    const std::string path = "slave_" + std::to_string(static_cast<long>(unix_time())) + ".csv";
    std::FILE* f = std::fopen(path.c_str(), "w");
    if (!f) return std::perror(path.c_str());
    std::fputs("time,active,stiffness_live,kt_cmd,kr_cmd,kt,kr,tank,port_energy,position_error,turn_error,"
               "q1,q2,q3,q4,q5,q6,q7,dq1,dq2,dq3,dq4,dq5,dq6,dq7,tau1,tau2,tau3,tau4,tau5,tau6,tau7,"
               "cmd1,cmd2,cmd3,cmd4,cmd5,cmd6,cmd7,success_rate\n", f);
    for (const auto& r : rows)
      for (std::size_t i = 0; i < r.size(); ++i) std::fprintf(f, i ? ",%.6g" : "%.3f", r[i]), i + 1 == r.size() ? std::fputc('\n', f) : 0;
    std::fclose(f);
    std::printf("log: %s, %zu rows\n", path.c_str(), rows.size());
  }
};
// --- end of the log ---

int main(int argc, char** argv) {
  if (argc != 2) return std::fprintf(stderr, "usage: %s <robot ip>\n", argv[0]), 1;
  for (int signal : {SIGINT, SIGTERM, SIGHUP}) std::signal(signal, [](int) { g_stop = 1; });
  const int command_socket = udp_socket(kCommandPort), stiffness_socket = udp_socket(kStiffnessPort);
  Log log;

  try {
    franka::Robot robot(argv[1]);
    setDefaultBehavior(robot);
    robot.setLoad(kToolMass, {{0, 0, kToolCentre}}, {{kToolInertiaXY, 0, 0, 0, kToolInertiaXY, 0, 0, 0, kToolInertiaZ}});
    std::cout << "The robot moves to its start pose. Emergency stop within reach? Press Enter." << std::endl;
    std::cin.get();
    MotionGenerator start_motion(kStartSpeed, kInitialJoints);
    robot.control(start_motion);
    const franka::Model model = robot.loadModel();
    std::array<double, 7> tau_limit;
    std::array<double, 6> f_limit;
    tau_limit.fill(kCollisionThreshold);
    f_limit.fill(kCollisionThreshold);
    robot.setCollisionBehavior(tau_limit, tau_limit, f_limit, f_limit);

    Command command{};
    Stiffness received{};
    double t = 0, command_time = -1, stiffness_time = -1;       // s, of the last packet
    double Kt = kFallbackKt, Kr = kFallbackKr, tank = kTankStart, port_energy = 0;
    bool released = false, was_active = false;
    Vec3 p_d, p_ref, p_m_ref;
    Quat Q_d, Q_ref, Q_m_ref;
    Vec6 F = Vec6::Zero();
#if FRICTION
    Vec3 v_d = Vec3::Zero(), f_lp = Vec3::Zero();  // desired speed and contact force, low-passed
    Vec7 tau_friction = Vec7::Zero();
#endif
    long cycle = 0;

    robot.control([&](const franka::RobotState& s, franka::Duration period) -> franka::Torques {
      const double dt = std::max(period.toSec(), kMinCycle);
      t += period.toSec();
      const Eigen::Affine3d pose(Eigen::Matrix4d::Map(s.O_T_EE.data()));
      const Vec3 p = pose.translation();
      const Quat Q = Quat(pose.linear()).normalized();
      const Eigen::Map<const Vec7> q(s.q.data()), dq(s.dq.data()), tau_last(s.tau_J_d.data());
      const Eigen::Matrix<double, 6, 7> J(model.zeroJacobian(franka::Frame::kEndEffector, s).data());
      const Vec7 coriolis(model.coriolis(s).data());
      const Vec6 v = J * dq;

      // Commands: handle pose from the master, stiffness from MOSAIC
      if (receive_newest(command_socket, command)) command_time = t;
      if (receive_newest(stiffness_socket, received)) stiffness_time = t;
      const bool stiffness_live = stiffness_time >= 0 && t - stiffness_time < kStiffnessTimeout && received.Kt > 0 && received.Kr > 0;
      const Stiffness K_cmd = stiffness_live ? received : Stiffness{kFallbackKt, kFallbackKr / 2};
      const double Kt_req = std::clamp(K_cmd.Kt, kKtMin, kKtMax), Kr_req = std::clamp(2 * K_cmd.Kr, kKrMin, kKrMax);
      const Vec3 p_m(command.p);
      const Quat Q_m(command.Q[0], command.Q[1], command.Q[2], command.Q[3]);
      const bool live = command_time >= 0 && t - command_time < kPacketTimeout;
      released |= live && command.follow == 0;  // the deadman switch must have been open once
      const bool active = live && released && command.follow == 1 && p_m.allFinite() && std::abs(Q_m.norm() - 1) < kQuatTolerance;

      // Desired pose: motion of the handle since the start of the activity, added to the pose of the robot at that time
      if (!active || !was_active) {
        p_d = p_ref = p, p_m_ref = p_m;
        Q_d = Q_ref = Q, Q_m_ref = Q_m;
      }
      was_active = active;
      Vec3 omega_d = Vec3::Zero(), moved = Vec3::Zero();  // moved: step of the desired position
      if (active) {
        const Vec3 p_target = p_ref + (p_m - p_m_ref), step = p_target - p_d;
        moved = step * std::min(1.0, kReferenceSpeedLimit * dt / std::max(step.norm(), kTiny));
        p_d += moved;
        Eigen::AngleAxisd turn(Q_m * Q_m_ref.conjugate());
        turn.angle() = std::min(turn.angle(), kRelativeRotationLimit);
        const Quat Q_target(turn * Q_ref), Q_old = Q_d;
        Q_d = Q_d.slerp(std::min(1.0, kReferenceAngularSpeedLimit * dt / std::max(Q_d.angularDistance(Q_target), kTiny)), Q_target);
        const Eigen::AngleAxisd turned(Q_d * Q_old.conjugate());
        omega_d = turned.axis() * turned.angle() / dt;
      }
      // Near the joint speed limits the desired pose is pulled back to the measured one
      const double rho = dq.cwiseAbs().cwiseQuotient(kJointVelocityLimit).maxCoeff();
      const double sigma = 1 - smoothstep(rho, kVelocityGuardStart, kVelocityGuardStop);
      p_d = p + sigma * (p_d - p);
      Q_d = Q.slerp(sigma, Q_d).normalized();
      omega_d *= sigma;
      Vec3 v_e = v.head<3>();  // speed that is damped
#if FRICTION
      v_d += low_pass(kSpeedLowPass) * (sigma * moved / dt - v_d);
      f_lp += low_pass(kForceLowPass) * (Vec3(s.O_F_ext_hat_K.data()) - f_lp);
      const double help = active ? 1 - smoothstep(f_lp.norm(), kHelpStart, kHelpEnd) : 0;
      v_e -= help * v_d;
#endif

      // Errors
      const Vec3 e_p = p - p_d;
      Quat Q_e = Q.conjugate() * Q_d;
      if (Q_e.w() < 0) Q_e.coeffs() *= -1;
      const Vec3 e_o = -(Q * Q_e.vec());

      // Energy tank: the damping fills it, a higher stiffness takes the energy it adds to the spring
      port_energy -= F.dot(v) * dt;  // through the robot into the impedance, for the log
      const Vec3 omega_e = v.tail<3>() - omega_d;
      tank = std::min(tank + dt * (D_t(Kt) * v_e.squaredNorm() + D_r(Kr) * omega_e.squaredNorm()), kTankMax);
      const auto change = [&](double& k, double next, double energy_per_k) {
        const double cost = (next - k) * energy_per_k;
        if (cost > 0 && tank - cost < kTankMin) return;  // not enough energy: the stiffness stays
        k = next;
        tank = std::min(tank - cost, kTankMax);
      };
      const double e_spring = std::min(e_p.norm(), kSpringForceLimit / Kt);
      change(Kt, toward(Kt, Kt_req, kKtRateLimit * dt), 0.5 * e_spring * e_spring);
      change(Kr, toward(Kr, Kr_req, kKrRateLimit * dt), 2 * (1 - Q_e.w()));

      // Impedance: spring with limited force and damper
      const double k_limited = std::min(Kt, kSpringForceLimit / std::max(e_p.norm(), kTiny));
      F << -k_limited * e_p - D_t(Kt) * v_e, -Kr * e_o - D_r(Kr) * omega_e;

      // Joint torques: impedance, null space (stay near the initial joints), Coriolis; limited change per cycle
      const Vec7 tau_ns = sigma * kNullSpaceStiffness * (Vec7(kInitialJoints.data()) - q) - kNullSpaceDamping * dq;
      Eigen::Matrix<double, 6, 6> JJ = J * J.transpose();
      JJ.diagonal().array() += kDampedInverseFactor * kDampedInverseFactor;
      Vec7 tau_d = J.transpose() * (F - JJ.ldlt().solve(J * tau_ns)) + tau_ns + coriolis;
#if FRICTION
      // The joint sensors should read the intended torque plus gravity: what the friction in the drives takes away is
      // integrated and added
      const Vec7 missing = tau_d + Vec7(model.gravity(s).data()) - Vec7(s.tau_J.data());
      const Vec7 limit = help * kMaxHelp;
      tau_friction = (tau_friction + kTorqueGain * dt * missing).cwiseMax(-limit).cwiseMin(limit);
      tau_d += tau_friction;
#endif
      std::array<double, 7> tau_sent;
      Vec7::Map(tau_sent.data()) = tau_last + (tau_d - tau_last).cwiseMax(-kTorqueChangeLimit).cwiseMin(kTorqueChangeLimit);

      Feedback fb{t, {}, {p[0], p[1], p[2]}, {Q.w(), Q.x(), Q.y(), Q.z()}, {}, Kt, Kr};
      std::copy_n(s.O_F_ext_hat_K.data(), 6, fb.wrench);
      std::copy_n(v.data(), 6, fb.v);
      send(command_socket, fb);

      if (++cycle % kLogEvery == 0) {
        std::array<double, 40> r{Log::unix_time(), double(active), double(stiffness_live), K_cmd.Kt, K_cmd.Kr, Kt, Kr / 2, tank,
                                 port_energy, e_p.norm(), 2 * std::acos(std::min(1.0, Q_e.w()))};
        for (int i = 0; i < 7; ++i) r[11 + i] = s.q[i], r[18 + i] = s.dq[i], r[25 + i] = s.tau_J[i], r[32 + i] = tau_sent[i];
        r[39] = s.control_command_success_rate;  // below 1: torque commands came too late
        log.add(r);
      }
      if (cycle % kPrintEvery == 0)
        std::fprintf(stderr, "stiffness %s  Kt %.0f N/m  Kr %.0f Nm/rad  tank %.2f J  %s\n",
                     stiffness_live ? "from MOSAIC" : "FALLBACK", Kt, Kr / 2, tank, active ? "following" : "waiting");
      const franka::Torques out(tau_sent);
      return g_stop ? franka::MotionFinished(out) : out;
    });
  } catch (const franka::Exception& error) {
    std::cerr << "\nFranka: " << error.what() << std::endl;
  }
  log.write();
}
