// Master: Haption VIRTUOSE 6D. Sends the pose of the handle to the slave and renders the force of the FR3 (thesis 2.1.3).
//   g++ -std=c++17 -O2 -Wall -Wextra master.cpp -I/usr/include/eigen3 ./virtuoseAPI.so -Wl,-rpath,$PWD -o master
//   ./master      Ctrl+C ends the program and writes master_<time>.csv
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <thread>
#include <vector>

#include <arpa/inet.h>
#include <fcntl.h>
#include <sys/socket.h>
#include <unistd.h>

#include <Eigen/Dense>

#include "virtuoseAPI.h"

using Vec3 = Eigen::Vector3d;
using Vec6 = Eigen::Matrix<double, 6, 1>;
using Quat = Eigen::Quaterniond;

// Parts that are tested on the robot and then deleted, sum of: 1 saturation hold, 2 second low pass filter, 4 coupling
// (moving), 8 coupling (turning), 16 moment damping, 32 damping split along / across the force, 64 contact weight of the
// moment from the unfiltered force. 127 = the controller of 21 December, 0 = the short one.   g++ -DPARTS=126 ...
#ifndef PARTS
#define PARTS 0
#endif

// Connection between master and slave, one computer, loopback interface. The same in master.cpp and slave.cpp.
constexpr int kCommandPort = 11056, kFeedbackPort = 11055;
constexpr double kPacketTimeout = 0.05;                                        // s, master command timeout, feedback timeout
constexpr double kSpringForceLimit = 30;                                       // N, of the slave; the master continues the spring
struct Command { double p[3], Q[4], follow; };                       // master pose (m; w x y z), 1 = the slave follows
struct Feedback { double t, wrench[6], p[3], Q[4], v[6], Kt, Kr; };  // s; N, Nm; flange pose and velocity; N/m; gain, Nm/rad

// Names as in thesis 2.1.3
constexpr double kCycle = 0.001;                                               // s
constexpr double kTiny = 1e-9;                                                 // against a division by zero and rounding
constexpr int kPrintEvery = 1000;                                              // cycles, one line per second in the terminal
// Constant error of the estimated wrench: mean of the first samples, taken without contact
constexpr double kConstantErrorWait = 2.0;                                     // s after the start of the slave
constexpr int kConstantErrorSamples = 500;
// Reflection gains: small in free motion, large in contact
constexpr double kForceGainFree = 0.1, kForceGainContact = 0.6;                // g_t
constexpr double kMomentGainFree = 0.05, kMomentGainContact = 0.5;             // g_r
constexpr double kForceGainStart = 6, kForceGainEnd = 10;                      // N, transition of g_t and of the damping
constexpr double kMomentGainForceStart = 3.5, kMomentGainForceEnd = 6;         // N, transition of g_r, from the force
constexpr double kMomentGainMomentStart = 2.3, kMomentGainMomentEnd = 3.5;     // Nm, from the moment; the larger one counts
constexpr double kLowPass = 10;                                                // Hz, of w_r and f_tilde
// Spring beyond the force limit of the slave, only when the contact force is close to this limit
constexpr double kBeyondLimitStart = 21, kBeyondLimitEnd = 27;                 // N
// Damping in contact = time x felt stiffness
constexpr double kDampingTime = 0.10, kRotationalDampingTime = 0.03;           // s, t_w and the same for turning
// Output
constexpr double kForceRateLimit = 0.075, kMomentRateLimit = 0.010;            // N, Nm, largest change per cycle
constexpr double kForceLimit = 30, kMomentLimit = 1.5;                         // N, Nm
// Device
constexpr const char* kVirtuoseAddress = "127.0.0.1#53210";
constexpr float kVirtuoseTimeout = 0.05f;                                      // s
constexpr auto kMaxDelay = std::chrono::milliseconds(5);                       // a later cycle is not made up for

#if PARTS  // values of the old parts
constexpr double kDeg = M_PI / 180.0;
constexpr double kOutputFilterFactor = 0.5;                                    // per cycle
constexpr double kKcMin = 5, kKcMax = 15, kKcRateLimit = 5;                    // coupling stiffness K_c: N/m, N/m/s
constexpr double kKcrMin = 0.5, kKcrMax = 1.5, kKcrRateLimit = 0.5;            // K_c,r: Nm/rad, Nm/rad/s
constexpr double kDc = 1, kDcAt = 10;                                          // coupling damping D_c: Ns/m at 10 N/m
constexpr double kDcr = 0.15, kDcrAt = 1;                                      // D_c,r: Nms/rad at 1 Nm/rad
constexpr double kCouplingErrorLimit = 0.10, kRotationalCouplingErrorLimit = 30 * kDeg; // m, rad
constexpr double kRotationalCouplingDeadZone = 2 * kDeg;                       // rad
constexpr double kKtMin = 500, kKtMax = 1000;                                  // N/m, range of the slave
constexpr double kMomentDamping = 0.25, kMomentDampingThreshold = 1.5;         // d_r: Nms/rad, Nm
constexpr double kDampingWithoutContact = 1, kForceDampingThreshold = 0.5;     // d_0: Ns/m, N
constexpr double kPerpendicularStart = 8, kPerpendicularEnd = 12;              // N, transition of the perpendicular damping
double toward(double from, double to, double step) { return from + std::clamp(to - from, -step, step); }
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
void send(int s, const Command& packet) {
  sockaddr_in a{};
  a.sin_family = AF_INET, a.sin_port = htons(kCommandPort), a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  sendto(s, &packet, sizeof packet, 0, reinterpret_cast<sockaddr*>(&a), sizeof a);
}
bool receive_newest(int s, Feedback& packet) {  // false: nothing new
  bool any = false;
  Feedback p;
  for (ssize_t n; (n = recv(s, &p, sizeof p, MSG_TRUNC)) >= 0;)  // n: real length; packets of another length are ignored
    if (static_cast<std::size_t>(n) == sizeof p) packet = p, any = true;
  return any;
}
double smoothstep(double x, double a, double b) {  // 0 below a, 1 above b
  const double u = std::clamp((x - a) / (b - a), 0.0, 1.0);
  return u * u * (3.0 - 2.0 * u);
}
// Factor of a first-order low pass filter: y += low_pass(cut-off in Hz) * (x - y) in every cycle
double low_pass(double hz) { return 1 - std::exp(-2 * M_PI * hz * kCycle); }
void limit_norm(Eigen::Ref<Vec3> v, double limit) { v *= std::min(1.0, limit / std::max(v.norm(), kTiny)); }

// --- Log at 100 Hz: kept in memory, written at the end. Only for the tests; remove this block and the lines with "log" in main ---
constexpr int kLogEvery = 10, kLogRows = 180000;  // cycles; 30 min
struct Log {
  std::vector<std::array<double, 44>> rows;
  Log() { rows.resize(kLogRows), rows.clear(); }  // the memory is ready before the robot moves
  static double unix_time() {  // as in the logs of MOSAIC
    return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
  }
  void add(const std::array<double, 44>& r) { if (rows.size() < rows.capacity()) rows.push_back(r); }
  void write() const {
    const std::string path = "master_" + std::to_string(static_cast<long>(unix_time())) + ".csv";
    std::FILE* f = std::fopen(path.c_str(), "w");
    if (!f) return std::perror(path.c_str());
    std::fputs("time,active,alarm,slave_t,kt,kr,x,y,z,xs,ys,zs,fx,fy,fz,mx,my,mz,qw,qx,qy,qz,qsw,qsx,qsy,qsz,"
               "vx,vy,vz,wx,wy,wz,vsx,vsy,vsz,wsx,wsy,wsz,out_fx,out_fy,out_fz,out_mx,out_my,out_mz\n", f);
    for (const auto& r : rows)
      for (std::size_t i = 0; i < r.size(); ++i) std::fprintf(f, i ? ",%.6g" : "%.3f", r[i]), i + 1 == r.size() ? std::fputc('\n', f) : 0;
    std::fclose(f);
    std::printf("log: %s, %zu rows\n", path.c_str(), rows.size());
  }
};
// --- end of the log ---

int main() {
  for (int signal : {SIGINT, SIGTERM, SIGHUP}) std::signal(signal, [](int) { g_stop = 1; });
  const VirtContext virt = virtOpen(kVirtuoseAddress);
  float base[7] = {0, 0, 0, 0, 0, 0, 1};
  if (!virt || virtSetTimeoutValue(virt, kVirtuoseTimeout) || virtSetIndexingMode(virt, INDEXING_ALL) || virtSetForceFactor(virt, 1) ||
      virtSetSpeedFactor(virt, 1) || virtSetTimeStep(virt, kCycle) || virtSetBaseFrame(virt, base) ||
      virtSetObservationFrame(virt, base) || virtSetCommandType(virt, COMMAND_TYPE_IMPEDANCE) ||
      virtSaturateTorque(virt, kForceLimit, kMomentLimit) || virtEnableForceFeedback(virt, 1) || virtSetPowerOn(virt, 1)) {
    std::fprintf(stderr, "VIRTUOSE setup failed\n");
    if (virt) virtSetPowerOn(virt, 0), virtClose(virt);
    return 1;
  }
  const int feedback_socket = udp_socket(kFeedbackPort);
  Log log;

  Feedback fb{};
  Vec3 f_bar = Vec3::Zero(), m_bar = Vec3::Zero();  // constant error of the force and moment estimate
  Vec6 w_r_lp = Vec6::Zero(), w_out = Vec6::Zero();  // low-passed w_r; w_d with the output limits
  Vec3 f_lp = Vec3::Zero(), p_m_ref, p_ref;
  int constant_error_count = 0;
  double fb_age = 1;  // s, of the newest packet
  bool released = false, was_active = false;
  const double lp = low_pass(kLowPass);
#if PARTS & 1
  Vec3 hold_f = Vec3::Zero(), hold_m = Vec3::Zero();
#endif
#if PARTS & 2
  Vec6 smooth = Vec6::Zero();
#endif
#if PARTS & 12
  double K_c = kKcMin, K_cr = kKcrMin;
  Quat Q_m_ref, Q_ref;
#endif

  const auto period = std::chrono::microseconds(std::lround(kCycle * 1e6));
  auto next = std::chrono::steady_clock::now();
  for (long cycle = 0; !g_stop; ++cycle) {
    // Read the device and the newest packet of the slave
    float pose[7] = {}, speed[6] = {};
    int deadman = 0, estop = 0, power = 0, shift = 0;
    unsigned alarm = 0;  // only recorded: overheat, saturation
    const bool device_ok = !virtGetPosition(virt, pose) && !virtGetSpeed(virt, speed) && !virtGetDeadMan(virt, &deadman) &&
                           !virtGetEmergencyStop(virt, &estop) && !virtGetPowerOn(virt, &power) &&
                           !virtIsInShiftPosition(virt, &shift) && !virtGetAlarm(virt, &alarm);
    alarm &= VIRT_ALARM_OVERHEAT | VIRT_ALARM_SATURATE;
    const Vec3 p_m(pose[0], pose[1], pose[2]);
    const Quat Q_m(pose[6], pose[3], pose[4], pose[5]);
    const Vec6 v_m = Eigen::Map<Eigen::Matrix<float, 6, 1>>(speed).cast<double>();
    const bool new_packet = receive_newest(feedback_socket, fb);
    fb_age = new_packet ? 0 : fb_age + kCycle;
    const Eigen::Map<const Vec3> f(fb.wrench), m(fb.wrench + 3);
    const Vec3 p(fb.p);

    // Constant error of the estimate, measured at rest
    if (new_packet && constant_error_count < kConstantErrorSamples && fb.t >= kConstantErrorWait) {
      f_bar += f / kConstantErrorSamples, m_bar += m / kConstantErrorSamples;
      if (++constant_error_count == kConstantErrorSamples) std::fprintf(stderr, "constant force error removed, teleoperation can start\n");
    }

    // The slave follows while the deadman switch is pressed (it must have been open once); the master renders with it
    const bool ready = device_ok && constant_error_count == kConstantErrorSamples && p_m.allFinite() && v_m.allFinite();
    released |= device_ok && !deadman;
    const bool follow = ready && released && deadman && estop;
    const bool active = follow && power && !shift && fb_age < kPacketTimeout && f.allFinite() && m.allFinite();
    send(feedback_socket, Command{{p_m[0], p_m[1], p_m[2]}, {Q_m.w(), Q_m.x(), Q_m.y(), Q_m.z()}, double(follow)});

    Vec3 f_tilde = Vec3::Zero(), m_tilde = Vec3::Zero();
    if (!active) {
      w_r_lp.setZero(), f_lp.setZero(), w_out.setZero();
#if PARTS & 1
      hold_f.setZero(), hold_m.setZero();
#endif
#if PARTS & 2
      smooth.setZero();
#endif
    } else {
      if (!was_active) {
        p_m_ref = p_m, p_ref = p;
#if PARTS & 12
        Q_m_ref = Q_m, Q_ref = Quat(fb.Q[0], fb.Q[1], fb.Q[2], fb.Q[3]);
#endif
      }
      // Force of the FR3 on its surroundings, moment about the flange, both without the constant error
      f_tilde = f - f_bar;
      m_tilde = m - m_bar - p.cross(f_tilde);
      f_lp += lp * (f_tilde - f_lp);
      const double s_parallel = smoothstep(f_lp.norm(), kForceGainStart, kForceGainEnd);
#if PARTS & 64
      const double gamma = std::max(smoothstep(f_tilde.norm(), kMomentGainForceStart, kMomentGainForceEnd),
                                    smoothstep(m_tilde.norm(), kMomentGainMomentStart, kMomentGainMomentEnd));
#else
      const double gamma = std::max(smoothstep(f_lp.norm(), kMomentGainForceStart, kMomentGainForceEnd),
                                    smoothstep(m_tilde.norm(), kMomentGainMomentStart, kMomentGainMomentEnd));
#endif

      // Reflection: weak in free motion, where the estimate is mostly friction and inertia of the robot
      const double g_t = kForceGainFree + (kForceGainContact - kForceGainFree) * s_parallel;
      const double g_r = kMomentGainFree + (kMomentGainContact - kMomentGainFree) * gamma;
      const double k_w = kForceGainContact * fb.Kt;  // stiffness of a wall that the operator feels
      Vec6 w_r;
      w_r << -g_t * f_tilde, -g_r * m_tilde;
      // Beyond the force limit of the slave's spring the master continues the spring
      const Vec3 o = (p - p_ref) - (p_m - p_m_ref);
      const double o_lim = kSpringForceLimit / fb.Kt;
      if (o.norm() > o_lim)
        w_r.head<3>() += smoothstep(f_tilde.norm(), kBeyondLimitStart, kBeyondLimitEnd) * k_w * (o.norm() - o_lim) * o.normalized();
      w_r_lp += lp * (w_r - w_r_lp);

      // Damping in contact: takes out the energy that the delayed force gives to the hand
      Vec6 w_d = w_r_lp;
      const double d_w = kDampingTime * k_w;
#if PARTS & 32
      if (f_lp.norm() > kForceDampingThreshold) {
        const Vec3 n = f_lp.normalized(), v_parallel = n * n.dot(v_m.head<3>()), v_perp = v_m.head<3>() - v_parallel;
        w_d.head<3>() -= (kDampingWithoutContact + s_parallel * d_w) * v_parallel +
                         smoothstep(f_lp.norm(), kPerpendicularStart, kPerpendicularEnd) * d_w * v_perp;
      }
#else
      w_d.head<3>() -= s_parallel * d_w * v_m.head<3>();
#endif
#if !(PARTS & 24)
      w_d.tail<3>() -= gamma * kRotationalDampingTime * kMomentGainContact * fb.Kr / 2 * v_m.tail<3>();
#endif
#if PARTS & 16
      const Vec3 n_r = m_tilde.normalized();
      if (m_tilde.norm() > kMomentDampingThreshold) w_d.tail<3>() -= kMomentDamping * n_r * n_r.dot(v_m.tail<3>());
#endif
#if PARTS & 12
      const double level = std::clamp((fb.Kt - kKtMin) / (kKtMax - kKtMin), 0.0, 1.0);
      K_c = toward(K_c, kKcMin + (kKcMax - kKcMin) * level, kKcRateLimit * kCycle);
      K_cr = toward(K_cr, kKcrMin + (kKcrMax - kKcrMin) * level, kKcrRateLimit * kCycle);
      const Eigen::Map<const Vec6> v(fb.v);
      if (PARTS & 4) {
        Vec3 o_sat = o;
        limit_norm(o_sat, kCouplingErrorLimit);
        w_d.head<3>() += K_c * o_sat + kDc * std::sqrt(K_c / kDcAt) * (v - v_m).head<3>();
      }
      const Eigen::AngleAxisd e_R(Quat(fb.Q[0], fb.Q[1], fb.Q[2], fb.Q[3]) * Q_ref.conjugate() * Q_m_ref * Q_m.conjugate());
      if (PARTS & 8 && e_R.angle() > kRotationalCouplingDeadZone)
        w_d.tail<3>() += K_cr * std::min(e_R.angle(), kRotationalCouplingErrorLimit) * e_R.axis() +
                         kDcr * std::sqrt(K_cr / kDcrAt) * (v - v_m).tail<3>();
#endif
#if PARTS & 2
      w_d = smooth += kOutputFilterFactor * (w_d - smooth);
#endif

      // Output: limited change per cycle, limited size
      const Vec6 rate_limit = (Vec6() << Vec3::Constant(kForceRateLimit), Vec3::Constant(kMomentRateLimit)).finished();
      w_out += (w_d - w_out).cwiseMax(-rate_limit).cwiseMin(rate_limit);
      limit_norm(w_out.head<3>(), kForceLimit);
      limit_norm(w_out.tail<3>(), kMomentLimit);
    }
    was_active = active;

    Vec6 w_sent = w_out;
#if PARTS & 1
    if (active) {
      const double c = std::max(smoothstep(f_tilde.norm(), kMomentGainForceStart, kMomentGainForceEnd),
                                smoothstep(m_tilde.norm(), kMomentGainMomentStart, kMomentGainMomentEnd));
      if (c == 0) hold_f.setZero(), hold_m.setZero();
      if (c > 0 && hold_f.isZero() && w_out.head<3>().norm() >= kForceLimit - kTiny) hold_f = w_out.head<3>();
      if (c > 0 && hold_m.isZero() && w_out.tail<3>().norm() >= kMomentLimit - kTiny) hold_m = w_out.tail<3>();
      if (!hold_f.isZero()) w_sent.head<3>() = hold_f;
      if (!hold_m.isZero()) w_sent.tail<3>() = hold_m;
    }
#endif
    Eigen::Matrix<float, 6, 1> out = w_sent.cast<float>();
    virtSetForce(virt, out.data());

    if (cycle % kLogEvery == 0) {
      std::array<double, 44> r{Log::unix_time(), double(active), double(alarm), fb.t, fb.Kt, fb.Kr / 2};
      for (int i = 0; i < 3; ++i) r[6 + i] = p_m[i], r[9 + i] = fb.p[i], r[12 + i] = f_tilde[i], r[15 + i] = m_tilde[i];
      for (int i = 0; i < 4; ++i) r[18 + i] = pose[3 + (i + 3) % 4], r[22 + i] = fb.Q[i];
      for (int i = 0; i < 6; ++i) r[26 + i] = v_m[i], r[32 + i] = fb.v[i], r[38 + i] = w_sent[i];
      log.add(r);
    }
    if (cycle % kPrintEvery == 0)
      std::fprintf(stderr, "%s  Kt %.0f N/m  FR3 %.1f N %.1f Nm  felt %.1f N %.1f Nm%s\n", active ? "active" : "waiting", fb.Kt,
                   f_tilde.norm(), m_tilde.norm(), w_sent.head<3>().norm(), w_sent.tail<3>().norm(),
                   alarm ? "  ALARM of the VIRTUOSE" : "");
    next = std::max(next + period, std::chrono::steady_clock::now() - kMaxDelay);
    std::this_thread::sleep_until(next);
  }

  float zero[6] = {};
  virtSetForce(virt, zero);
  virtEnableForceFeedback(virt, 0);
  virtSetPowerOn(virt, 0);
  virtClose(virt);
  log.write();
}
