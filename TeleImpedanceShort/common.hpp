// Shared by master.cpp and slave.cpp: UDP packets, small helpers and the log file.
#pragma once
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

using Vec3 = Eigen::Vector3d;
using Vec6 = Eigen::Matrix<double, 6, 1>;
using Vec7 = Eigen::Matrix<double, 7, 1>;
using Quat = Eigen::Quaterniond;

constexpr double kDeg = M_PI / 180.0;
constexpr double kCycle = 0.001;                                               // s, both control loops run at 1 kHz
constexpr double kTiny = 1e-9;                                                 // against a division by zero and rounding
constexpr double kPacketTimeout = 0.05;                                        // s, master command timeout and feedback timeout
constexpr int kLogEvery = 10, kPrintEvery = 1000;                              // cycles: log at 100 Hz, one line per second in the terminal
constexpr int kLogRows = 180000;                                               // 30 min at 100 Hz
constexpr double kSpringForceLimit = 30.0;                                     // N, of the slave; the master continues the spring beyond it

// Both programs run on one computer and talk over the loopback interface.
constexpr int kCommandPort = 11056, kFeedbackPort = 11055, kStiffnessPort = 4500;
struct Command { double p[3], Q[4], follow; };                       // master pose (m; w x y z), 1 = the slave follows
struct Feedback { double t, wrench[6], p[3], Q[4], v[6], Kt, Kr; };  // s; N, Nm; flange pose and velocity; N/m; gain, Nm/rad
struct Stiffness { double Kt, Kr; };                                 // from MOSAIC, K_t,cmd and K_r,cmd: N/m, Nm/rad

inline volatile std::sig_atomic_t g_stop = 0;
inline void stop_on_ctrl_c() {  // also when the terminal is closed, so that the log is always written
  for (int s : {SIGINT, SIGTERM, SIGHUP}) std::signal(s, [](int) { g_stop = 1; });
}

inline int udp_socket(int port = 0) {  // non-blocking; bound when a port is given
  const int s = socket(AF_INET, SOCK_DGRAM, 0), yes = 1;
  setsockopt(s, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof yes);
  fcntl(s, F_SETFL, O_NONBLOCK);
  sockaddr_in a{};
  a.sin_family = AF_INET;
  a.sin_port = htons(port);
  if (port && bind(s, reinterpret_cast<sockaddr*>(&a), sizeof a)) {
    std::perror(("UDP port " + std::to_string(port)).c_str());
    std::exit(1);
  }
  return s;
}
template <class T> void send_to(int s, int port, const T& packet) {
  sockaddr_in a{};
  a.sin_family = AF_INET;
  a.sin_port = htons(port);
  a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  sendto(s, &packet, sizeof packet, 0, reinterpret_cast<sockaddr*>(&a), sizeof a);
}
template <class T> bool receive_newest(int s, T& packet) {  // false: nothing new
  T p;
  bool any = false;
  for (ssize_t n; (n = recv(s, &p, sizeof p, MSG_TRUNC)) >= 0;)  // n: real length; packets of another length are ignored
    if (static_cast<std::size_t>(n) == sizeof p) packet = p, any = true;
  return any;
}

inline double smoothstep(double x, double a, double b) {  // 0 below a, 1 above b
  const double u = std::clamp((x - a) / (b - a), 0.0, 1.0);
  return u * u * (3.0 - 2.0 * u);
}
// Factor of a first-order low pass filter: y += low_pass(cut-off in Hz) * (x - y) in every cycle
inline double low_pass(double hz) { return 1 - std::exp(-2 * M_PI * hz * kCycle); }
inline double toward(double from, double to, double step) { return from + std::clamp(to - from, -step, step); }
inline double unix_time() {  // the time base of all logs, also of MOSAIC's
  return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
}

template <std::size_t N> struct Log {  // kept in memory, written when the program ends
  std::vector<std::array<double, N>> rows;
  Log() { rows.resize(kLogRows), rows.clear(); }  // the memory is ready before the robot moves
  void add(const std::array<double, N>& r) { if (rows.size() < rows.capacity()) rows.push_back(r); }
  void write(const std::string& name, const char* header) const {
    const std::string path = name + "_" + std::to_string(static_cast<long>(unix_time())) + ".csv";
    std::FILE* f = std::fopen(path.c_str(), "w");
    if (!f) return std::perror(path.c_str());
    std::fprintf(f, "%s\n", header);
    for (const auto& r : rows)
      for (std::size_t i = 0; i < N; ++i) std::fprintf(f, i ? ",%.6g" : "%.3f", r[i]), i + 1 == N ? std::fputc('\n', f) : 0;
    std::fclose(f);
    std::printf("log: %s, %zu rows\n", path.c_str(), rows.size());
  }
};
