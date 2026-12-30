#pragma once
// Scripted FR3: poses and speeds from script.hpp, one callback per ms, the torques are written to SCRIPT_OUT.
#include <chrono>
#include <csignal>
#include <functional>
#include <string>
#include <thread>
#include "../../script.hpp"
#include "control_types.h"
#include "duration.h"
#include "model.h"
#include "robot_state.h"
namespace franka {
struct Robot {
  explicit Robot(const std::string&) {}
  void setCollisionBehavior(const std::array<double,7>&, const std::array<double,7>&, const std::array<double,6>&, const std::array<double,6>&) {}
  void setCollisionBehavior(const std::array<double,7>&, const std::array<double,7>&, const std::array<double,7>&, const std::array<double,7>&, const std::array<double,6>&, const std::array<double,6>&, const std::array<double,6>&, const std::array<double,6>&) {}
  void setJointImpedance(const std::array<double,7>&) {}
  void setCartesianImpedance(const std::array<double,6>&) {}
  void setLoad(double, const std::array<double,3>&, const std::array<double,9>&) {}
  template <typename G> void control(G&) {}
  Model loadModel() { return {}; }
  void control(std::function<Torques(const RobotState&, Duration)> cb) {
    FILE* f = std::fopen(script::out(), "w");
    const int s = script::sock();
    RobotState st{};
    const double home[7] = {0, -.785, 0, -2.356, 0, 1.571, .785};
    auto next = std::chrono::steady_clock::now();
    for (long n = 0; n < script::kEnd * 1000; ++n) {
      const double t = n * 1e-3;
      const auto p = script::robot(t); const Eigen::Matrix3d R = script::robot_turn(t).toRotationMatrix();
      for (int c = 0; c < 3; ++c) for (int r = 0; r < 3; ++r) st.O_T_EE[4 * c + r] = R(r, c);
      for (int i = 0; i < 3; ++i) st.O_T_EE[12 + i] = p[i]; st.O_T_EE[15] = 1;
      const double a = script::amp(t), z = script::fast(t);
      for (int i = 0; i < 7; ++i) st.q[i] = home[i] + .3 * a * std::sin((.7 + .2 * i) * t + i) - .3 * a * std::sin(i), st.dq[i] = a * (.25 + 1.0 * z) * std::cos((.7 + .2 * i) * t + i);
      const auto F = script::force(t), M = script::moment(t);
      for (int i = 0; i < 3; ++i) st.O_F_ext_hat_K[i] = F[i], st.O_F_ext_hat_K[3 + i] = M[i];
      const auto x = script::handle(t); const auto q = script::turn(t); const bool on = script::deadman(t);
#ifdef OLD
      double d[14] = {double(n), t * 1e6, q.w(), q.x(), q.y(), q.z(), x[0], x[1], x[2], 0, 0, 0, double(on), 1};
#else
      double d[8] = {x[0], x[1], x[2], q.w(), q.x(), q.y(), q.z(), double(on)};
#endif
      if (script::link(t)) script::send(s, 11056, d, sizeof d);
      if (n % 200 == 0 && !(t > 30 && t < 33)) { double k = std::fmod(t, 9.) < 4.5 ? 1000 : 500, c[2] = {k, k == 500 ? 20. : 40.}; script::send(s, 4500, c, sizeof c); }
      next += std::chrono::milliseconds(1);
      std::this_thread::sleep_until(next);      // the packets of this cycle have arrived
      const Torques o = cb(st, Duration{});
      st.tau_J_d = o.tau_J;
      std::fprintf(f, "%ld", n); for (double v : o.tau_J) std::fprintf(f, " %.6f", v); std::fputc('\n', f);
      if (o.motion_finished) break;
    }
    std::fclose(f);
    std::raise(SIGINT);
  }
};
}
