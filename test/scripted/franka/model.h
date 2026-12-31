#pragma once
// Scripted FR3: a dense Jacobian that changes with the joint angles, and a Coriolis torque.
#include <array>
#include <cmath>
#include "robot_state.h"
namespace franka {
enum class Frame { kEndEffector };
struct Model {
  std::array<double, 42> zeroJacobian(Frame, const RobotState& s) const {
    std::array<double, 42> j{};
    for (int c = 0; c < 7; ++c) for (int r = 0; r < 6; ++r) j[c * 6 + r] = (r < 3 ? .5 : 1.) * std::sin(1.3 * c + 2.1 * r + .5 * s.q[c] + .4 * c * r);
    return j;
  }
  std::array<double, 7> gravity(const RobotState&) const { return {}; }
  std::array<double, 7> coriolis(const RobotState& s) const { std::array<double, 7> c{}; for (int i = 0; i < 7; ++i) c[i] = .3 * s.dq[i] * std::cos(s.q[i]); return c; }
};
}
