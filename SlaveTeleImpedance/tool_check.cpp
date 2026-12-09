// Reads the robot state only (no motion, no control): the load the robot has configured, and the external wrench it
// estimates while it stands still, averaged over a few seconds. Used to weigh the tool on the flange (load cell +
// handle) with the robot instead of a scale: Desk has no end effector (None / Other), so a still robot reports the
// tool's weight as an external force and its centre of mass through the moment.
//
//   ./tool_check <robot-ip> <label> [seconds]      appends one line to tool_check.csv in the current folder
//
// Build: g++ -std=c++17 -O2 tool_check.cpp -o tool_check -lfranka
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <string>

#include <franka/exception.h>
#include <franka/robot.h>

namespace {

template <std::size_t N>
void write_array(std::ofstream& out, const std::array<double, N>& values) {
  for (double v : values) {
    out << ',' << v;
  }
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 3) {
    std::cerr << "usage: " << argv[0] << " <robot-ip> <label> [seconds]\n";
    return 1;
  }
  const std::string label = argv[2];
  const double seconds = argc > 3 ? std::stod(argv[3]) : 3.0;
  try {
    franka::Robot robot(argv[1], franka::RealtimeConfig::kIgnore);
    std::array<double, 6> sum{}, sum_sq{};
    franka::RobotState state;
    int samples = 0;
    const auto start = std::chrono::steady_clock::now();
    while (std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count() < seconds) {
      state = robot.readOnce();
      for (std::size_t i = 0; i < 6; ++i) {
        sum[i] += state.O_F_ext_hat_K[i];
        sum_sq[i] += state.O_F_ext_hat_K[i] * state.O_F_ext_hat_K[i];
      }
      ++samples;
    }
    std::array<double, 6> mean{}, spread{};
    for (std::size_t i = 0; i < 6; ++i) {
      mean[i] = sum[i] / samples;
      spread[i] = std::sqrt(std::max(sum_sq[i] / samples - mean[i] * mean[i], 0.0));
    }
    const double force = std::sqrt(mean[0] * mean[0] + mean[1] * mean[1] + mean[2] * mean[2]);
    // Flange z axis in the base frame (O_T_EE times the inverse of F_T_EE, column-major 4x4).
    const auto& a = state.O_T_EE;
    const auto& f = state.F_T_EE;
    double axis[3];
    for (int r = 0; r < 3; ++r) {  // R_OF e_z = R_OE R_FE^T e_z: row 2 of R_FE dotted with the rows of R_OE
      axis[r] = a[r] * f[2] + a[4 + r] * f[6] + a[8 + r] * f[10];
    }
    const double tilt_deg = std::acos(std::max(-1.0, std::min(1.0, -axis[2]))) * 180.0 / M_PI;

    std::printf("[%s] %d samples over %.1f s\n", label.c_str(), samples, seconds);
    std::printf("configured: end effector %.3f kg at (%.3f, %.3f, %.3f) m, load %.3f kg at (%.3f, %.3f, %.3f) m, "
                "total %.3f kg\n",
                state.m_ee, state.F_x_Cee[0], state.F_x_Cee[1], state.F_x_Cee[2], state.m_load,
                state.F_x_Cload[0], state.F_x_Cload[1], state.F_x_Cload[2], state.m_total);
    std::printf("frames: flange -> EE (%.3f, %.3f, %.3f) m, EE -> K (%.3f, %.3f, %.3f) m\n", f[12], f[13], f[14],
                state.EE_T_K[12], state.EE_T_K[13], state.EE_T_K[14]);
    std::printf("external force (base) %.2f %.2f %.2f N (+- %.2f %.2f %.2f), moment %.3f %.3f %.3f Nm "
                "(+- %.3f %.3f %.3f)\n",
                mean[0], mean[1], mean[2], spread[0], spread[1], spread[2], mean[3], mean[4], mean[5], spread[3],
                spread[4], spread[5]);
    std::printf("flange axis tilted %.0f deg from straight down; |force| %.2f N = %.3f kg if nothing touches the "
                "robot\n",
                tilt_deg, force, force / 9.81);

    const char* path = "tool_check.csv";
    const bool exists = std::ifstream(path).good();
    std::ofstream out(path, std::ios::app);
    out.precision(9);
    if (!exists) {
      out << "label,samples,robot_mode,Fx,Fy,Fz,Mx,My,Mz,sFx,sFy,sFz,sMx,sMy,sMz";
      for (const char* name : {"O_T_EE", "F_T_EE", "EE_T_K"}) {
        for (int i = 0; i < 16; ++i) {
          out << ',' << name << i;
        }
      }
      out << ",m_ee,cee_x,cee_y,cee_z,m_load,cload_x,cload_y,cload_z,m_total\n";
    }
    out << label << ',' << samples << ',' << static_cast<int>(state.robot_mode);
    write_array(out, mean);
    write_array(out, spread);
    write_array(out, state.O_T_EE);
    write_array(out, state.F_T_EE);
    write_array(out, state.EE_T_K);
    out << ',' << state.m_ee;
    write_array(out, state.F_x_Cee);
    out << ',' << state.m_load;
    write_array(out, state.F_x_Cload);
    out << ',' << state.m_total << '\n';
    std::printf("appended to %s\n", path);
  } catch (const franka::Exception& e) {
    std::cerr << "franka: " << e.what() << '\n';
    return 1;
  }
  return 0;
}
