// Scripted signals for comparing two versions of the master or the slave cycle by cycle (no robot, no VIRTUOSE).
#pragma once
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <arpa/inet.h>
#include <fcntl.h>
#include <unistd.h>
#include <Eigen/Dense>
namespace script {
using V3 = Eigen::Vector3d;
using Q = Eigen::Quaterniond;
inline double blend(double t, double a, double b) { double u = std::clamp((t - a) / (b - a), 0., 1.); return u * u * (3 - 2 * u); }
// amplitude: small motion, then large, then fast; still around the switching times (every 20 s)
inline double amp(double t) { double u = std::fmod(t, 20.); return blend(u, 1.5, 3) * (1 - blend(u, 17.5, 19)) * (0.3 + 0.7 * blend(u, 6, 9)); }
inline double fast(double t) { double u = std::fmod(t, 20.); return blend(u, 12, 13) * (1 - blend(u, 16, 17)); }
inline V3 handle(double t) { double a = amp(t), s = fast(t);
  return a * V3(.10 * std::sin(1.7 * t), .08 * std::sin(2.3 * t + 1) - .08 * std::sin(1), .09 * std::sin(1.1 * t)) + s * a * V3(.06 * std::sin(9 * t), .05 * std::sin(11 * t), .04 * std::cos(8 * t)); }
inline Q turn(double t) { double a = amp(t), s = fast(t); V3 r = a * V3(.5 * std::sin(1.3 * t), .4 * std::sin(1.9 * t), .7 * std::sin(.9 * t)) + s * a * V3(.5 * std::sin(6 * t), .3 * std::sin(7 * t), 0);
  return r.norm() < 1e-12 ? Q::Identity() : Q(Eigen::AngleAxisd(r.norm(), r.normalized())); }
inline V3 rate(Q (*f)(double), double t) { Eigen::AngleAxisd d(f(t + 5e-4) * f(t - 5e-4).conjugate()); return d.axis() * d.angle() / 1e-3; }
// the robot lags the handle; in contact (parts of every 20 s) it stays behind and a force acts
inline double contact(double t) { double u = std::fmod(t, 20.); return blend(u, 7, 7.3) * (1 - blend(u, 11, 11.3)) + .35 * blend(u, 14, 14.5) * (1 - blend(u, 15.5, 16)); }
inline const V3 home(0.45, 0.05, 0.30);
inline V3 robot(double t) { return home + handle(t - .06) * (1 - .55 * contact(t)); }
inline Q robot_turn(double t) { return Q::Identity().slerp(1 - .4 * contact(t), turn(t - .05)) * Q(0, 1, 0, 0); }
inline V3 force(double t) { double c = contact(t); return c * V3(24 + 6 * std::sin(3 * t), 9 * std::sin(2 * t), -14 + 9 * std::sin(1.3 * t)) + 1.6 * amp(t) * V3(std::sin(20 * t), std::cos(17 * t), std::sin(13 * t)) + V3(.4, -.3, .2); }
inline V3 moment(double t) { double c = contact(t); return robot(t).cross(force(t)) + c * V3(3 * std::sin(1.7 * t), 2.5 * std::cos(2.1 * t), 1.5 * std::sin(t)) + V3(.1, .2, -.1); }
inline double stiffness(double t) { return std::fmod(t, 14.) < 7 ? 500 : 1000; }
inline bool deadman(double t) { return t > 3.5 && !(t > 39.6 && t < 40.4); }    // pressed after the bias, released once
inline bool link(double t) { return !(t > 59.7 && t < 59.9); }                    // packets of the other side missing for 0.2 s
inline int sock(int port = 0) { int s = socket(AF_INET, SOCK_DGRAM, 0), y = 1; setsockopt(s, SOL_SOCKET, SO_REUSEADDR, &y, sizeof y); fcntl(s, F_SETFL, O_NONBLOCK);
  sockaddr_in a{}; a.sin_family = AF_INET; a.sin_port = htons(port); if (port) bind(s, (sockaddr*)&a, sizeof a); return s; }
inline void send(int s, int port, const void* d, size_t n) { sockaddr_in a{}; a.sin_family = AF_INET; a.sin_port = htons(port); a.sin_addr.s_addr = htonl(INADDR_LOOPBACK); sendto(s, d, n, 0, (sockaddr*)&a, sizeof a); }
inline const char* out() { return std::getenv("SCRIPT_OUT"); }
inline constexpr double kEnd = 80;
}
