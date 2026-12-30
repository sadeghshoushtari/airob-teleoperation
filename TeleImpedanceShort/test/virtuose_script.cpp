// Scripted VIRTUOSE: every virtGetPosition starts a new 1 ms cycle and sends the matching feedback packet of the slave.
#include <csignal>
#include "script.hpp"
#include "virtuoseAPI.h"
static long n = -1; static double t = 0; static int s = -1; static FILE* f; static int ctx = 1;
extern "C" {
VirtContext virtOpen(const char*) { s = script::sock(); f = std::fopen(script::out(), "w"); return &ctx; }
int virtClose(VirtContext) { std::fclose(f); return 0; }
int virtGetPosition(VirtContext, float* p) {
  t = ++n * 1e-3; if (t > script::kEnd) std::raise(SIGINT);
  auto x = script::handle(t); auto q = script::turn(t);
  for (int i = 0; i < 3; ++i) p[i] = x[i], p[3 + i] = q.vec()[i]; p[6] = q.w();
  if (script::link(t)) {
    auto F = script::force(t), M = script::moment(t), r = script::robot(t); auto h = script::robot_turn(t);
    Eigen::Vector3d v = (script::robot(t + 5e-4) - script::robot(t - 5e-4)) / 1e-3, w = script::rate(script::robot_turn, t);
    double k = script::stiffness(t), kr = k == 500 ? 40 : 80;
#ifdef OLD
    double d[23] = {double(n), t * 1e6, F[0], F[1], F[2], M[0], M[1], M[2], r[0], r[1], r[2], h.w(), h.x(), h.y(), h.z(), v[0], v[1], v[2], w[0], w[1], w[2], k, kr};
#else
    double d[22] = {t, F[0], F[1], F[2], M[0], M[1], M[2], r[0], r[1], r[2], h.w(), h.x(), h.y(), h.z(), v[0], v[1], v[2], w[0], w[1], w[2], k, kr};
#endif
    script::send(s, 11055, d, sizeof d);
  }
  return 0;
}
int virtGetSpeed(VirtContext, float* v) { Eigen::Vector3d a = (script::handle(t + 5e-4) - script::handle(t - 5e-4)) / 1e-3, b = script::rate(script::turn, t); for (int i = 0; i < 3; ++i) v[i] = a[i], v[3 + i] = b[i]; return 0; }
int virtSetForce(VirtContext, float* w) { std::fprintf(f, "%ld %.6f %.6f %.6f %.6f %.6f %.6f\n", n, w[0], w[1], w[2], w[3], w[4], w[5]); return 0; }
int virtGetDeadMan(VirtContext, int* d) { *d = script::deadman(t); return 0; }
int virtGetEmergencyStop(VirtContext, int* e) { *e = 1; return 0; }
int virtGetPowerOn(VirtContext, int* p) { *p = 1; return 0; }
int virtIsInShiftPosition(VirtContext, int* i) { *i = t > 25 && t < 25.3; return 0; }
int virtGetAlarm(VirtContext, unsigned* a) { *a = 0x10000; return 0; }
int virtGetAnalogicInputs(VirtContext, float*) { return 0; }
int virtEnableForceFeedback(VirtContext, int) { return 0; } int virtSaturateTorque(VirtContext, float, float) { return 0; }
int virtSetBaseFrame(VirtContext, float*) { return 0; } int virtSetCommandType(VirtContext, VirtCommandType) { return 0; }
int virtSetForceFactor(VirtContext, float) { return 0; } int virtSetIndexingMode(VirtContext, VirtIndexingType) { return 0; }
int virtSetObservationFrame(VirtContext, float*) { return 0; } int virtSetPowerOn(VirtContext, int) { return 0; }
int virtSetSpeedFactor(VirtContext, float) { return 0; } int virtSetTimeStep(VirtContext, float) { return 0; } int virtSetTimeoutValue(VirtContext, float) { return 0; }
}
