// Compares the library with MuJoCo on the real cell model: kinematics, inverse kinematics,
// dynamics and the conservativeness of the capsule cover.
#include <mujoco/mujoco.h>

#include <cstdio>
#include <random>
#include <string>

#include "four_arm_sorting/collision.hpp"
#include "four_arm_sorting/dynamics.hpp"
#include "four_arm_sorting/trajectory.hpp"
using namespace four_arm_sorting;

static int failures = 0;
static void check(bool ok, const char *what, double value, double limit) {
  std::printf("%-58s %.3g (limit %.3g) %s\n", what, value, limit, ok ? "ok" : "FAIL");
  failures += !ok;
}

int main(int argc, char **argv) {
  if (argc != 2) return 2;
  char err[1000];
  mjModel *m = mj_loadXML(argv[1], nullptr, err, 1000);
  if (!m) { std::puts(err); return 2; }
  mjData *d = mj_makeData(m);
  const char *names[6] = {"shoulder_pan", "shoulder_lift", "elbow", "wrist_1", "wrist_2", "wrist_3"};
  const std::string P = "abcd";
  std::array<Arm, 4> arms;
  std::array<std::array<int, 6>, 4> qa, va;
  std::array<int, 4> site;
  std::array<std::vector<int>, 4> geoms;
  mj_forward(m, d);
  for (int k = 0; k < 4; ++k) {
    const std::string p(1, P[k]);
    const int mount = mj_name2id(m, mjOBJ_BODY, (p + "_mount").c_str());
    const double *b = m->body_pos + 3 * mount;
    arms[k] = Arm(V3(b[0], b[1], b[2]), b[1] > 0 ? M_PI / 2 : -M_PI / 2);
    for (int i = 0; i < 6; ++i) {
      const int j = mj_name2id(m, mjOBJ_JOINT, (p + "_" + names[i] + "_joint").c_str());
      qa[k][i] = m->jnt_qposadr[j]; va[k][i] = m->jnt_dofadr[j];
    }
    site[k] = mj_name2id(m, mjOBJ_SITE, (p + "_gripper_pinch").c_str());
    for (int g = 0; g < m->ngeom; ++g) {
      const char *n = mj_id2name(m, mjOBJ_BODY, m->geom_bodyid[g]);
      if (n && std::string(n).rfind(p + "_", 0) == 0 && m->geom_contype[g]) geoms[k].push_back(g);
    }
  }
  std::mt19937 rng(1);
  std::uniform_real_distribution<double> U(-1, 1);
  double pe = 0, re = 0, me = 0, be = 0, ike = 0, over = 0; int lost = 0, pairs = 0;
  std::vector<double> full(m->nv * m->nv);
  for (int n = 0; n < 400; ++n) {
    std::array<Vec6, 4> q, v;
    for (int k = 0; k < 4; ++k)
      for (int i = 0; i < 6; ++i) {
        const double c[6] = {0, -1.5, 1.6, -1.6, -1.57, 0}, w[6] = {3, 1.4, 1.3, 1.5, 1.2, 3};
        q[k][i] = c[i] + w[i] * U(rng); v[k][i] = U(rng);
        d->qpos[qa[k][i]] = q[k][i]; d->qvel[va[k][i]] = v[k][i];
      }
    mj_fwdPosition(m, d); mj_fwdVelocity(m, d);
    mj_fullM(m, d, full.data());
    std::array<ArmShape, 4> shape;
    for (int k = 0; k < 4; ++k) {
      const Pose t = arms[k].tcp(q[k]);
      const double *sp = d->site_xpos + 3 * site[k], *sm = d->site_xmat + 9 * site[k];
      pe = std::max(pe, (t.p - V3(sp[0], sp[1], sp[2])).norm());
      M3 R; R << sm[0], sm[1], sm[2], sm[3], sm[4], sm[5], sm[6], sm[7], sm[8];
      re = std::max(re, (t.R - R).norm());
      double best = 1e9;
      for (const Vec6 &s : arms[k].ik(t)) {
        ike = std::max(ike, (arms[k].tcp(s).p - t.p).norm() + (arms[k].tcp(s).R - t.R).norm());
        best = std::min(best, (s - q[k]).unaryExpr([](double x) { return std::abs(wrapPi(x)); }).maxCoeff());
      }
      lost += best > 1e-5;
      const auto dy = Dynamics().terms(arms[k], q[k], v[k]);
      for (int i = 0; i < 6; ++i) {
        be = std::max(be, std::abs(dy.bias[i] - d->qfrc_bias[va[k][i]]));
        for (int j = 0; j < 6; ++j) me = std::max(me, std::abs(dy.M(i, j) - full[va[k][i] * m->nv + va[k][j]]));
      }
      shape[k] = armShape(arms[k], q[k]);
    }
    if (n < 200)
      for (int a = 0; a < 4; ++a)
        for (int b = a + 1; b < 4; ++b) {
          double truth = 1;
          for (int g : geoms[a]) for (int h : geoms[b]) truth = std::min(truth, mj_geomDistance(m, d, g, h, 1.0, nullptr));
          if (truth > 0.9 || truth < 0.0) continue;
          over = std::max(over, distance(shape[a], shape[b], 10) - truth); ++pairs;
        }
  }
  check(pe < 1e-4, "TCP position vs MuJoCo [m]", pe, 1e-4);
  check(re < 1e-6, "TCP rotation vs MuJoCo", re, 1e-6);
  check(ike < 1e-9, "IK round trip, every returned solution", ike, 1e-9);
  check(lost == 0, "IK misses the generating configuration [count]", lost, 0);
  check(me < 0.02, "inertia matrix vs MuJoCo [kg m^2]", me, 0.02);
  check(be < 0.15, "gravity/Coriolis bias vs MuJoCo [Nm]", be, 0.15);
  std::printf("arm/arm distance pairs compared: %d\n", pairs);
  check(over < 0.005, "capsule distance exceeds mesh distance by at most [m]", over, 0.005);

  State a, b;
  a.q.setConstant(0.1); a.v.setConstant(0.3); b.q << 1, -1, 0.5, 2, -2, 0.2; b.v.setConstant(-0.2);
  Trajectory t; t.add(1, a); t.add(2.5, b);
  const Trajectory c = t.cut(1.4, 2.5);
  double ce = 0;
  for (double x = 1.4; x < 2.5; x += 0.01) ce = std::max(ce, (c.sample(x).q - t.sample(x).q).norm());
  check(ce < 1e-9, "cutting a trajectory keeps the same motion", ce, 1e-9);
  return failures != 0;
}
