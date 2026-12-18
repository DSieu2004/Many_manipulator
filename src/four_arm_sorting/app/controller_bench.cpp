// Compares this package's super-twisting law with the boundary-layer SMC of dual_arm_mujoco on
// one UR10e: same plant, same reference, same loads. Loads and pushes enter as external forces on
// the gripper, so neither controller can read them from its model.
#include <mujoco/mujoco.h>

#include <cstdio>
#include <functional>
#include <memory>
#include <string>

#include "../../dual_arm_mujoco/src/smc_controller.hpp"
#include "four_arm_sorting/controller.hpp"
#include "four_arm_sorting/trajectory.hpp"
using namespace four_arm_sorting;

namespace {
struct Result { double rms = 0, peak = 0, tcp_mean = 0, tcp_peak = 0, chatter = 0, ratio = 0; };
struct Case { const char *name; double load; double push; };

// Pick-like cycles at the planner's speed limits: hover beside the belt, bin, and back.
Trajectory reference(const Vec6 &q0) {
  const Limits lim;
  Trajectory t;
  State s;
  s.q = q0;
  double now = 0.5;
  t.add(0, s); t.add(now, s);
  const double pan[] = {0.9, -0.7, 1.4, 0.0}, lift[] = {-0.35, 0.25, 0.10, 0.0}, elbow[] = {0.5, -0.4, -0.2, 0.0}, yaw[] = {1.2, -1.0, 0.6, 0.0};
  for (int i = 0; i < 8; ++i) {
    State n;
    n.q = q0;
    n.q[0] += pan[i % 4]; n.q[1] += lift[i % 4]; n.q[2] += elbow[i % 4]; n.q[3] -= lift[i % 4] + elbow[i % 4]; n.q[5] += yaw[i % 4];
    now += minDuration(s, n, lim);
    t.add(now, n);
    now += 0.35;
    t.add(now, n);
    s = n;
  }
  return t;
}

Result run(const std::string &scene, int kind, const Case &c, std::FILE *trace, std::FILE *signals) {
  char err[1000] = "";
  std::unique_ptr<mjModel, void (*)(mjModel *)> model(mj_loadXML(scene.c_str(), nullptr, err, sizeof err), mj_deleteModel);
  if (!model) throw std::runtime_error(err);
  mjModel *m = model.get();
  std::unique_ptr<mjData, void (*)(mjData *)> data(mj_makeData(m), mj_deleteData);
  mjData *d = data.get();
  const char *names[6] = {"shoulder_pan", "shoulder_lift", "elbow", "wrist_1", "wrist_2", "wrist_3"};
  std::vector<int> joints, acts;
  const Vec6 home = (Vec6() << 0, -1.9, 2.2, -1.87, -M_PI / 2, 0).finished();
  for (const char *arm : {"a", "b", "c", "d"})
    for (int i = 0; i < 6; ++i) {
      joints.push_back(mj_name2id(m, mjOBJ_JOINT, (std::string(arm) + "_" + names[i] + "_joint").c_str()));
      acts.push_back(mj_name2id(m, mjOBJ_ACTUATOR, (std::string(arm) + "_" + names[i]).c_str()));
      d->qpos[m->jnt_qposadr[joints.back()]] = home[i];
    }
  // Contacts play no part in this comparison.
  m->opt.disableflags |= mjDSBL_CONTACT;
  mj_forward(m, d);
  // Constructing the old controller also switches the actuators to the torque interface.
  SmcController old(m, d, joints, acts, kind == 1 ? 20. : 16., kind == 1 ? 20. : 12., 8., .04);
  const int mount = mj_name2id(m, mjOBJ_BODY, "a_mount"), tool = mj_name2id(m, mjOBJ_BODY, "a_wrist_3_link");
  const double *b = m->body_pos + 3 * mount;
  const Arm arm(V3(b[0], b[1], b[2]), (b[1] > 0 ? 1 : -1) * M_PI / 2);
  SuperTwisting::Gains g;
  // Boundary layer with the new Lambda, Ks and phi. Kr = 16 rejects best without chattering; 32 chatters.
  if (kind == 2) { g.k2.setZero(); g.z_max.setZero(); }
  if (kind >= 4) { g.k1.setZero(); g.k2.setZero(); g.z_max.setZero(); g.kr.setConstant(16); }
  SuperTwisting mine(g);
  mine.reset(home, Vec6::Zero());
  const Trajectory ref = reference(home);
  Result r;
  long n = 0;
  Vec6 last = Vec6::Zero();
  const double dt = m->opt.timestep, end = ref.end();
  while (d->time < end) {
    const State s = ref.sample(d->time);
    Vec6 q, v;
    for (int i = 0; i < 6; ++i) { q[i] = d->qpos[m->jnt_qposadr[joints[i]]]; v[i] = d->qvel[m->jnt_dofadr[joints[i]]]; }
    for (size_t i = 0; i < joints.size(); ++i) i < 6 ? old.reference(i, s.q[i], s.v[i], s.a[i]) : old.reference(i, home[i % 6]);
    old.update();
    SuperTwisting::Output u;
    u.s.setZero(); u.z.setZero();   // the old law has neither in this form
    if (kind >= 2) {
      u = mine.update(arm, q, v, s, dt);
      for (int i = 0; i < 6; ++i) d->ctrl[acts[i]] = u.tau[i];
    }
    // Weight of the unknown load and a 0.1 s push every 2 s, both at the tool centre point.
    const V3 p = arm.tcp(q).p;
    const V3 f(std::fmod(d->time, 2.0) < 0.1 && d->time > 1 ? c.push : 0, 0, -9.81 * c.load);
    const V3 arm_vec = p - V3(d->xipos[3 * tool], d->xipos[3 * tool + 1], d->xipos[3 * tool + 2]), tq = arm_vec.cross(f);
    for (int i = 0; i < 3; ++i) { d->xfrc_applied[6 * tool + i] = f[i]; d->xfrc_applied[6 * tool + 3 + i] = tq[i]; }
    Vec6 tau;
    for (int i = 0; i < 6; ++i) tau[i] = d->ctrl[acts[i]];
    if (d->time > 0.1) {
      const Vec6 e = q - s.q;
      const double tcp = (p - arm.tcp(s.q).p).norm();
      r.rms += e.squaredNorm(); r.peak = std::max(r.peak, e.cwiseAbs().maxCoeff());
      r.tcp_mean += tcp; r.tcp_peak = std::max(r.tcp_peak, tcp);
      r.chatter += (tau - last).cwiseQuotient(Dynamics::torqueLimit()).squaredNorm();
      r.ratio = std::max(r.ratio, tau.cwiseAbs().cwiseQuotient(Dynamics::torqueLimit()).maxCoeff());
      if (trace && n % 5 == 0) std::fprintf(trace, "%s,%d,%.3f,%.5f\n", c.name, kind, d->time, 1e3 * tcp);
      if (signals && n % 5 == 0) {
        std::fprintf(signals, "%s,%d,%.3f", c.name, kind, d->time);
        for (const Vec6 &x : {s.q, q, Vec6(v - s.v), tau, u.s, u.z})
          for (int i = 0; i < 6; ++i) std::fprintf(signals, ",%.6g", x[i]);
        std::fprintf(signals, "\n");
      }
      ++n;
    }
    last = tau;
    mj_step(m, d);
  }
  r.rms = std::sqrt(r.rms / (6 * n)); r.tcp_mean /= n; r.chatter = std::sqrt(r.chatter / (6 * n));
  return r;
}
}  // namespace

int main(int argc, char **argv) try {
  if (argc < 2 || argc > 4) { std::fprintf(stderr, "usage: controller_bench conveyor_scene.xml [trace.csv [signals.csv]]\n"); return 2; }
  const auto open = [&](int i) {
    std::unique_ptr<std::FILE, int (*)(std::FILE *)> f(argc > i ? std::fopen(argv[i], "w") : nullptr, [](std::FILE *p) { return p ? std::fclose(p) : 0; });
    if (argc > i && !f) throw std::runtime_error(std::string("cannot write ") + argv[i]);
    return f;
  };
  const auto trace = open(2), signals = open(3);
  if (signals) {
    std::fprintf(signals.get(), "case,controller,time_s");
    for (const char *name : {"qd", "q", "de", "tau", "s", "z"})
      for (int i = 1; i <= 6; ++i) std::fprintf(signals.get(), ",%s%d", name, i);
    std::fprintf(signals.get(), "\n");
  }
  if (trace) std::fprintf(trace.get(), "case,controller,time_s,tcp_error_mm\n");
  const Case cases[] = {{"no load", 0, 0}, {"2 kg unknown", 2, 0}, {"5 kg unknown", 5, 0}, {"push 60 N", 0, 60}, {"5 kg + push 60 N", 5, 60}};
  // This label is emitted as an unquoted CSV field; do not put a comma in it.
  const char *law[] = {"old SMC (16/12/8)", "old SMC (20/20/8)", "new without integral", "new super-twisting", "boundary SMC with new gains"};
  std::printf("case,controller,joint_rms_mrad,joint_peak_mrad,tcp_mean_mm,tcp_peak_mm,torque_step_rms_pct,peak_torque_ratio\n");
  for (const Case &c : cases)
    for (int k = 0; k < 5; ++k) {
      const Result r = run(argv[1], k, c, trace.get(), signals.get());
      std::printf("%s,%s,%.3f,%.2f,%.3f,%.2f,%.3f,%.2f\n", c.name, law[k], 1e3 * r.rms, 1e3 * r.peak, 1e3 * r.tcp_mean, 1e3 * r.tcp_peak, 100 * r.chatter, r.ratio);
    }
  return 0;
} catch (const std::exception &e) {
  std::fprintf(stderr, "controller_bench: %s\n", e.what());
  return 1;
}
