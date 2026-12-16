#pragma once
#include <mujoco/mujoco.h>
#include <array>
#include <cstring>
#include <stdexcept>
#include <string>
#include <vector>

// Every "<prefix>_shoulder_pan_joint" in the compiled model is one UR arm. The
// order follows the scene declaration: left/right in the two-arm cells,
// a/b/c/d in four-arm cells.
inline const std::array<const char *, 6> &arm_joint_suffixes() {
  static const std::array<const char *, 6> s{{"shoulder_pan", "shoulder_lift", "elbow", "wrist_1", "wrist_2", "wrist_3"}};
  return s;
}

inline std::vector<std::string> arm_prefixes(const mjModel *m) {
  static const std::string tail = "_shoulder_pan_joint";
  std::vector<std::string> result;
  for (int j = 0; j < m->njnt; ++j) {
    const char *name = mj_id2name(m, mjOBJ_JOINT, j);
    if (!name) continue;
    const std::string n(name);
    if (n.size() > tail.size() && n.compare(n.size() - tail.size(), tail.size(), tail) == 0)
      result.push_back(n.substr(0, n.size() - tail.size()));
  }
  if (result.empty()) throw std::runtime_error("Scene contains no UR arm (no *_shoulder_pan_joint)");
  return result;
}

// Index of the arm owning a body name ("<prefix>_..."), or -1.
inline int arm_of(const std::vector<std::string> &prefixes, const char *body) {
  if (!body) return -1;
  for (size_t i = 0; i < prefixes.size(); ++i) {
    const auto &p = prefixes[i];
    if (std::strncmp(body, p.c_str(), p.size()) == 0 && body[p.size()] == '_') return static_cast<int>(i);
  }
  return -1;
}
