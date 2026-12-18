// Headless run of the sorting cell, faster than real time when the CPU allows. No ROS needed.
#include <chrono>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <sstream>

#include "cell.hpp"

int main(int argc, char **argv) try {
  CellOptions o;
  double seconds = 60;
  std::string out;
  for (int i = 1; i + 1 < argc; i += 2) {
    const std::string k = argv[i], v = argv[i + 1];
    if (k == "--scene") o.scene = v;
    else if (k == "--seconds") seconds = std::stod(v);
    else if (k == "--belt-speed") o.belt_speed = std::stod(v);
    else if (k == "--spawn-period") o.spawn_period = std::stod(v);
    else if (k == "--seed") o.seed = std::stoul(v);
    else if (k == "--fault") {        // time:type[:arm[:value]], in order of time
      std::stringstream f(v);
      std::string t, type, arm = "a", value = "0";
      std::getline(f, t, ':'); std::getline(f, type, ':'); std::getline(f, arm, ':'); std::getline(f, value, ':');
      if (arm.empty() || arm[0] < 'a' || arm[0] > 'd') { std::fprintf(stderr, "bad fault %s\n", v.c_str()); return 2; }
      o.faults.push_back({std::stod(t), type, arm[0] - 'a', std::stod(value)});
    }
    else if (k == "--reservation") {  // time (the method) or swept (the comparison baseline)
      if (v != "time" && v != "swept") { std::fprintf(stderr, "bad reservation %s\n", v.c_str()); return 2; }
      o.swept_reservation = v == "swept";
    }
    else if (k == "--stop-s") o.stop_s = std::stod(v);
    else if (k == "--cascade") o.cascade = std::stod(v);   // metres
    else if (k == "--bins") { o.bin_exchange = true; o.bin_capacity = std::stoi(v); }   // full bins are exchanged
    else if (k == "--record") o.record = v;
    else if (k == "--summary") out = v;
    else { std::fprintf(stderr, "unknown option %s\n", k.c_str()); return 2; }
  }
  const auto t0 = std::chrono::steady_clock::now();
  Cell cell(o);
  while (cell.time() < seconds) cell.step();
  const std::string s = cell.summaryJson(std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
  std::fputs(s.c_str(), stdout);
  if (!out.empty()) std::ofstream(out) << s;
  if (!o.record.empty()) std::ofstream(o.record + "/summary.json") << s;
  return 0;
} catch (const std::exception &e) {
  std::fprintf(stderr, "sorting_bench: %s\n", e.what());
  return 1;
}
