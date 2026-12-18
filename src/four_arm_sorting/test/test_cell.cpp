// End-to-end checks of the cell: steady sorting, and recovery from each kind of fault.
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "cell.hpp"

int main(int argc, char **argv) {
  if (argc != 2) { std::fprintf(stderr, "usage: test_cell conveyor_scene.xml\n"); return 2; }
  int failures = 0;
  auto run = [&](const char *name, std::vector<Fault> faults, int max_rejected, auto extra) {
    const char *filter = std::getenv("FOUR_ARM_TEST_FILTER");
    if (filter && std::strstr(name, filter) == nullptr) return;
    CellOptions o;
    o.scene = argv[1]; o.belt_speed = 0.15; o.spawn_period = 1.5; o.faults = std::move(faults);
    Cell cell(o);
    while (cell.time() < 60) cell.step();
    const CellStats &s = cell.stats();
    const bool fault_injection = std::strcmp(name, "pushed arms") == 0;
    const bool ok = s.sorted >= 25 && s.wrong == 0 && s.dropped == 0 && s.robot_contacts == 0 &&
                    (fault_injection || s.robot_item_contacts == 0) && s.rejected <= max_rejected && extra(s);
    std::printf("%s %-28s sorted %d wrong %d rejected %d missed %d stops %d contact stops %d robot-item contacts %ld per arm %d %d %d %d\n",
                ok ? "ok  " : "FAIL", name, s.sorted, s.wrong, s.rejected, s.missed, s.stops,
                s.contact_stops, s.robot_item_contacts, s.per_arm[0], s.per_arm[1], s.per_arm[2], s.per_arm[3]);
    if (s.robot_item_contacts)
      for (const auto &[pair, count] : s.contact_pairs) std::printf("  %s: %d\n", pair.c_str(), count);
    failures += !ok;
  };
  run("steady", {}, 0, [](const CellStats &s) { return s.stops == 0 && s.missed == 0 && s.aborted == 0; });
  run("pushed arms", {{15, "push", 0, 200}, {25, "push", 1, 300}, {35, "push", 2, -200}}, 1, [](const CellStats &s) { return s.contact_stops == 3; });
  // A missed item is extra work further down the belt; one may pass while the arms there are busy.
  run("failed grasps", {{15, "slip", 0, 0}, {25, "slip", 3, 0}}, 1, [](const CellStats &s) { return s.missed == 2; });
  run("one arm out of service", {{10, "stuck", 2, 0}}, 1, [](const CellStats &s) { return s.per_arm[2] <= 4 && s.per_arm[3] >= 8; });
  run("belt stops and restarts", {{20, "speed", 0, 0}, {28, "speed", 0, 0.12}}, 2, [](const CellStats &) { return true; });
  // Bins that keep their items: they fill up, leave with their load and come back empty. Small bins,
  // so several exchanges happen within the run; a pair of closed bins may let an item pass.
  const char *filter = std::getenv("FOUR_ARM_TEST_FILTER");
  if (!filter || std::strstr("bin exchange", filter)) {
    CellOptions o;
    o.scene = argv[1];
    o.scene.replace(o.scene.rfind(".xml"), 4, "_bins.xml");
    o.belt_speed = 0.15; o.spawn_period = 1.5; o.bin_exchange = true; o.bin_capacity = 3;
    Cell cell(o);
    while (cell.time() < 90) cell.step();
    const CellStats &s = cell.stats();
    const bool ok = s.bins_exchanged >= 4 && s.sorted >= 40 && s.wrong == 0 && s.dropped == 0 && s.robot_contacts == 0 &&
                    s.robot_item_contacts == 0 && s.rejected <= 3;
    // Its own prefix: the lines above are the paper's fault table and are parsed by their format.
    std::printf("bin exchange: %s, %d bins exchanged, sorted %d wrong %d rejected %d\n", ok ? "ok" : "FAIL",
                s.bins_exchanged, s.sorted, s.wrong, s.rejected);
    failures += !ok;
  }
  return failures != 0;
}
