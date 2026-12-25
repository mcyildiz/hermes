// Memory of a loaded design, by what uses it: design arrays, reader buffers,
// the GUI's snapshot and scene.
//
//   hermes_mem_bench <input> [--gui] [--threads N]
//
// "footprint" is what the OS charges the process (macOS phys_footprint: also
// counts compressed and swapped pages, not the mapped input file); 0 where
// it is not available.

#include <chrono>
#include <cstdio>
#include <exception>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "gui/scene/scene.hpp"
#include "hermes/db/snapshot.hpp"
#include "hermes/io/registry.hpp"
#include "hermes/log/log.hpp"
#include "hermes/par/parallel.hpp"

#ifdef __APPLE__
#include <mach/mach.h>
#include <malloc/malloc.h>
#endif

using namespace hermes;

namespace {

struct Mem {
  double now = 0, peak = 0;
};
Mem footprint() {
  Mem m;
#ifdef __APPLE__
  task_vm_info_data_t v{};
  mach_msg_type_number_t n = TASK_VM_INFO_COUNT;
  if (task_info(mach_task_self(), TASK_VM_INFO, reinterpret_cast<task_info_t>(&v), &n) == KERN_SUCCESS) {
    m.now = static_cast<double>(v.phys_footprint);
    m.peak = static_cast<double>(v.ledger_phys_footprint_peak);
  }
#endif
  return m;
}
/// Hands freed memory the allocator still holds back to the OS.
void trim() {
#ifdef __APPLE__
  malloc_zone_pressure_relief(nullptr, 0);
#endif
}
double now_s() {
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

double g_cells = 1;
void row(const char* what, double bytes) {
  std::printf("  %-34s %9.1f MB  %6.1f B/instance\n", what, bytes / 1e6, bytes / g_cells);
}
template <class T>
double bytes(std::span<const T> s) {
  return static_cast<double>(s.size_bytes());
}
template <class T>
double bytes(const std::vector<T>& v) {
  return static_cast<double>(v.capacity() * sizeof(T));
}

}  // namespace

int main(int argc, char** argv) {
  std::string input;
  bool gui = false;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    if (a == "--gui") gui = true;
    else if (a == "--threads" && i + 1 < argc) par::set_num_threads(std::atoi(argv[++i]));
    else input = a;
  }
  if (input.empty()) {
    std::puts("usage: hermes_mem_bench <input> [--gui] [--threads N]");
    return 2;
  }
  log::configure("warn");
  try {
    const Mem m0 = footprint();
    double t = now_s();
    const Design d = io::load_input(input);
    const double load_s = now_s() - t;
    const Mem loaded = footprint();
    trim();
    const Mem m1 = footprint();
    g_cells = static_cast<double>(d.num_cells());
    std::printf("%s: %zu instances, %zu nets, %zu pins; loaded in %.2f s with %d threads\n", input.c_str(),
                d.num_cells(), d.num_nets(), d.num_pins(), load_s, par::num_threads());
    row("cells", bytes(d.cells()));
    row("cell masters", bytes(d.cell_master_ids()));
    row("nets", bytes(d.nets()));
    row("pins", bytes(d.pins()));
    row("pin name ids", bytes(d.pin_name_ids()));
    row("pin lists of nets", static_cast<double>(d.net_pin_pool().memory_bytes()));
    row("pin lists of cells", static_cast<double>(d.cell_pin_pool().memory_bytes()));
    row("cell names", static_cast<double>(d.cell_names().memory_bytes()));
    row("net names", static_cast<double>(d.net_names().memory_bytes()));
    row("design, total", static_cast<double>(d.memory_bytes()) + bytes(d.cell_master_ids()));
    row("peak while loading", loaded.peak - m0.now);
    row("footprint after load", loaded.now - m0.now);
    row("  after trimming the allocator", m1.now - m0.now);
    if (gui) {
      Design& w = const_cast<Design&>(d);
      t = now_s();
      SnapshotPublisher pub(w);
      const Mem m2 = footprint();
      std::printf("GUI snapshot (%.2f s)\n", now_s() - t);
      row("snapshot", m2.now - m1.now);
      t = now_s();
      const auto sc = gui::build_scene(pub.latest());
      const Mem m3 = footprint();
      std::printf("GUI scene (%.2f s)\n", now_s() - t);
      row("scene cells", bytes(sc->cells) + bytes(sc->cell_ids));
      row("scene, all", m3.now - m2.now);
      row("total with GUI data", m3.now - m0.now);
      // The first edits: the design copies the arrays the snapshot reads.
      Id c = 0;
      while (c + 1 < static_cast<Id>(w.num_cells()) && !w.cell(c).movable()) ++c;
      w.set_tracking(true);
      w.flush();
      for (const char* what : {"first", "second"}) {
        t = now_s();
        w.move_cell(c, w.cell(c).loc + Point{1, 0});
        w.flush();
        std::printf("%s move of one cell (%.2f ms)\n", what, 1e3 * (now_s() - t));
      }
      row("total after moving a cell", footprint().now - m0.now);
      row("peak", footprint().peak - m0.now);
    }
  } catch (const std::exception& e) {
    std::fprintf(stderr, "hermes_mem_bench: %s\n", e.what());
    return 1;
  }
  return 0;
}
