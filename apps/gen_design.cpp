// hermes_gen_design: writes a very large synthetic LEF/DEF design.
// See hermes/io/big_design.hpp.

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <stdexcept>
#include <string>

#include "hermes/io/big_design.hpp"
#include "hermes/par/parallel.hpp"

namespace {

std::int64_t parse_count(const std::string& s) {
  std::size_t used = 0;
  double v = std::stod(s, &used);
  const std::string unit = s.substr(used);
  if (unit == "k" || unit == "K") v *= 1e3;
  else if (unit == "m" || unit == "M") v *= 1e6;
  else if (!unit.empty()) throw std::invalid_argument("bad instance count '" + s + "'");
  return static_cast<std::int64_t>(v + 0.5);
}

}  // namespace

int main(int argc, char** argv) {
  hermes::io::BigDesignOptions o;
  std::string pos[2];
  int n = 0;
  try {
    for (int i = 1; i < argc; ++i) {
      const std::string a = argv[i];
      auto value = [&]() -> std::string {
        if (i + 1 >= argc) throw std::invalid_argument(a + " needs a value");
        return argv[++i];
      };
      if (a == "--seed") o.seed = std::stoull(value());
      else if (a == "--util") o.utilization = std::stod(value());
      else if (a == "--no-macros") o.macros = false;
      else if (a == "--hdb") o.hdb = true;
      else if (a == "--hdb-only") o.hdb = true, o.def = false;
      else if (a == "--name") o.name = value();
      else if (a == "--threads") hermes::par::set_num_threads(std::stoi(value()));
      else if (a[0] == '-' || n == 2) throw std::invalid_argument("unexpected argument " + a);
      else pos[n++] = a;
    }
    if (n != 2) {
      std::puts("usage: hermes_gen_design <instances> <output dir> [--seed N] [--util 0.70] [--no-macros]\n"
                "                         [--name NAME] [--threads N] [--hdb | --hdb-only]\n"
                "  instances: e.g. 200000, 500k, 50M. Writes design.lef, design.def and hermes.inputs.\n"
                "  --hdb       also write design.hdb, which loads faster and with less memory than the DEF\n"
                "  --hdb-only  the same without (re)writing design.def");
      return 2;
    }
    o.instances = parse_count(pos[0]);
    const auto t0 = std::chrono::steady_clock::now();
    const auto s = hermes::io::write_big_design(pos[1], o);
    const double sec = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    std::printf("wrote %s in %.1f s\n", pos[1].c_str(), sec);
    std::printf("  instances    %lld (%lld std cells, %lld flops among them, %lld macros)\n",
                static_cast<long long>(s.cells + s.macros), static_cast<long long>(s.cells),
                static_cast<long long>(s.flops), static_cast<long long>(s.macros));
    std::printf("  nets         %lld, %lld pins (%.2f per net), %lld ports\n", static_cast<long long>(s.nets),
                static_cast<long long>(s.pins), static_cast<double>(s.pins) / static_cast<double>(s.nets),
                static_cast<long long>(s.ports));
    const auto pct = [&](std::int64_t v) { return 100.0 * static_cast<double>(v) / static_cast<double>(s.nets); };
    std::printf("  fanout       1: %.1f%%  2-4: %.1f%%  5-16: %.1f%%  >16: %.2f%%  max %lld\n", pct(s.fanout_1),
                pct(s.fanout_2_4), pct(s.fanout_5_16), pct(s.fanout_over_16), static_cast<long long>(s.max_fanout));
    std::printf("  die          %.0f x %.0f um, %lld rows, utilization %.3f outside macros\n", s.die_w_um, s.die_h_um,
                static_cast<long long>(s.rows), s.utilization);
    std::printf("  files        LEF %.2f MB, DEF %.1f MB, HDB %.1f MB\n", static_cast<double>(s.lef_bytes) / 1e6,
                static_cast<double>(s.def_bytes) / 1e6, static_cast<double>(s.hdb_bytes) / 1e6);
  } catch (const std::exception& e) {
    std::fprintf(stderr, "hermes_gen_design: %s\n", e.what());
    return 1;
  }
  return 0;
}
