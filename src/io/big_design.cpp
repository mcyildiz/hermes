#include "hermes/io/big_design.hpp"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <memory>
#include <stdexcept>
#include <unordered_map>
#include <vector>

#include "hermes/core/types.hpp"
#include "hermes/io/common.hpp"
#include "hermes/log/log.hpp"
#include "hermes/par/parallel.hpp"

// Layout. The die is a grid of equal blocks of about 100k cells. Most blocks
// have a column of macros on their left or right; the rest of the block is
// its cell region, filled row by row at an even pitch, so (block, row, index)
// <-> location is a formula and no coordinates are stored.
//
// Netlist. Each region is cut into tiles of 8 rows x 32-63 cells. A tile's
// cells are shuffled into a ring: cell k drives input 0 of cell k+1. Every
// 12th ring position (and some others) is a flop, which bounds the logic
// depth and gives every output at least one sink. The other inputs pick a
// driver at a random (power-law) distance that comes from a lower logic
// level. The last ring positions of a tile are its clock buffers.
//
// Everything is a pure function of (seed, index), so all passes run in
// parallel and only the driver of each input pin is kept in memory.

namespace hermes::io {

namespace {

HERMES_LOG_CHANNEL(lg, "io.big_design");

using u8 = std::uint8_t;
using u32 = std::uint32_t;
using u64 = std::uint64_t;

constexpr u32 kNone = ~u32{0};

// --- Technology and library ------------------------------------------------

constexpr Dbu kDbu = 2000;       // per micron
constexpr Dbu kSite = 200;       // 0.1 um
constexpr Dbu kRowH = 2400;      // 1.2 um
constexpr Dbu kMargin = 24000;   // die edge to core, 12 um
constexpr Dbu kMacroW = 160000;  // 80 um
constexpr Dbu kMacroCol = 184000;  // macro column incl. 6 um halo per side
constexpr Dbu kMacroGap = 9600;

struct Layer {
  double pitch, width, r, c;
};
// metal1 vertical, metal2 horizontal, ...
constexpr Layer kLayers[] = {{0.1, 0.05, 3.8, 1.6e-4}, {0.1, 0.05, 2.8, 1.6e-4}, {0.1, 0.05, 2.8, 1.5e-4},
                             {0.1, 0.05, 2.8, 1.5e-4}, {0.2, 0.1, 0.9, 1.2e-4},  {0.2, 0.1, 0.9, 1.2e-4},
                             {0.2, 0.1, 0.9, 1.2e-4},  {0.4, 0.2, 0.2, 0.9e-4},  {0.4, 0.2, 0.2, 0.9e-4}};

struct Master {
  const char* name;
  int sites;
  int inputs;
  double weight;  // share among the combinational cells
};
constexpr Master kMasters[] = {
    {"INV_X1", 3, 1, 9},    {"INV_X4", 6, 1, 3},   {"BUF_X2", 5, 1, 6},    {"NAND2_X1", 4, 2, 14},
    {"NOR2_X1", 4, 2, 11},  {"AND2_X1", 5, 2, 7},  {"XOR2_X1", 9, 2, 5},   {"NAND3_X1", 6, 3, 8},
    {"AOI21_X1", 6, 3, 10}, {"MUX2_X1", 10, 3, 9}, {"NAND4_X1", 7, 4, 6},  {"AOI22_X1", 8, 4, 6},
    {"OAI22_X1", 8, 4, 6},  {"DFF_X1", 20, 2, 0},  {"CLKBUF_X8", 14, 1, 0}};
constexpr int kNumComb = 13;
constexpr u8 kDff = 13, kClkBuf = 14;
constexpr const char* kInPin[] = {"A", "B", "C", "D"};
const char* in_pin(u8 m, int slot) { return m == kDff ? (slot == 0 ? "D" : "CK") : kInPin[slot]; }
const char* out_pin(u8 m) { return m == kDff ? "Q" : "Y"; }

constexpr struct {
  const char* name;
  Dbu h;
} kRams[] = {{"RAM_1K32", 120000}, {"RAM_2K32", 180000}, {"RAM_4K32", 240000}};
constexpr int kAddr = 10, kData = 32;
constexpr int kMacroIn = kAddr + kData + 2;  // A, D, WE, CK
constexpr int kMacroCk = kMacroIn - 1;
void put_macro_in(std::string& out, int j) {
  if (j < kAddr + kData) {
    out += j < kAddr ? "A[" : "D[";
    put_int(out, j < kAddr ? j : j - kAddr);
    out += ']';
  } else {
    out += j == kMacroCk ? "CK" : "WE";
  }
}

// --- Random numbers: hashes of (seed, stream, index) ------------------------

u64 mix(u64 x) {
  x += 0x9e3779b97f4a7c15ull;
  x = (x ^ (x >> 30)) * 0xbf58476d1ce4e5b9ull;
  x = (x ^ (x >> 27)) * 0x94d049bb133111ebull;
  return x ^ (x >> 31);
}
struct Rng {
  u64 s;
  Rng(u64 seed, u64 stream, u64 index) : s(mix(seed ^ mix(index * 16 + stream))) {}
  u64 next() { return mix(s += 0x9e3779b97f4a7c15ull); }
  double uni() { return static_cast<double>(next() >> 11) * 0x1p-53; }
  u64 below(u64 n) { return next() % n; }
};
enum Stream : u64 { kBlockS, kTileS, kDriverS, kMacroS, kMacroPinS, kPortS, kWeightS };

struct File {
  explicit File(const std::string& p) : path(p), f(std::fopen(p.c_str(), "wb")) {
    if (!f) throw std::runtime_error("cannot write " + p + ": " + std::strerror(errno));
  }
  ~File() {
    if (f) std::fclose(f);
  }
  File(const File&) = delete;
  File& operator=(const File&) = delete;
  void write(const std::string& s) {
    if (std::fwrite(s.data(), 1, s.size(), f) != s.size())
      throw std::runtime_error("error writing " + path + ": " + std::strerror(errno));
    bytes += s.size();
  }
  void close() {
    const int r = std::fclose(f);
    f = nullptr;
    if (r != 0) throw std::runtime_error("error writing " + path);
  }
  /// Formats items [0, n) in parallel chunks and writes them in order; only a
  /// few chunks are in memory at a time.
  template <class F>
  void stream(std::size_t n, std::size_t chunk, F&& put) {
    std::vector<std::string> buf(static_cast<std::size_t>(par::num_threads()) * 4);
    for (std::size_t at = 0; at < n; at += buf.size() * chunk) {
      par::parallel_for_each(0, buf.size(), [&](std::size_t b) {
        buf[b].clear();
        for (std::size_t i = at + b * chunk, e = std::min(n, i + chunk); i < e; ++i) put(buf[b], i);
      });
      for (const std::string& s : buf) write(s);
    }
  }
  std::string path;
  std::FILE* f;
  u64 bytes = 0;
};

void put_pt(std::string& out, Dbu x, Dbu y) {
  out += "( ";
  put_int(out, x);
  out += ' ';
  put_int(out, y);
  out += " )";
}

struct Macro {
  int kind;
  int block;
  bool flip;  // FN: pins (on the right edge in N) face left
  Point at;
};

class Generator {
 public:
  explicit Generator(const BigDesignOptions& o) : o_(o) {
    if (o.instances < 1000 || o.instances > 500'000'000)
      throw std::invalid_argument("instances must be between 1000 and 500 million");
    if (!(o.utilization >= 0.3 && o.utilization <= 0.9))
      throw std::invalid_argument("utilization must be between 0.3 and 0.9");
    if (o_.name.empty()) o_.name = "big" + std::to_string(o.instances);
  }

  BigDesignStats run(const std::string& dir) {
    std::filesystem::create_directories(dir);
    floorplan();
    HLOG_INFO(lg, "{} cells, {} macros, {}x{} blocks", nc_, macros_.size(), gx_, gy_);
    make_cells();
    make_drivers();
    invert();
    HLOG_INFO(lg, "netlist ready: {} nets, {} pins; writing", st_.nets, st_.pins);
    write_lef(dir + "/design.lef");
    write_def(dir + "/design.def");
    File f(dir + "/hermes.inputs");
    f.write("lef design.lef\ndef design.def\n");
    f.close();
    return st_;
  }

 private:
  // --- Floorplan -------------------------------------------------------------

  /// Average std-cell width in sites, from the master mix.
  double average_sites() const {
    double w = 0, a = 0;
    for (int m = 0; m < kNumComb; ++m) {
      w += kMasters[m].weight;
      a += kMasters[m].weight * kMasters[m].sites;
    }
    const double flop = 1.0 / kDepth + (1 - 1.0 / kDepth) * kExtraFlops, buf = 2.1 / 380;
    return buf * kMasters[kClkBuf].sites + (1 - buf) * (flop * kMasters[kDff].sites + (1 - flop) * a / w);
  }

  void floorplan() {
    const double n = static_cast<double>(o_.instances);
    gx_ = std::max(1, static_cast<int>(std::lround(std::sqrt(n / 100000))));
    gy_ = std::max(1, static_cast<int>(std::lround(n / 100000 / gx_)));
    const int nb = gx_ * gy_;
    cap_ = (o_.instances + nb - 1) / nb;
    const double area = static_cast<double>(cap_) * average_sites() * kSite * kRowH / o_.utilization;
    rows_ = std::max(8, static_cast<int>(std::ceil(std::sqrt(area * 1.2) / kRowH / 8)) * 8);
    per_row_ = (cap_ + rows_ - 1) / rows_;
    region_w_ = static_cast<Dbu>(std::ceil(area / static_cast<double>(rows_ * kRowH) / kSite)) * kSite;
    block_h_ = rows_ * kRowH;
    const bool macros = o_.macros && block_h_ >= 2 * kRams[2].h;
    block_w_ = region_w_ + (macros ? kMacroCol : 0);
    tc_ = static_cast<int>(std::max<std::int64_t>(1, per_row_ / 32));
    tiles_ = static_cast<u32>(nb) * static_cast<u32>(tc_) * static_cast<u32>(rows_ / 8);

    side_.assign(static_cast<std::size_t>(nb), 0);
    for (int b = 0; macros && b < nb; ++b) {
      Rng r(o_.seed, kMacroS, static_cast<u64>(b));
      if (nb > 1 && r.uni() > 0.75) continue;  // block without macros
      const bool left = r.next() & 1;
      side_[static_cast<std::size_t>(b)] = left ? 1 : 2;
      const Point o = block_origin(b);
      const Dbu x = o.x + (left ? 0 : region_w_) + (kMacroCol - kMacroW) / 2;
      Dbu y = kMacroGap / 2;
      for (;;) {
        const int k = static_cast<int>(r.below(3));
        if (y + kRams[k].h + kMacroGap / 2 > block_h_) break;
        macros_.push_back({k, b, !left, {x, o.y + y}});
        y += kRams[k].h + kMacroGap;
      }
    }
    nc_ = static_cast<u32>(o_.instances - static_cast<std::int64_t>(macros_.size()));
    die_ = {0, 0, 2 * kMargin + gx_ * block_w_, 2 * kMargin + gy_ * block_h_};

    const auto np = static_cast<std::size_t>(std::clamp(2 * std::sqrt(n), 20.0, 60000.0)) / 2;
    n_in_ = n_out_ = static_cast<u32>(np);  // in port 0 is the clock
    st_.cells = nc_;
    st_.macros = static_cast<std::int64_t>(macros_.size());
    st_.ports = n_in_ + n_out_;
    st_.rows = gy_ * rows_;
    st_.die_w_um = static_cast<double>(die_.xhi) / kDbu;
    st_.die_h_um = static_cast<double>(die_.yhi) / kDbu;
  }

  Point block_origin(int b) const { return {kMargin + (b % gx_) * block_w_, kMargin + (b / gx_) * block_h_}; }
  /// Cell region of block b: x range (blocks without macros use all of it).
  void region_x(int b, Dbu& lo, Dbu& w) const {
    const int s = side_[static_cast<std::size_t>(b)];
    lo = block_origin(b).x + (s == 1 ? block_w_ - region_w_ : 0);
    w = s == 0 ? block_w_ : region_w_;
  }
  // Cells are numbered block by block, row by row, left to right.
  u64 block_base(int b) const { return static_cast<u64>(b) * nc_ / static_cast<u64>(gx_ * gy_); }
  u64 row_base(int b, int r) const {
    const u64 lo = block_base(b), n = block_base(b + 1) - lo;
    return lo + n * static_cast<u64>(r) / static_cast<u64>(rows_);
  }
  /// Cell at a location, or kNone (outside, on a macro, past a row's end).
  u32 cell_at(double x, double y) const {
    x -= kMargin;
    y -= kMargin;
    if (x < 0 || y < 0) return kNone;
    const auto bx = static_cast<std::int64_t>(x / static_cast<double>(block_w_));
    const auto by = static_cast<std::int64_t>(y / static_cast<double>(block_h_));
    if (bx >= gx_ || by >= gy_) return kNone;
    const int b = static_cast<int>(by * gx_ + bx);
    Dbu rx, rw;
    region_x(b, rx, rw);
    const double u = (x + kMargin - static_cast<double>(rx)) / static_cast<double>(rw);
    if (u < 0 || u >= 1) return kNone;
    const int r = std::min(rows_ - 1, static_cast<int>((y - static_cast<double>(by * block_h_)) / kRowH));
    const u64 lo = row_base(b, r), hi = row_base(b, r + 1);
    const u64 id = lo + static_cast<u64>(u * static_cast<double>(per_row_));
    return id < hi ? static_cast<u32>(id) : kNone;
  }
  int block_of(u32 c) const {
    int b = static_cast<int>(static_cast<u64>(c) * static_cast<u64>(gx_ * gy_) / nc_);
    while (block_base(b + 1) <= c) ++b;
    while (block_base(b) > c) --b;
    return b;
  }
  Point center_of(u32 c, u32& tile) const {
    const int b = block_of(c);
    const u64 n = block_base(b + 1) - block_base(b);
    int r = std::min(rows_ - 1, static_cast<int>((c - block_base(b)) * static_cast<u64>(rows_) / n));
    while (row_base(b, r + 1) <= c) ++r;
    while (row_base(b, r) > c) --r;
    const auto i = static_cast<std::int64_t>(c - row_base(b, r));
    Dbu rx, rw;
    region_x(b, rx, rw);
    tile = tile_id(b, r / 8, static_cast<int>(tile_col(i)));
    return {rx + static_cast<Dbu>((static_cast<double>(i) + 0.5) / static_cast<double>(per_row_) * static_cast<double>(rw)),
            block_origin(b).y + r * kRowH + kRowH / 2};
  }

  // --- Tiles -----------------------------------------------------------------

  static constexpr int kDepth = 12;              // ring positions between regular flops
  static constexpr double kExtraFlops = 0.08;
  static constexpr std::size_t kMinClockTile = 32;  // smaller tiles have no clock buffers

  std::int64_t tile_lo(std::int64_t col) const { return (col * per_row_ + tc_ - 1) / tc_; }  // first index of a column
  std::int64_t tile_col(std::int64_t i) const { return i * tc_ / per_row_; }
  u32 tile_id(int b, int tr, int col) const {
    return static_cast<u32>(b) * static_cast<u32>(tc_ * (rows_ / 8)) + static_cast<u32>(tr * tc_ + col);
  }

  /// Level (1..) of the clock tree node that lives in tile t, 0 = none. A
  /// level-l node serves the 16^l tiles around it.
  static int clock_level(u32 t) {
    if (t == 0) return 0;
    int l = 1;
    while (t % 16 == 0) {
      t /= 16;
      ++l;
    }
    return t % 16 == 8 ? l : 0;
  }
  /// Driver of tile t's clock buffers of tree level `below`.
  u32 clock_parent(u32 t, int below) const {
    for (int l = below + 1; (u64{8} << (4 * (l - 1))) < tiles_; ++l) {
      const u64 n = ((static_cast<u64>(t) >> (4 * l)) << (4 * l)) + (u64{8} << (4 * (l - 1)));
      if (n < tiles_ && clock_node_[n] != kNone) return clock_node_[n];
    }
    return port_driver(0);
  }
  u32 clock_leaf(u32 t, u64 pick) const {
    for (u32 back = 0; back <= t && back < 64; ++back)
      if (const u32 c = clock_leaf_[2 * (t - back) + (pick & 1)]; c != kNone) return c;
    return port_driver(0);
  }

  static u8 comb_master(Rng& r) {
    double total = 0;
    for (int m = 0; m < kNumComb; ++m) total += kMasters[m].weight;
    double x = r.uni() * total;
    for (int m = 0; m < kNumComb; ++m)
      if ((x -= kMasters[m].weight) < 0) return static_cast<u8>(m);
    return 0;
  }

  /// Pass 1: masters, logic levels, and input 0 / clock pins, tile by tile.
  void make_cells() {
    master_.assign(nc_, 0);
    level_.assign(nc_, 0);
    n_sinks_ = u64{4} * nc_ + kMacroIn * macros_.size() + n_out_;
    if (n_sinks_ >= kNone) throw std::invalid_argument("design too large");
    driver_.assign(n_sinks_, kNone);
    clock_leaf_.assign(std::size_t{2} * tiles_, kNone);
    clock_node_.assign(tiles_, kNone);
    hub_.assign(tiles_, kNone);
    const int trs = rows_ / 8;
    par::parallel_for_each(0, static_cast<std::size_t>(gx_ * gy_), [&](std::size_t bs) {
      const int b = static_cast<int>(bs);
      std::vector<u32> ring;
      for (int tr = 0; tr < trs; ++tr) {
        for (int col = 0; col < tc_; ++col) {
          ring.clear();
          for (int r = tr * 8; r < tr * 8 + 8; ++r) {
            const u64 lo = row_base(b, r), hi = row_base(b, r + 1);
            for (u64 c = lo + static_cast<u64>(tile_lo(col)), e = std::min(hi, lo + static_cast<u64>(tile_lo(col + 1))); c < e; ++c)
              ring.push_back(static_cast<u32>(c));
          }
          if (ring.empty()) continue;
          const u32 t = tile_id(b, tr, col);
          Rng rng(o_.seed, kTileS, t);
          for (std::size_t i = ring.size() - 1; i > 0; --i) std::swap(ring[i], ring[rng.below(i + 1)]);
          std::size_t m = ring.size();
          if (m >= kMinClockTile) {
            for (int k = 0; k < 2; ++k) {
              clock_leaf_[2 * t + static_cast<u32>(k)] = ring[--m];
              master_[ring[m]] = kClkBuf;
            }
            if (clock_level(t)) {
              clock_node_[t] = ring[--m];
              master_[ring[m]] = kClkBuf;
            }
          }
          hub_[t] = ring[0];
          for (std::size_t k = 0; k < m; ++k) {
            const u32 c = ring[k];
            const int lv = static_cast<int>(k % kDepth);
            const bool flop = lv == 0 || rng.uni() < kExtraFlops;
            master_[c] = flop ? kDff : comb_master(rng);
            level_[c] = flop ? 0 : static_cast<u8>(lv);
            driver_[u64{4} * c] = ring[k == 0 ? m - 1 : k - 1];
          }
        }
      }
      // A row that came out too wide (small designs only) gets smaller cells.
      Dbu rx, rw;
      region_x(b, rx, rw);
      for (int r = 0; r < rows_; ++r) {
        const u64 lo = row_base(b, r), hi = row_base(b, r + 1);
        Dbu w = 0;
        for (u64 c = lo; c < hi; ++c) w += width(static_cast<u32>(c));
        for (u64 c = lo; c < hi && w > rw; ++c) {
          if (master_[c] >= kNumComb) continue;
          w -= width(static_cast<u32>(c)) - kMasters[0].sites * kSite;
          master_[c] = 0;
        }
        if (w > rw) throw std::runtime_error("row overfull: lower the utilization");
      }
    });
    st_.flops = static_cast<std::int64_t>(std::count(master_.begin(), master_.end(), kDff));
  }

  Dbu width(u32 c) const { return kMasters[master_[c]].sites * kSite; }

  // Driver ids: cells, then macro outputs, then input ports.
  u32 macro_driver(std::size_t m, int j) const { return nc_ + static_cast<u32>(m) * kData + static_cast<u32>(j); }
  u32 port_driver(u32 p) const { return nc_ + static_cast<u32>(macros_.size()) * kData + p; }
  u64 num_drivers() const { return static_cast<u64>(port_driver(0)) + n_in_; }
  // Sink ids: 4 per cell, then macro inputs, then output ports.
  u64 macro_sink(std::size_t m, int j) const { return u64{4} * nc_ + m * kMacroIn + static_cast<u64>(j); }
  u64 port_sink(u32 p) const { return u64{4} * nc_ + macros_.size() * kMacroIn + p; }

  /// Location of port p of the n_in_ + n_out_ ports, evenly around the die.
  Point port_at(u32 p) const {
    const Dbu w = die_.xhi, h = die_.yhi;
    Dbu t = static_cast<Dbu>((p + 0.5) / (n_in_ + n_out_) * static_cast<double>(2 * (w + h)));
    if (t < w) return {t, 0};
    if ((t -= w) < h) return {w, t};
    if ((t -= h) < w) return {w - t, h};
    return {0, h - (t - w)};
  }
  Point in_port_at(u32 p) const { return port_at(2 * p); }
  Point out_port_at(u32 p) const { return port_at(2 * p + 1); }

  /// A cell at a power-law distance from `from`: P(distance > r) = (r0/r)^1.1.
  u32 near(Rng& r, Point from, double r0) const {
    r0 = std::min(r0, static_cast<double>(std::min(die_.xhi, die_.yhi)) / 4);
    const double d = r0 * std::pow(1.0 - r.uni(), -1.0 / 1.1), a = 6.283185307179586 * r.uni();
    if (d > static_cast<double>(die_.xhi + die_.yhi)) return kNone;
    return cell_at(static_cast<double>(from.x) + d * std::cos(a), static_cast<double>(from.y) + d * std::sin(a));
  }
  /// Signal driver near `from` for a sink of logic level `level` (0 = flop or
  /// endpoint: any level may drive it).
  u32 pick_driver(Rng& r, Point from, double r0, int level, u32 self) const {
    for (int tries = 0; tries < 400; ++tries) {
      const u32 d = near(r, from, r0);
      if (d == kNone || d == self || master_[d] == kClkBuf) continue;
      if (level > 0 && level_[d] >= level) continue;
      // Some outputs are more popular than others: spreads the fanout.
      const u64 w = Rng(o_.seed, kWeightS, d).next() % 16;
      if (w < 14 && r.uni() > (w < 10 ? 0.2 : 0.5)) continue;
      return d;
    }
    return hub_[0];  // a flop
  }
  /// Rewires one spare input (slot >= 1) near `at` to driver d.
  void steal_input(Rng& r, Point at, double r0, u32 d) {
    for (int tries = 0; tries < 10000; ++tries) {
      const u32 c = near(r, at, r0);
      if (c == kNone || master_[c] >= kNumComb || kMasters[master_[c]].inputs < 2) continue;
      u32& slot = driver_[u64{4} * c + 1];
      if (slot != kNone) continue;
      slot = d;
      return;
    }
    throw std::runtime_error("no free input for a macro or port; design too small");
  }

  /// Pass 2: all other input pins.
  void make_drivers() {
    // Macros and ports first (serial: they claim cell inputs).
    for (std::size_t m = 0; m < macros_.size(); ++m) {
      const Macro& mc = macros_[m];
      Rng r(o_.seed, kMacroPinS, m);
      const Dbu h = kRams[mc.kind].h;
      auto at = [&](int j, int n) -> Point {
        return {mc.at.x + (mc.flip ? 0 : kMacroW), mc.at.y + h * (2 * j + 1) / (2 * n)};
      };
      for (int j = 0; j < kData; ++j)
        for (u64 k = 0, f = 1 + r.below(3); k < f; ++k) steal_input(r, at(j, kData), 40000, macro_driver(m, j));
      u32 tile = 0;
      for (int j = 0; j < kMacroIn; ++j) {
        const u32 d = pick_driver(r, at(j, kMacroIn), 40000, 0, kNone);
        if (j == kMacroCk) center_of(d, tile);
        driver_[macro_sink(m, j)] = j == kMacroCk ? clock_leaf(tile, r.next()) : d;
      }
    }
    for (u32 p = 1; p < n_in_; ++p) {
      Rng r(o_.seed, kPortS, 2 * p);
      steal_input(r, in_port_at(p), 60000, port_driver(p));
    }
    for (u32 p = 0; p < n_out_; ++p) {
      Rng r(o_.seed, kPortS, 2 * p + 1);
      driver_[port_sink(p)] = pick_driver(r, out_port_at(p), 60000, 0, kNone);
    }
    // Clock tree inputs.
    par::parallel_for(0, tiles_, 1024, [&](std::size_t lo, std::size_t hi) {
      for (std::size_t t = lo; t < hi; ++t) {
        for (int k = 0; k < 2; ++k)
          if (const u32 c = clock_leaf_[2 * t + static_cast<std::size_t>(k)]; c != kNone)
            driver_[u64{4} * c] = clock_parent(static_cast<u32>(t), 0);
        if (const u32 c = clock_node_[t]; c != kNone)
          driver_[u64{4} * c] = clock_parent(static_cast<u32>(t), clock_level(static_cast<u32>(t)));
      }
    });
    par::parallel_for(0, nc_, 16384, [&](std::size_t lo, std::size_t hi) {
      for (std::size_t i = lo; i < hi; ++i) {
        const u32 c = static_cast<u32>(i);
        const u8 m = master_[c];
        if (kMasters[m].inputs < 2) {
          driver_[u64{4} * c + 1] = kNone;
          continue;
        }
        u32 t = 0;
        const Point at = center_of(c, t);
        Rng r(o_.seed, kDriverS, c);
        if (m == kDff) {
          driver_[u64{4} * c + 1] = clock_leaf(t, r.next());
          continue;
        }
        for (int s = 1; s < kMasters[m].inputs; ++s) {
          u32& d = driver_[u64{4} * c + static_cast<u64>(s)];
          if (d != kNone) continue;  // macro output or port
          if (r.uni() < 0.02) {
            d = hub_[t & ~u32{7}];  // enable/reset-like net shared by 8 tiles
            if (d != kNone) continue;
          }
          d = pick_driver(r, at, 4000, level_[c], c);
        }
      }
    });
  }

  /// Sinks per driver: counting sort of driver_ into first_/sinks_.
  void invert() {
    const u64 nd = num_drivers();
    first_.assign(nd + 1, 0);
    par::parallel_for(0, n_sinks_, 65536, [&](std::size_t lo, std::size_t hi) {
      for (std::size_t s = lo; s < hi; ++s)
        if (driver_[s] != kNone) __atomic_fetch_add(&first_[driver_[s]], 1u, __ATOMIC_RELAXED);
    });
    u32 sum = 0;
    for (u64 d = 0; d <= nd; ++d) {
      const u32 n = first_[d];
      sum += n;
      first_[d] = sum;  // end of d; the fill below counts down to its start
      if (!n) continue;
      ++st_.nets;
      ++(n == 1 ? st_.fanout_1 : n <= 4 ? st_.fanout_2_4 : n <= 16 ? st_.fanout_5_16 : st_.fanout_over_16);
      st_.max_fanout = std::max<std::int64_t>(st_.max_fanout, n);
    }
    st_.pins = st_.nets + sum;
    sinks_.resize(sum);
    par::parallel_for(0, n_sinks_, 65536, [&](std::size_t lo, std::size_t hi) {
      for (std::size_t s = lo; s < hi; ++s)
        if (driver_[s] != kNone)
          sinks_[__atomic_sub_fetch(&first_[driver_[s]], 1u, __ATOMIC_RELAXED)] = static_cast<u32>(s);
    });
    std::vector<u32>().swap(driver_);
    par::parallel_for(0, nd, 65536, [&](std::size_t lo, std::size_t hi) {
      for (std::size_t d = lo; d < hi; ++d) std::sort(sinks_.begin() + first_[d], sinks_.begin() + first_[d + 1]);
    });
  }

  // --- Output ------------------------------------------------------------------

  void write_lef(const std::string& path) {
    std::string s =
        "VERSION 5.8 ;\nBUSBITCHARS \"[]\" ;\nDIVIDERCHAR \"/\" ;\n\nUNITS\n  DATABASE MICRONS 2000 ;\nEND UNITS\n\n"
        "MANUFACTURINGGRID 0.0005 ;\n\n";
    auto num = [&](double v) { put_double(s, std::round(v * 1e6) / 1e6); };
    auto um = [&](Dbu v) { num(static_cast<double>(v) / kDbu); };
    int k = 0;
    for (const Layer& l : kLayers) {
      ++k;
      const std::string name = "metal" + std::to_string(k);
      s += "LAYER " + name + "\n  TYPE ROUTING ;\n  DIRECTION " + (k % 2 ? "VERTICAL" : "HORIZONTAL") + " ;\n  PITCH ";
      num(l.pitch);
      s += " ;\n  OFFSET ";
      num(l.pitch / 2);
      s += " ;\n  WIDTH ";
      num(l.width);
      s += " ;\n  SPACING ";
      num(l.width);
      s += " ;\n  RESISTANCE RPERSQ ";
      put_double(s, l.r);
      s += " ;\n  CAPACITANCE CPERSQDIST ";
      put_double(s, l.c);
      s += " ;\nEND " + name + "\n\n";
      if (k == static_cast<int>(std::size(kLayers))) break;
      const std::string via = "via" + std::to_string(k);
      s += "LAYER " + via + "\n  TYPE CUT ;\n  SPACING ";
      num(l.width);
      s += " ;\n  WIDTH ";
      num(l.width);
      s += " ;\nEND " + via + "\n\n";
    }
    s += "SITE core\n  CLASS CORE ;\n  SYMMETRY Y ;\n  SIZE ";
    um(kSite);
    s += " BY ";
    um(kRowH);
    s += " ;\nEND core\n\n";
    auto pin = [&](const std::string& name, bool out, const char* use, const char* layer, Dbu x, Dbu y, Dbu hw, Dbu hh) {
      s += "  PIN " + name + "\n    DIRECTION " + (out ? "OUTPUT" : "INPUT") + " ;\n    USE " + use +
           " ;\n    PORT\n      LAYER " + layer + " ;\n      RECT ";
      um(x - hw);
      s += ' ';
      um(y - hh);
      s += ' ';
      um(x + hw);
      s += ' ';
      um(y + hh);
      s += " ;\n    END\n  END " + name + "\n";
    };
    auto head = [&](const std::string& name, const char* cls, Dbu w, Dbu h, bool core) {
      s += "MACRO " + name + "\n  CLASS " + cls + " ;\n  ORIGIN 0 0 ;\n  SIZE ";
      um(w);
      s += " BY ";
      um(h);
      s += core ? " ;\n  SYMMETRY X Y ;\n  SITE core ;\n" : " ;\n  SYMMETRY X Y ;\n";
    };
    for (int m = 0; m < static_cast<int>(std::size(kMasters)); ++m) {
      const Master& c = kMasters[m];
      const Dbu w = c.sites * kSite;
      head(c.name, "CORE", w, kRowH, true);
      // One track column per pin, output last.
      auto px = [&](int j) { return (c.sites * j + c.sites / 2) / (c.inputs + 1) * kSite + kSite / 2; };
      for (int j = 0; j < c.inputs; ++j)
        pin(in_pin(static_cast<u8>(m), j), false, m == kDff && j == 1 ? "CLOCK" : "SIGNAL", "metal1", px(j),
            j % 2 ? 1400 : 1000, 50, 200);
      pin(out_pin(static_cast<u8>(m)), true, m == kClkBuf ? "CLOCK" : "SIGNAL", "metal1", px(c.inputs), 1200, 50, 400);
      s += std::string("END ") + c.name + "\n\n";
    }
    for (const auto& ram : kRams) {
      head(ram.name, "BLOCK", kMacroW, ram.h, false);
      // Pins on the right edge, on metal4 (horizontal).
      for (int j = 0; j < kData; ++j)
        pin("Q[" + std::to_string(j) + "]", true, "SIGNAL", "metal4", kMacroW - 200, ram.h * (2 * j + 1) / (2 * kData), 200, 50);
      for (int j = 0; j < kMacroIn; ++j) {
        std::string name;
        put_macro_in(name, j);
        pin(name, false, j == kMacroCk ? "CLOCK" : "SIGNAL", "metal4", kMacroW - 200,
            ram.h * (2 * j + 1) / (2 * kMacroIn) + 400, 200, 50);
      }
      s += "  OBS\n";
      for (int l = 1; l <= 4; ++l) {
        s += "    LAYER metal" + std::to_string(l) + " ;\n      RECT 0 0 ";
        um(kMacroW - 600);
        s += ' ';
        um(ram.h);
        s += " ;\n";
      }
      s += std::string("  END\nEND ") + ram.name + "\n\n";
    }
    s += "END LIBRARY\n";
    File f(path);
    f.write(s);
    f.close();
    st_.lef_bytes = f.bytes;
  }

  void put_driver_net(std::string& s, u32 d) const {
    if (d < nc_) {
      s += 'n';
      put_int(s, d);
    } else if (const u32 q = d - nc_; q < macros_.size() * kData) {
      s += "ram";
      put_int(s, q / kData);
      s += "_q";
      put_int(s, q % kData);
    } else {
      put_in_port(s, d - port_driver(0));
    }
  }
  static void put_in_port(std::string& s, u32 p) {
    if (p == 0) {
      s += "clk";
    } else {
      s += "in";
      put_int(s, p);
    }
  }

  void write_def(const std::string& path) {
    File f(path);
    std::string s = "VERSION 5.8 ;\nDIVIDERCHAR \"/\" ;\nBUSBITCHARS \"[]\" ;\nDESIGN " + o_.name +
                    " ;\nUNITS DISTANCE MICRONS 2000 ;\n\nDIEAREA ( 0 0 ) ";
    put_pt(s, die_.xhi, die_.yhi);
    s += " ;\n\n";
    const Dbu sites = gx_ * block_w_ / kSite;
    for (std::int64_t r = 0; r < st_.rows; ++r) {
      s += "ROW row_";
      put_int(s, r);
      s += " core ";
      put_int(s, kMargin);
      s += ' ';
      put_int(s, kMargin + r * kRowH);
      s += r % 2 ? " FS DO " : " N DO ";
      put_int(s, sites);
      s += " BY 1 STEP ";
      put_int(s, kSite);
      s += " 0 ;\n";
    }
    for (int l = static_cast<int>(std::size(kLayers)); l-- > 0;) {
      const Dbu step = static_cast<Dbu>(std::lround(kLayers[l].pitch * kDbu));
      const bool vertical = l % 2 == 0;
      s += vertical ? "TRACKS X " : "TRACKS Y ";
      put_int(s, step / 2);
      s += " DO ";
      put_int(s, (vertical ? die_.xhi : die_.yhi) / step);
      s += " STEP ";
      put_int(s, step);
      s += " LAYER metal" + std::to_string(l + 1) + " ;\n";
    }
    s += "\nCOMPONENTS ";
    put_int(s, o_.instances);
    s += " ;\n";
    f.write(s);
    // One item per row of a block.
    std::vector<double> area(static_cast<std::size_t>(gx_ * gy_) * static_cast<std::size_t>(rows_), 0);
    f.stream(area.size(), 16, [&](std::string& out, std::size_t i) {
      area[i] = put_row(out, static_cast<int>(i / static_cast<std::size_t>(rows_)), static_cast<int>(i % static_cast<std::size_t>(rows_)));
    });
    double cell_area = 0, macro_area = 0;
    for (double a : area) cell_area += a;
    s.clear();
    for (std::size_t m = 0; m < macros_.size(); ++m) {
      const Macro& mc = macros_[m];
      macro_area += static_cast<double>(kMacroW) * static_cast<double>(kRams[mc.kind].h);
      s += "- ram" + std::to_string(m) + ' ' + kRams[mc.kind].name + " + FIXED ";
      put_pt(s, mc.at.x, mc.at.y);
      s += mc.flip ? " FN ;\n" : " N ;\n";
    }
    st_.utilization = cell_area / (static_cast<double>(die_.xhi) * static_cast<double>(die_.yhi) - macro_area);

    s += "END COMPONENTS\n\nPINS " + std::to_string(n_in_ + n_out_) + " ;\n";
    auto port = [&](const std::string& name, const std::string& net, const char* dir, const char* use, Point at) {
      s += "- " + name + " + NET " + net + " + DIRECTION " + dir + " + USE " + use;
      s += " + LAYER metal5 ( -100 -100 ) ( 100 100 ) + FIXED ";
      put_pt(s, at.x, at.y);
      s += " N ;\n";
    };
    for (u32 p = 0; p < n_in_; ++p) {
      std::string name;
      put_in_port(name, p);
      port(name, name, "INPUT", p ? "SIGNAL" : "CLOCK", in_port_at(p));
    }
    // sinks_ is sorted by driver, so find each output port's net by scan.
    std::vector<u32> out_net(n_out_, kNone);
    par::parallel_for(0, num_drivers(), 65536, [&](std::size_t lo, std::size_t hi) {
      for (std::size_t d = lo; d < hi; ++d)
        for (u32 k = first_[d]; k < first_[d + 1]; ++k)
          if (sinks_[k] >= port_sink(0)) out_net[sinks_[k] - port_sink(0)] = static_cast<u32>(d);
    });
    for (u32 p = 0; p < n_out_; ++p) {
      std::string net;
      put_driver_net(net, out_net[p]);
      port("out" + std::to_string(p), net, "OUTPUT", "SIGNAL", out_port_at(p));
    }
    s += "END PINS\n\nNETS " + std::to_string(st_.nets) + " ;\n";
    f.write(s);
    f.stream(num_drivers(), 8192, [&](std::string& out, std::size_t d) { put_net(out, static_cast<u32>(d)); });
    f.write("END NETS\n\nEND DESIGN\n");
    f.close();
    st_.def_bytes = f.bytes;
  }

  /// Components of one row of a block; returns their area.
  double put_row(std::string& out, int b, int r) const {
    const u64 lo = row_base(b, r), n = row_base(b, r + 1) - lo;
    Dbu rx, rw;
    region_x(b, rx, rw);
    thread_local std::vector<Dbu> x;
    x.resize(n);
    // Even pitch; a cell that does not fit its slot pushes the next ones.
    Dbu end = 0, w = 0;
    for (u64 i = 0; i < n; ++i) {
      const Dbu want = static_cast<Dbu>(static_cast<double>(i) / static_cast<double>(per_row_) * static_cast<double>(rw)) / kSite * kSite;
      x[i] = std::max(end, want);
      end = x[i] + width(static_cast<u32>(lo + i));
    }
    end = rw;
    for (u64 i = n; i-- > 0;) {
      const Dbu cw = width(static_cast<u32>(lo + i));
      x[i] = std::min(x[i], end - cw);
      end = x[i];
      w += cw;
    }
    const Dbu y = block_origin(b).y + r * kRowH;
    const bool flip = ((b / gx_) * rows_ + r) % 2;
    for (u64 i = 0; i < n; ++i) {
      out += "- u";
      put_int(out, static_cast<long long>(lo + i));
      out += ' ';
      out += kMasters[master_[lo + i]].name;
      out += " + PLACED ";
      put_pt(out, rx + x[i], y);
      out += flip ? " FS ;\n" : " N ;\n";
    }
    return static_cast<double>(w) * kRowH;
  }

  void put_net(std::string& out, u32 d) const {
    const u32 lo = first_[d], hi = first_[d + 1];
    if (lo == hi) return;
    out += "- ";
    put_driver_net(out, d);
    if (d < nc_) {
      out += " ( u";
      put_int(out, d);
      out += ' ';
      out += out_pin(master_[d]);
    } else if (const u32 q = d - nc_; q < macros_.size() * kData) {
      out += " ( ram";
      put_int(out, q / kData);
      out += " Q[";
      put_int(out, q % kData);
      out += ']';
    } else {
      out += " ( PIN ";
      put_in_port(out, d - port_driver(0));
    }
    out += " )";
    int k = 0;
    for (u32 i = lo; i < hi; ++i) {
      out += ++k % 8 == 0 ? "\n  ( " : " ( ";
      const u64 s = sinks_[i];
      if (s < u64{4} * nc_) {
        out += 'u';
        put_int(out, static_cast<long long>(s / 4));
        out += ' ';
        out += in_pin(master_[s / 4], static_cast<int>(s % 4));
      } else if (const u64 q = s - u64{4} * nc_; q < macros_.size() * kMacroIn) {
        out += "ram";
        put_int(out, static_cast<long long>(q / kMacroIn));
        out += ' ';
        put_macro_in(out, static_cast<int>(q % kMacroIn));
      } else {
        out += "PIN out";
        put_int(out, static_cast<long long>(s - port_sink(0)));
      }
      out += " )";
    }
    const bool clock = d == port_driver(0) || (d < nc_ && master_[d] == kClkBuf);
    out += clock ? " + USE CLOCK ;\n" : " ;\n";
  }

  BigDesignOptions o_;
  BigDesignStats st_;
  // Floorplan.
  int gx_ = 1, gy_ = 1, rows_ = 8, tc_ = 1;
  std::int64_t cap_ = 0, per_row_ = 0;  // most cells in a block / in a row of a block
  Dbu region_w_ = 0, block_w_ = 0, block_h_ = 0;
  Rect die_;
  std::vector<u8> side_;  // macro column of each block: 0 none, 1 left, 2 right
  std::vector<Macro> macros_;
  u32 nc_ = 0, n_in_ = 0, n_out_ = 0, tiles_ = 0;
  // Netlist.
  std::vector<u8> master_, level_;                 // per cell
  std::vector<u32> clock_leaf_, clock_node_, hub_;  // per tile
  u64 n_sinks_ = 0;
  std::vector<u32> driver_;                        // per sink id
  std::vector<u32> first_, sinks_;                 // sinks of each driver
};

}  // namespace

BigDesignStats write_big_design(const std::string& dir, const BigDesignOptions& o) {
  return Generator(o).run(dir);
}

}  // namespace hermes::io
