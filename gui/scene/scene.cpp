#include "gui/scene/scene.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <utility>

#include "hermes/par/parallel.hpp"

namespace hermes::gui {

namespace {

double now_ms() {
  return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

// Calls f(row_lo, row_hi) on bands of rows in three phases (row mod 3), so
// tasks running together never touch neighboring bands. Used for scatters
// where an item may spill one band up or down: every bin then receives its
// contributions in a fixed order, independent of the thread count.
template <class F>
void three_phase_rows(int nrows, F&& f, bool parallel = true) {
  if (!parallel) {
    for (int r = 0; r < nrows; ++r) f(r);
    return;
  }
  for (int phase = 0; phase < 3; ++phase) {
    const int count = nrows > phase ? (nrows - phase + 2) / 3 : 0;
    par::parallel_for_each(0, static_cast<std::size_t>(count),
                           [&](std::size_t k) { f(static_cast<int>(k) * 3 + phase); });
  }
}

// Adds the area of world rect r (relative coordinates) into image `img`.
inline void splat_area(ScalarImage& img, double bw, double bh, double x0, double y0, double x1, double y1,
                       double scale) {
  const int w = img.w, h = img.h;
  int ix0 = static_cast<int>(x0 / bw), ix1 = static_cast<int>(x1 / bw);
  int iy0 = static_cast<int>(y0 / bh), iy1 = static_cast<int>(y1 / bh);
  ix0 = std::clamp(ix0, 0, w - 1);
  ix1 = std::clamp(ix1, 0, w - 1);
  iy0 = std::clamp(iy0, 0, h - 1);
  iy1 = std::clamp(iy1, 0, h - 1);
  for (int iy = iy0; iy <= iy1; ++iy) {
    const double oy = std::min(y1, (iy + 1) * bh) - std::max(y0, iy * bh);
    if (oy <= 0) continue;
    float* row = img.values.data() + static_cast<std::size_t>(iy) * w;
    for (int ix = ix0; ix <= ix1; ++ix) {
      const double ox = std::min(x1, (ix + 1) * bw) - std::max(x0, ix * bw);
      if (ox > 0) row[ix] += static_cast<float>(ox * oy * scale);
    }
  }
}

void finish_range(ScalarImage& img) {
  float lo = std::numeric_limits<float>::max(), hi = std::numeric_limits<float>::lowest();
  for (float v : img.values) {
    lo = std::min(lo, v);
    hi = std::max(hi, v);
  }
  if (img.values.empty()) lo = hi = 0;
  img.vmin = lo;
  img.vmax = hi;
}

}  // namespace

void Scene::tiles_for(const Rect& world, int& ix0, int& iy0, int& ix1, int& iy1) const {
  const double x0 = static_cast<double>(world.xlo - origin.x), x1 = static_cast<double>(world.xhi - origin.x);
  const double y0 = static_cast<double>(world.ylo - origin.y), y1 = static_cast<double>(world.yhi - origin.y);
  auto cl = [](double v, int n) { return static_cast<int>(std::clamp(v, 0.0, static_cast<double>(n - 1))); };
  ix0 = cl(std::floor(x0 / tile_w), tiles_x);
  ix1 = cl(std::floor(x1 / tile_w), tiles_x);
  iy0 = cl(std::floor(y0 / tile_h), tiles_y);
  iy1 = cl(std::floor(y1 / tile_h), tiles_y);
}

std::shared_ptr<Scene> build_scene(std::shared_ptr<const DesignSnapshot> snap, const SceneOptions& o) {
  const double t0 = now_ms();
  auto sc = std::make_shared<Scene>();
  Scene& s = *sc;
  s.snap = snap;
  s.version = snap->version();
  s.die = snap->die();
  s.origin = {s.die.xlo, s.die.ylo};
  const double dw = std::max<double>(1.0, static_cast<double>(s.die.width()));
  const double dh = std::max<double>(1.0, static_cast<double>(s.die.height()));

  const auto& arr = snap->cell_array();
  const auto order = snap->cell_order();
  const std::size_t n = arr.size();
  auto id_of = [&](std::size_t i) { return order.empty() ? static_cast<Id>(i) : order[i]; };

  // Pass 1 (parallel blocks): classify, stats.
  constexpr std::size_t kBlocks = 64;
  const std::size_t bs = (n + kBlocks - 1) / kBlocks;
  struct BlockStats {
    std::size_t std = 0, fixed = 0, macros = 0, unplaced = 0;
    double sum_w = 0, sum_h = 0;
    Dbu max_w = 0, max_h = 0;
  };
  std::vector<BlockStats> bst(kBlocks);
  par::parallel_for_each(0, kBlocks, [&](std::size_t b) {
    BlockStats& st = bst[b];
    const std::size_t e = std::min(n, (b + 1) * bs);
    for (std::size_t i = b * bs; i < e; ++i) {
      const Cell& c = arr[i];
      if (c.removed) continue;
      if (c.is_macro) {
        ++st.macros;
        continue;
      }
      ++st.std;
      st.fixed += c.fixed;
      st.unplaced += !c.placed;
      st.sum_w += static_cast<double>(c.width);
      st.sum_h += static_cast<double>(c.height);
      st.max_w = std::max(st.max_w, c.width);
      st.max_h = std::max(st.max_h, c.height);
    }
  });
  Dbu max_w = 0, max_h = 0;
  double sum_w = 0, sum_h = 0;
  for (const BlockStats& st : bst) {
    s.num_std += st.std;
    s.num_fixed_std += st.fixed;
    s.num_macros += st.macros;
    s.num_unplaced += st.unplaced;
    sum_w += st.sum_w;
    sum_h += st.sum_h;
    max_w = std::max(max_w, st.max_w);
    max_h = std::max(max_h, st.max_h);
  }
  s.max_cell_w = static_cast<float>(max_w);
  s.max_cell_h = static_cast<float>(max_h);
  s.avg_cell_w = s.num_std ? sum_w / static_cast<double>(s.num_std) : 0.0;
  s.avg_cell_h = s.num_std ? sum_h / static_cast<double>(s.num_std) : 0.0;

  // Tile grid: ~64+ cells per tile, tiles at least 2 cells tall/wide so a
  // cell spills at most into the neighboring tile row (three-phase scatter).
  int t = static_cast<int>(std::sqrt(static_cast<double>(s.num_std) / 64.0));
  t = std::clamp(t, 1, std::max(1, o.tiles_per_side));
  s.tiles_x = std::max(1, std::min(t, static_cast<int>(dw / std::max<double>(1.0, 2.0 * max_w))));
  s.tiles_y = std::max(1, std::min(t, static_cast<int>(dh / std::max<double>(1.0, 2.0 * max_h))));
  s.tile_w = dw / s.tiles_x;
  s.tile_h = dh / s.tiles_y;
  const std::size_t T = static_cast<std::size_t>(s.tiles_x) * s.tiles_y;

  auto tile_of = [&](const Cell& c) -> std::uint32_t {
    const double cx = static_cast<double>(c.loc.x - s.origin.x) + c.width * 0.5;
    const double cy = static_cast<double>(c.loc.y - s.origin.y) + c.height * 0.5;
    const int ix = std::clamp(static_cast<int>(cx / s.tile_w), 0, s.tiles_x - 1);
    const int iy = std::clamp(static_cast<int>(cy / s.tile_h), 0, s.tiles_y - 1);
    return static_cast<std::uint32_t>(iy * s.tiles_x + ix);
  };

  // Pass 2: per-block tile histograms -> offsets (tile-major, then block).
  std::vector<std::uint32_t> counts(kBlocks * T, 0);
  par::parallel_for_each(0, kBlocks, [&](std::size_t b) {
    std::uint32_t* cnt = counts.data() + b * T;
    const std::size_t e = std::min(n, (b + 1) * bs);
    for (std::size_t i = b * bs; i < e; ++i) {
      const Cell& c = arr[i];
      if (c.removed || c.is_macro) continue;
      ++cnt[tile_of(c)];
    }
  });
  s.tile_begin.assign(T + 1, 0);
  std::uint32_t total = 0;
  for (std::size_t tile = 0; tile < T; ++tile) {
    s.tile_begin[tile] = total;
    for (std::size_t b = 0; b < kBlocks; ++b) {
      const std::uint32_t c = counts[b * T + tile];
      counts[b * T + tile] = total;
      total += c;
    }
  }
  s.tile_begin[T] = total;
  s.cells.resize(total);
  s.cell_ids.resize(total);
  // Pass 3: scatter.
  par::parallel_for_each(0, kBlocks, [&](std::size_t b) {
    std::uint32_t* off = counts.data() + b * T;
    const std::size_t e = std::min(n, (b + 1) * bs);
    for (std::size_t i = b * bs; i < e; ++i) {
      const Cell& c = arr[i];
      if (c.removed || c.is_macro) continue;
      const std::uint32_t k = off[tile_of(c)]++;
      const float x0 = s.fx(c.loc.x), y0 = s.fy(c.loc.y);
      std::uint32_t flags = (c.fixed ? style::kFixed : 0u) | (c.placed ? 0u : style::kUnplaced);
      s.cells[k] = {x0, y0, x0 + static_cast<float>(c.width), y0 + static_cast<float>(c.height),
                    style::make(c.fixed ? LayerSet::kFixedCells : LayerSet::kStdCells, flags)};
      s.cell_ids[k] = id_of(i);
    }
  });

  // Macros (serial: few), I/O pins, rows.
  for (std::size_t i = 0; i < n; ++i) {
    const Cell& c = arr[i];
    if (c.removed || !c.is_macro) continue;
    const float x0 = s.fx(c.loc.x), y0 = s.fy(c.loc.y);
    s.macros.push_back({x0, y0, x0 + static_cast<float>(c.width), y0 + static_cast<float>(c.height),
                        style::make(LayerSet::kMacros, c.fixed ? style::kFixed : 0u)});
    s.macro_ids.push_back(id_of(i));
  }
  for (Id p : snap->io_pins()) {
    const Point q = snap->pin_location(p);
    s.io_pins.push_back({s.fx(q.x), s.fy(q.y), 4.0f, 0.0f, style::make(LayerSet::kIoPins, style::kMarker)});
    s.io_pin_ids.push_back(p);
  }
  for (const Row& r : snap->rows()) {
    const float x0 = s.fx(r.origin.x), y0 = s.fy(r.origin.y);
    const float x1 = x0 + static_cast<float>(r.site_step) * static_cast<float>(r.num_sites);
    s.rows.push_back({x0, y0, x1, y0, style::make(LayerSet::kRows)});
  }

  // Density image: std-cell area / bin area, aspect like the die.
  const double td = now_ms();
  {
    ScalarImage& img = s.density;
    const int side = std::max(16, o.density_max_side);
    img.w = dw >= dh ? side : std::max(1, static_cast<int>(side * dw / dh));
    img.h = dh >= dw ? side : std::max(1, static_cast<int>(side * dh / dw));
    img.region = s.die;
    img.name = "Cell density";
    img.unit = "area ratio";
    img.values.assign(static_cast<std::size_t>(img.w) * img.h, 0.0f);
    const double bw = dw / img.w, bh = dh / img.h;
    const double inv = 1.0 / (bw * bh);
    // Parallel only when a density row cannot be shared by tile rows three
    // apart (see three_phase_rows).
    const bool safe = bh <= s.tile_h && s.max_cell_h * 2.0 <= s.tile_h;
    // Map tile rows to density rows: tile row iy covers cells whose centers
    // are in it; with tiles >= 2 cells tall a cell spills into neighbors
    // only, so three phases keep writers apart.
    three_phase_rows(s.tiles_y, [&](int iy) {
      const auto [b, e] = s.tile_row_range(iy, 0, s.tiles_x - 1);
      for (std::uint32_t k = b; k < e; ++k) {
        const Instance& r = s.cells[k];
        splat_area(img, bw, bh, r.x0, r.y0, r.x1, r.y1, inv);
      }
    }, safe);
    finish_range(img);
    if (o.pin_density) {
      ScalarImage& pd = s.pin_density;
      pd.w = img.w;
      pd.h = img.h;
      pd.region = s.die;
      pd.name = "Pin density";
      const double dbu = snap->dbu_per_micron() > 0 ? snap->dbu_per_micron() : 1.0;
      pd.unit = snap->dbu_per_micron() > 0 ? "pins/um^2" : "pins/DBU^2";
      pd.values.assign(img.values.size(), 0.0f);
      const float per = static_cast<float>(dbu * dbu * inv);
      three_phase_rows(s.tiles_y, [&](int iy) {
        const auto [b, e] = s.tile_row_range(iy, 0, s.tiles_x - 1);
        for (std::uint32_t k = b; k < e; ++k) {
          for (Id p : snap->cell_pins(s.cell_ids[k])) {
            const Point q = snap->pin_location(p);
            const int ix = std::clamp(static_cast<int>(static_cast<double>(q.x - s.origin.x) / bw), 0, pd.w - 1);
            const int jy = std::clamp(static_cast<int>(static_cast<double>(q.y - s.origin.y) / bh), 0, pd.h - 1);
            pd.values[static_cast<std::size_t>(jy) * pd.w + ix] += per;
          }
        }
      }, safe);
      for (Id id : s.macro_ids)
        for (Id p : snap->cell_pins(id)) {
          const Point q = snap->pin_location(p);
          const int ix = std::clamp(static_cast<int>(static_cast<double>(q.x - s.origin.x) / bw), 0, pd.w - 1);
          const int jy = std::clamp(static_cast<int>(static_cast<double>(q.y - s.origin.y) / bh), 0, pd.h - 1);
          pd.values[static_cast<std::size_t>(jy) * pd.w + ix] += per;
        }
      finish_range(pd);
    }
  }
  const double t1 = now_ms();
  s.density_ms = t1 - td;
  s.build_ms = t1 - t0;
  return sc;
}

// --- Detail ------------------------------------------------------------------

namespace {
inline int metal_display_layer(int metal) {
  return LayerSet::kFirstMetal + metal;
}

inline Id net_rule(const DesignSnapshot& s, Id net) {
  return static_cast<std::size_t>(net) < s.num_nets() ? s.net(net).rule : kInvalidId;
}

inline Instance wire_instance(const RouteShapes& r, const Scene& sc, const WireRange::iterator& it, Id rule) {
  const RouteShapes::Wire w = *it;
  const Point o{r.grid().region().xlo, r.grid().region().ylo};
  const double width = w.own_rule ? static_cast<double>(r.own_width(it)) : r.stack().exact_wire_width(w.layer, rule);
  return {sc.fx(o.x + w.x), sc.fy(o.y + w.y), sc.fx(o.x + w.x1()), sc.fy(o.y + w.y1()),
          style::make_wire(metal_display_layer(w.layer), width, width != r.stack().exact_wire_width(w.layer))};
}
/// A patch as a wire: the end of a wire's metal is half its width beyond its point.
inline Instance patch_instance(const RouteShapes& r, const Scene& sc, const RouteShapes::Patch& q) {
  const Point o{r.grid().region().xlo, r.grid().region().ylo};
  const float half = 0.5f * static_cast<float>(std::min(q.xhi - q.xlo, q.yhi - q.ylo));
  return {sc.fx(o.x + q.xlo) + half, sc.fy(o.y + q.ylo) + half, sc.fx(o.x + q.xhi) - half, sc.fy(o.y + q.yhi) - half, style::make_wire(metal_display_layer(q.layer), 2.0 * static_cast<double>(half), true)};
}
/// Calls f(shape index, layer, placed box) for each obstruction of a cell.
template <class F>
void each_obstruction(const MasterShapes& ms, const DesignSnapshot& s, Id cell, F&& f) {
  const Id id = s.cell_master_id(cell);
  if (id < 0 || static_cast<std::size_t>(id) >= ms.masters.size()) return;
  const MasterShapes::Master& m = ms.masters[static_cast<std::size_t>(id)];
  if (m.obs_end <= m.begin) return;
  const Cell& c = s.cell(cell);
  for (std::uint32_t k = m.begin; k < m.obs_end; ++k)
    f(k, ms.shapes[k].layer, MasterShapes::placed(ms.shapes[k].box, m, c.orient, c.loc));
}
}  // namespace

std::shared_ptr<Detail> build_detail(const Scene& sc, const DetailOptions& o) {
  const double t0 = now_ms();
  auto out = std::make_shared<Detail>();
  Detail& d = *out;
  d.version = sc.version;
  d.window = o.window;
  d.opts = o;
  const DesignSnapshot& s = *sc.snap;
  const Rect& w = o.window;
  const float wx0 = sc.fx(w.xlo), wy0 = sc.fy(w.ylo), wx1 = sc.fx(w.xhi), wy1 = sc.fy(w.yhi);

  // Pins of cells in the window.
  if (o.pins) {
    Rect grow{w.xlo - static_cast<Dbu>(sc.max_cell_w), w.ylo - static_cast<Dbu>(sc.max_cell_h),
              w.xhi + static_cast<Dbu>(sc.max_cell_w), w.yhi + static_cast<Dbu>(sc.max_cell_h)};
    int ix0, iy0, ix1, iy1;
    sc.tiles_for(grow, ix0, iy0, ix1, iy1);
    auto add_cell_pins = [&](Id id) {
      for (Id p : s.cell_pins(id)) {
        const Point q = s.pin_location(p);
        d.pins.push_back({sc.fx(q.x), sc.fy(q.y), 2.5f, 0.0f, style::make(LayerSet::kPins, style::kMarker)});
        d.pin_ids.push_back(p);
      }
    };
    for (int iy = iy0; iy <= iy1; ++iy) {
      const auto [b, e] = sc.tile_row_range(iy, ix0, ix1);
      for (std::uint32_t k = b; k < e; ++k) {
        const Instance& r = sc.cells[k];
        if (r.x1 < wx0 || r.x0 > wx1 || r.y1 < wy0 || r.y0 > wy1) continue;
        add_cell_pins(sc.cell_ids[k]);
      }
    }
    for (std::size_t m = 0; m < sc.macros.size(); ++m) {
      const Instance& r = sc.macros[m];
      if (r.x1 < wx0 || r.x0 > wx1 || r.y1 < wy0 || r.y0 > wy1) continue;
      add_cell_pins(sc.macro_ids[m]);
    }
  }

  // Vias of the layers that are on; of all if none is.
  const bool any_metal = (o.layer_mask >> LayerSet::kFirstMetal).any();
  const auto via_on = [&](std::size_t lower) {
    const auto dl = static_cast<std::size_t>(metal_display_layer(static_cast<int>(lower)));
    return !any_metal || o.layer_mask[dl] || (dl + 1 < o.layer_mask.size() && o.layer_mask[dl + 1]);
  };
  // The routes' wires and vias that meet the window.
  if (o.routes && (o.wires || o.vias)) {
    const RouteShapes& R = *o.routes;
    const Point org{R.grid().region().xlo, R.grid().region().ylo};
    const std::size_t nn = std::min(R.num_nets(), s.num_nets());
    constexpr std::size_t kBlocks = 64;
    const std::size_t bs = (nn + kBlocks - 1) / kBlocks;
    struct Part {
      std::vector<Instance> wires;
      std::vector<Id> nets;
      std::vector<std::pair<Instance, Id>> vias;
      std::size_t num_vias = 0;
      std::size_t hit = 0;
    };
    std::vector<Part> parts(kBlocks);
    par::parallel_for_each(0, kBlocks, [&](std::size_t b) {
      Part& p = parts[b];
      const std::size_t e = std::min(nn, (b + 1) * bs);
      for (std::size_t i = b * bs; i < e; ++i) {
        const Id net = static_cast<Id>(i);
        const auto ws = R.wires(net);
        const auto vs = R.vias(net);
        if ((ws.empty() && vs.empty()) || s.net(net).removed) continue;
        const Id rule = s.net(net).rule;
        if (o.only_ndr && rule == kInvalidId) continue;
        const std::size_t before = p.wires.size() + p.vias.size();
        if (o.wires) {
          const auto put = [&](int layer, auto&& instance) {
            if (!o.layer_mask[static_cast<std::size_t>(metal_display_layer(layer))]) return;
            const Instance q = instance();
            if (q.x1 < wx0 || q.x0 > wx1 || q.y1 < wy0 || q.y0 > wy1) return;
            p.wires.push_back(q);
            p.nets.push_back(net);
          };
          for (auto it = ws.begin(); it != ws.end(); ++it) put((*it).layer, [&] { return wire_instance(R, sc, it, rule); });
          for (const RouteShapes::Patch& q : R.patches(net)) put(q.layer, [&] { return patch_instance(R, sc, q); });
        }
        if (o.vias)
          for (const RouteShapes::Via& v : vs) {
            const Point at{org.x + v.x, org.y + v.y};
            const float x = sc.fx(at.x), y = sc.fy(at.y);
            if (x < wx0 || x > wx1 || y < wy0 || y > wy1) continue;
            bool dot = false;
            for (std::size_t l = v.lo; l < v.hi; ++l) {
              if (!via_on(l)) continue;
              ++p.num_vias;
              const std::int32_t type = o.via_types && o.via_shapes[l] ? R.via_type(v, l) : -1;
              if (type < 0 || static_cast<std::size_t>(type) >= o.via_types->size() || (*o.via_types)[type].cuts.empty()) {
                dot = true;
                continue;
              }
              const ViaType& t = (*o.via_types)[type];
              const auto put = [&](const Rect& b, std::uint32_t st) {
                p.vias.push_back({{sc.fx(at.x + b.xlo), sc.fy(at.y + b.ylo), sc.fx(at.x + b.xhi), sc.fy(at.y + b.yhi), st}, net});
              };
              for (const ViaType::Pad& q : t.pads) put(q.box, style::make(metal_display_layer(q.layer)));
              for (const Rect& c : t.cuts) put(c, style::make(LayerSet::kVias));
              if (v.type() >= 0) break;  // the whole via
            }
            if (dot) p.vias.push_back({{x, y, 2.0f, 0.0f, style::make(LayerSet::kVias, style::kMarker)}, net});
          }
        p.hit += p.wires.size() + p.vias.size() > before;
      }
    });
    std::size_t tw = 0, tv = 0;
    for (const Part& p : parts) {
      tw += p.wires.size();
      tv += p.vias.size();
      d.num_vias += p.num_vias;
      d.nets += p.hit;
    }
    d.truncated = tw > o.max_segments || tv > o.max_segments;
    d.wires.reserve(std::min(tw, o.max_segments));
    d.wire_nets.reserve(std::min(tw, o.max_segments));
    // The metal by layer, cuts and dots on top of it all.
    constexpr std::size_t kLast = LayerSet::kMaxLayers;
    const auto place = [](const Instance& i) { const int l = style::layer_of(i.style); return l == LayerSet::kVias ? kLast : static_cast<std::size_t>(l); };
    std::array<std::size_t, kLast + 1> at{};
    for (const Part& p : parts)
      for (const auto& v : p.vias) ++at[place(v.first)];
    for (std::size_t sum = 0; std::size_t& a : at) sum += std::exchange(a, sum);
    d.vias.resize(std::min(tv, o.max_segments));
    d.via_nets.resize(d.vias.size());
    for (const Part& p : parts) {
      const auto nw = static_cast<std::ptrdiff_t>(std::min(o.max_segments - d.wires.size(), p.wires.size()));
      d.wires.insert(d.wires.end(), p.wires.begin(), p.wires.begin() + nw);
      d.wire_nets.insert(d.wire_nets.end(), p.nets.begin(), p.nets.begin() + nw);
      for (const auto& [v, net] : p.vias)
        if (const std::size_t k = at[place(v)]++; k < d.vias.size()) d.vias[k] = v, d.via_nets[k] = net;
    }
  }
  // Power/ground rectangles that meet the window: a count per block and
  // layer, then each block writes its own part, by layer.
  if (o.pg && (o.via_types || o.pg->vias.empty())) {
    constexpr int L = LayerSet::kMaxLayers;
    const PgNetwork& P = *o.pg;
    const std::size_t nw = P.wires.size(), n = nw + P.vias.size();
    constexpr std::size_t kBlock = std::size_t{1} << 14;
    const std::size_t nb = (n + kBlock - 1) / kBlock;
    const auto each = [&](std::size_t b, auto&& f) {
      const auto rect = [&](std::int32_t layer, const Rect& r) {
        const int dl = metal_display_layer(layer);
        if (dl >= L || !o.layer_mask[static_cast<std::size_t>(dl)] || !r.overlaps(w)) return;
        f(dl, r);
      };
      for (std::size_t i = b * kBlock, e = std::min(n, i + kBlock); i < e; ++i) {
        if (i < nw) {
          rect(P.wires[i].layer, P.wires[i].box);
          continue;
        }
        const auto& v = P.vias[i - nw];
        for (const ViaType::Pad& p : (*o.via_types)[v.type].pads)
          rect(p.layer, {v.at.x + p.box.xlo, v.at.y + p.box.ylo, v.at.x + p.box.xhi, v.at.y + p.box.yhi});
      }
    };
    std::vector<std::array<std::size_t, L>> pos(nb);
    par::parallel_for_each(0, nb, [&](std::size_t b) {
      pos[b].fill(0);
      each(b, [&](int l, const Rect&) { ++pos[b][static_cast<std::size_t>(l)]; });
    });
    std::size_t total = 0;
    d.pg_begin.assign(L + 1, 0);
    for (std::size_t l = 0; l < L; ++l) {
      for (auto& p : pos) total += std::exchange(p[l], total);
      d.pg_begin[l + 1] = static_cast<std::uint32_t>(std::min(total, o.max_segments));
    }
    d.truncated = d.truncated || total > o.max_segments;
    d.pg.resize(std::min(total, o.max_segments));
    par::parallel_for_each(0, nb, [&](std::size_t b) {
      each(b, [&](int l, const Rect& r) {
        const std::size_t k = pos[b][static_cast<std::size_t>(l)]++;
        if (k < d.pg.size()) d.pg[k] = {sc.fx(r.xlo), sc.fy(r.ylo), sc.fx(r.xhi), sc.fy(r.yhi), style::make(l, style::kPgMetal)};
      });
    });
  }
  // The cuts of power/ground vias, where they are large enough to see.
  if (o.vias && o.pg && o.via_types && o.via_shapes.any()) {
    const auto& pv = o.pg->vias;
    constexpr std::size_t kBlock = std::size_t{1} << 14;
    std::vector<std::vector<Instance>> parts((pv.size() + kBlock - 1) / kBlock);
    par::parallel_for_each(0, parts.size(), [&](std::size_t b) {
      for (std::size_t i = b * kBlock, e = std::min(pv.size(), i + kBlock); i < e; ++i) {
        const ViaType& t = (*o.via_types)[pv[i].type];
        const Point at = pv[i].at;
        const auto moved = [&](const Rect& r) { return Rect{at.x + r.xlo, at.y + r.ylo, at.x + r.xhi, at.y + r.yhi}; };
        const std::int32_t lo = t.lower();
        if (lo < 0 || !o.via_shapes[static_cast<std::size_t>(lo)] || !via_on(static_cast<std::size_t>(lo))) continue;
        if (std::ranges::none_of(t.pads, [&](const ViaType::Pad& p) { return moved(p.box).overlaps(w); })) continue;
        for (const Rect& c : t.cuts)
          if (const Rect r = moved(c); r.overlaps(w)) parts[b].push_back({sc.fx(r.xlo), sc.fy(r.ylo), sc.fx(r.xhi), sc.fy(r.yhi), style::make(LayerSet::kVias)});
      }
    });
    for (const auto& p : parts) {
      const std::size_t n = std::min(p.size(), o.max_segments - std::min(o.max_segments, d.vias.size()));
      d.truncated = d.truncated || n < p.size();
      d.vias.insert(d.vias.end(), p.begin(), p.begin() + static_cast<std::ptrdiff_t>(n));
    }
    d.via_nets.resize(d.vias.size(), kInvalidId);
  }
  // Obstructions that meet the window: one task per block of macros or tile
  // row of std cells, then sorted by layer.
  if (o.obs) {
    constexpr std::size_t L = LayerSet::kMaxLayers, kMacros = 64;
    const std::size_t nm = (sc.macros.size() + kMacros - 1) / kMacros;
    int ix0 = 0, iy0 = 0, ix1 = 0, iy1 = -1;
    if (o.cell_obs)
      sc.tiles_for({w.xlo - static_cast<Dbu>(sc.max_cell_w), w.ylo - static_cast<Dbu>(sc.max_cell_h),
                    w.xhi + static_cast<Dbu>(sc.max_cell_w), w.yhi + static_cast<Dbu>(sc.max_cell_h)},
                   ix0, iy0, ix1, iy1);
    std::vector<std::vector<Instance>> parts(nm + static_cast<std::size_t>(iy1 - iy0 + 1));
    par::parallel_for_each(0, parts.size(), [&](std::size_t t) {
      const auto add = [&](Id cell) {
        each_obstruction(*o.obs, s, cell, [&](std::uint32_t, std::int32_t layer, const Rect& r) {
          const int dl = metal_display_layer(layer);
          if (!o.layer_mask[static_cast<std::size_t>(dl)] || !r.overlaps(w)) return;
          parts[t].push_back({sc.fx(r.xlo), sc.fy(r.ylo), sc.fx(r.xhi), sc.fy(r.yhi), style::make(dl, style::kObsMetal)});
        });
      };
      if (t < nm) {
        for (std::size_t m = t * kMacros; m < std::min(sc.macros.size(), (t + 1) * kMacros); ++m) add(sc.macro_ids[m]);
      } else {
        const auto [b, e] = sc.tile_row_range(iy0 + static_cast<int>(t - nm), ix0, ix1);
        for (std::uint32_t k = b; k < e; ++k) add(sc.cell_ids[k]);
      }
    });
    std::array<std::size_t, L> pos{};
    for (const auto& p : parts)
      for (const Instance& i : p) ++pos[static_cast<std::size_t>(style::layer_of(i.style))];
    std::size_t total = 0;
    d.obs_begin.assign(L + 1, 0);
    for (std::size_t l = 0; l < L; ++l) {
      total += std::exchange(pos[l], total);
      d.obs_begin[l + 1] = static_cast<std::uint32_t>(std::min(total, o.max_segments));
    }
    d.truncated = d.truncated || total > o.max_segments;
    d.obs.resize(std::min(total, o.max_segments));
    for (auto& p : parts) {
      for (const Instance& i : p)
        if (const std::size_t k = pos[static_cast<std::size_t>(style::layer_of(i.style))]++; k < d.obs.size()) d.obs[k] = i;
      p = {};
    }
  }
  // Stable counting sort of the wires by layer, so lower metals draw first.
  {
    constexpr int L = LayerSet::kMaxLayers;
    d.layer_begin.assign(L + 1, 0);
    for (const Instance& w : d.wires) ++d.layer_begin[static_cast<std::size_t>(style::layer_of(w.style)) + 1];
    for (int l = 0; l < L; ++l) d.layer_begin[l + 1] += d.layer_begin[l];
    std::vector<std::uint32_t> pos(d.layer_begin.begin(), d.layer_begin.end() - 1);
    std::vector<Instance> w2(d.wires.size());
    std::vector<Id> n2(d.wires.size());
    for (std::size_t i = 0; i < d.wires.size(); ++i) {
      const std::uint32_t k = pos[static_cast<std::size_t>(style::layer_of(d.wires[i].style))]++;
      w2[k] = d.wires[i];
      d.ndr_wires += style::is_ndr(d.wires[i].style);
      n2[k] = d.wire_nets[i];
    }
    d.wires = std::move(w2);
    d.wire_nets = std::move(n2);
  }
  d.build_ms = now_ms() - t0;
  return out;
}

void net_wires(const RouteShapes& R, Id net, const Scene& sc, std::vector<Instance>& wires) {
  const Id rule = net_rule(*sc.snap, net);
  const auto ws = R.wires(net);
  for (auto it = ws.begin(); it != ws.end(); ++it) wires.push_back(wire_instance(R, sc, it, rule));
  for (const RouteShapes::Patch& q : R.patches(net)) wires.push_back(patch_instance(R, sc, q));
}

int wire_index(const RouteShapes& R, Id net, const Scene& sc, const Instance& w) {
  if (net < 0 || static_cast<std::size_t>(net) >= sc.snap->num_nets()) return -1;
  const Id rule = net_rule(*sc.snap, net);
  int k = 0;
  const auto ws = R.wires(net);
  for (auto q = ws.begin(); q != ws.end(); ++q) {
    const Instance i = wire_instance(R, sc, q, rule);
    if (i.x0 == w.x0 && i.y0 == w.y0 && i.x1 == w.x1 && i.y1 == w.y1 && i.style == w.style) return k;
    ++k;
  }
  return -1;
}

Id net_source(const DesignSnapshot& s, Id net) {
  const auto pins = s.net_pins(net);
  Id inout = kInvalidId;
  for (Id p : pins) {
    const Pin& q = s.pin(p);
    if (q.dir == PinDir::Output) return p;
    if (q.dir == PinDir::Inout && inout == kInvalidId) inout = p;
  }
  return inout != kInvalidId || pins.empty() ? inout : pins[0];
}

std::size_t net_guides(const RouteShapes* R, Id net, const Scene& sc, std::vector<Instance>& lines, std::size_t max_lines) {
  const DesignSnapshot& s = *sc.snap;
  if (net < 0 || static_cast<std::size_t>(net) >= s.num_nets()) return 0;
  const auto pins = s.net_pins(net);
  const std::uint32_t st = style::make(LayerSet::kPins);
  auto line = [&](Point p, double x, double y) {
    lines.push_back({sc.fx(p.x), sc.fy(p.y), static_cast<float>(x), static_cast<float>(y), st});
  };
  const auto ws = R ? R->wires(net) : WireRange{};
  if (ws.empty()) {
    if (pins.size() < 2 || (R && !R->vias(net).empty())) return 0;
    const Id from = net_source(s, net);
    const Point a = s.pin_location(from);
    std::size_t n = 0;
    for (Id p : pins) {
      if (p == from) continue;
      if (n == max_lines) break;
      const Point b = s.pin_location(p);
      line(a, sc.fx(b.x), sc.fy(b.y));
      ++n;
    }
    return pins.size() - 1 - n;
  }
  // The route has a via or a wire on every pin, unless its cell moved since:
  // then a line to the nearest wire. Not for huge nets, where the search is
  // too slow.
  const auto vs = R->vias(net);
  if (pins.size() * (ws.size() + vs.size()) > 40000000) return 0;
  const Point o{R->grid().region().xlo, R->grid().region().ylo};
  for (Id p : pins) {
    const Point q = s.pin_location(p) - o;
    const auto boxes = s.pin_boxes(p);
    const auto joined = [&](int lo, int hi, Dbu x0, Dbu y0, Dbu x1, Dbu y1) {
      return std::any_of(boxes.begin(), boxes.end(), [&](const PinShapes::Box& b) {
        return b.layer >= lo && b.layer <= hi && x0 <= q.x + b.xhi && x1 >= q.x + b.xlo && y0 <= q.y + b.yhi && y1 >= q.y + b.ylo;
      });
    };
    if (std::any_of(vs.begin(), vs.end(), [&](const RouteShapes::Via& v) {
          return (v.x == q.x && v.y == q.y) || joined(v.lo, v.hi, v.x, v.y, v.x, v.y);
        }) ||
        std::any_of(ws.begin(), ws.end(), [&](const RouteShapes::Wire& w) {
          // Without shapes: a point on the lowest layer.
          if (boxes.empty()) return w.layer == 0 && w.x <= q.x && q.x <= w.x1() && w.y <= q.y && q.y <= w.y1();
          return joined(w.layer, w.layer, w.x, w.y, w.x1(), w.y1());
        }))
      continue;
    Point to;
    Dbu best = std::numeric_limits<Dbu>::max();
    for (const RouteShapes::Wire& w : ws) {
      const Point c{std::clamp<Dbu>(q.x, w.x, w.x1()), std::clamp<Dbu>(q.y, w.y, w.y1())};
      const Dbu dist = std::abs(c.x - q.x) + std::abs(c.y - q.y);
      if (dist < best) best = dist, to = c;
    }
    line(q + o, sc.fx(o.x + to.x), sc.fy(o.y + to.y));
  }
  return 0;
}

// --- Picking ------------------------------------------------------------------

namespace {
double seg_dist2(double px, double py, const Instance& s) {
  const double dx = s.x1 - s.x0, dy = s.y1 - s.y0;
  const double l2 = dx * dx + dy * dy;
  double t = l2 > 0 ? ((px - s.x0) * dx + (py - s.y0) * dy) / l2 : 0.0;
  t = std::clamp(t, 0.0, 1.0);
  const double ex = s.x0 + t * dx - px, ey = s.y0 + t * dy - py;
  return ex * ex + ey * ey;
}
}  // namespace

std::optional<MetalShape> metal_shape(const TechInfo& t, const DesignSnapshot& s, PickResult::Kind kind, Id id,
                                      std::int32_t part) {
  std::optional<MetalShape> out;
  if (id < 0) return out;
  const auto i = static_cast<std::size_t>(id);
  if (kind == PickResult::Kind::Pg && t.pg) {
    const PgNetwork& P = *t.pg;
    if (i < P.wires.size()) {
      out = {P.wires[i].box, P.wires[i].layer};
    } else if (i - P.wires.size() < P.vias.size()) {
      const auto& v = P.vias[i - P.wires.size()];
      const auto& pads = (*t.via_types)[v.type].pads;
      if (part < 0 || static_cast<std::size_t>(part) >= pads.size()) return out;
      const auto& q = pads[static_cast<std::size_t>(part)];
      out = {{v.at.x + q.box.xlo, v.at.y + q.box.ylo, v.at.x + q.box.xhi, v.at.y + q.box.yhi}, q.layer};
    }
  } else if (kind == PickResult::Kind::Obs && t.obs && i < s.num_cells() && !s.cell(id).removed) {
    each_obstruction(*t.obs, s, id, [&](std::uint32_t k, std::int32_t layer, const Rect& r) {
      if (static_cast<std::int32_t>(k) == part) out = {r, layer};
    });
  }
  return out;
}

namespace {
/// Power/ground metal or an obstruction at p. Reads the shapes themselves
/// (a click or a resting mouse, not every frame), so Detail need not keep
/// where each rectangle comes from.
PickResult pick_metal(const PickContext& ctx, Point p, double tol) {
  PickResult r;
  if (!ctx.detail || !ctx.tech) return r;
  const Scene& sc = *ctx.scene;
  const LayerSet& L = *ctx.layers;
  int top = -1;
  double area = 0;
  // The top layer wins, then the smaller shape. Thin shapes: accept clicks
  // within the tolerance.
  const auto test = [&](int layer, const Rect& b, PickResult hit) {
    const int dl = metal_display_layer(layer);
    const double w = static_cast<double>(b.width()), h = static_cast<double>(b.height());
    if (layer < top || (layer == top && w * h >= area) || dl >= L.size() || !L.pickable(dl)) return;
    const double sx = std::max(0.0, tol - w) * 0.5, sy = std::max(0.0, tol - h) * 0.5;
    const double x = static_cast<double>(p.x), y = static_cast<double>(p.y);
    if (x < static_cast<double>(b.xlo) - sx || x > static_cast<double>(b.xhi) + sx || y < static_cast<double>(b.ylo) - sy ||
        y > static_cast<double>(b.yhi) + sy)
      return;
    top = layer;
    area = w * h;
    r = hit;
  };
  if (ctx.detail->opts.pg && ctx.tech->pg && L.pickable(LayerSet::kPg)) {
    const PgNetwork& P = *ctx.tech->pg;
    const std::size_t nw = P.wires.size();
    for (std::size_t i = 0; i < nw; ++i)
      test(P.wires[i].layer, P.wires[i].box, {PickResult::Kind::Pg, static_cast<Id>(i), -1, -1});
    for (std::size_t i = 0; i < P.vias.size(); ++i) {
      const auto& v = P.vias[i];
      const auto& pads = (*ctx.tech->via_types)[v.type].pads;
      for (std::size_t k = 0; k < pads.size(); ++k) {
        const Rect& b = pads[k].box;
        test(pads[k].layer, {v.at.x + b.xlo, v.at.y + b.ylo, v.at.x + b.xhi, v.at.y + b.yhi},
             {PickResult::Kind::Pg, static_cast<Id>(nw + i), -1, static_cast<std::int32_t>(k)});
      }
    }
    if (r.kind != PickResult::Kind::None) return r;
  }
  if (ctx.detail->opts.obs && ctx.tech->obs && L.pickable(LayerSet::kObs)) {
    const auto cell = [&](Id c) {
      each_obstruction(*ctx.tech->obs, *sc.snap, c, [&](std::uint32_t k, std::int32_t layer, const Rect& b) {
        test(layer, b, {PickResult::Kind::Obs, c, -1, static_cast<std::int32_t>(k)});
      });
    };
    for (Id m : sc.macro_ids) cell(m);
    if (ctx.detail->opts.cell_obs) {
      const Dbu mx = static_cast<Dbu>(sc.max_cell_w), my = static_cast<Dbu>(sc.max_cell_h);
      int ix0, iy0, ix1, iy1;
      sc.tiles_for({p.x - mx, p.y - my, p.x + mx, p.y + my}, ix0, iy0, ix1, iy1);
      for (int iy = iy0; iy <= iy1; ++iy) {
        const auto [b, e] = sc.tile_row_range(iy, ix0, ix1);
        for (std::uint32_t k = b; k < e; ++k) cell(sc.cell_ids[k]);
      }
    }
  }
  return r;
}
}  // namespace

PickResult pick(const PickContext& ctx, Point p) {
  PickResult r;
  if (!ctx.scene || !ctx.layers) return r;
  const Scene& sc = *ctx.scene;
  const LayerSet& L = *ctx.layers;
  const double px = static_cast<double>(p.x - sc.origin.x), py = static_cast<double>(p.y - sc.origin.y);
  const double tol = ctx.tolerance_px * ctx.world_per_px;
  const double tol2 = tol * tol;

  // Pins (markers, a few pixels big).
  double best = tol2;
  if (ctx.detail && L.pickable(LayerSet::kPins)) {
    const auto& v = ctx.detail->pins;
    for (std::size_t i = 0; i < v.size(); ++i) {
      const double dx = v[i].x0 - px, dy = v[i].y0 - py, d2 = dx * dx + dy * dy;
      if (d2 <= best) {
        best = d2;
        r = {PickResult::Kind::Pin, ctx.detail->pin_ids[i]};
      }
    }
  }
  if (L.pickable(LayerSet::kIoPins)) {
    for (std::size_t i = 0; i < sc.io_pins.size(); ++i) {
      const double dx = sc.io_pins[i].x0 - px, dy = sc.io_pins[i].y0 - py, d2 = dx * dx + dy * dy;
      if (d2 <= best) {
        best = d2;
        r = {PickResult::Kind::Pin, sc.io_pin_ids[i]};
      }
    }
  }
  if (r.kind != PickResult::Kind::None) return r;

  // Wires.
  if (ctx.detail) {
    const auto& v = ctx.detail->wires;
    best = tol2;
    // Prefer the top-most metal on ties (it is drawn last).
    for (std::size_t i = 0; i < v.size(); ++i) {
      const int layer = style::layer_of(v[i].style);
      if (!L.wires_on() || layer >= L.size() || !L.pickable(layer)) continue;
      const double reach = tol + 0.5 * style::width_of(v[i].style);
      if (px < v[i].x0 - reach || px > v[i].x1 + reach || py < v[i].y0 - reach || py > v[i].y1 + reach) continue;
      // Distance to the drawn wire, not to its center line.
      const double d1 = std::max(0.0, std::sqrt(seg_dist2(px, py, v[i])) - 0.5 * style::width_of(v[i].style));
      const double d2 = d1 * d1;
      if (d2 <= best) {
        best = d2;
        r = {PickResult::Kind::Net, ctx.detail->wire_nets[i], static_cast<std::int32_t>(i)};
      }
    }
    if (r.kind != PickResult::Kind::None) return r;
  }

  // Vias: the one on top.
  if (ctx.detail && L.pickable(LayerSet::kVias)) {
    const auto& v = ctx.detail->vias;
    for (std::size_t i = v.size(); i-- > 0;) {
      if (ctx.detail->via_nets[i] == kInvalidId) continue;
      const bool dot = (v[i].style & style::kMarker) != 0;
      const double x0 = v[i].x0, y0 = v[i].y0, x1 = dot ? x0 : v[i].x1, y1 = dot ? y0 : v[i].y1;
      const double grow = dot ? tol : std::max(0.0, tol - std::min(x1 - x0, y1 - y0)) * 0.5;
      if (px >= x0 - grow && px <= x1 + grow && py >= y0 - grow && py <= y1 + grow) return {PickResult::Kind::Net, ctx.detail->via_nets[i]};
    }
  }

  r = pick_metal(ctx, p, tol);
  if (r.kind != PickResult::Kind::None) return r;

  // Std cells.
  if (L.pickable(LayerSet::kStdCells) || L.pickable(LayerSet::kFixedCells)) {
    const Rect around{p.x - static_cast<Dbu>(sc.max_cell_w), p.y - static_cast<Dbu>(sc.max_cell_h),
                      p.x + static_cast<Dbu>(sc.max_cell_w), p.y + static_cast<Dbu>(sc.max_cell_h)};
    int ix0, iy0, ix1, iy1;
    sc.tiles_for(around, ix0, iy0, ix1, iy1);
    double best_area = std::numeric_limits<double>::max();
    for (int iy = iy0; iy <= iy1; ++iy) {
      const auto [b, e] = sc.tile_row_range(iy, ix0, ix1);
      for (std::uint32_t k = b; k < e; ++k) {
        const Instance& c = sc.cells[k];
        if (!L.pickable(style::layer_of(c.style))) continue;
        // Tiny cells: accept clicks within the pick tolerance.
        const double sx = std::max<double>(0.0, tol - (c.x1 - c.x0)) * 0.5;
        const double sy = std::max<double>(0.0, tol - (c.y1 - c.y0)) * 0.5;
        if (px < c.x0 - sx || px > c.x1 + sx || py < c.y0 - sy || py > c.y1 + sy) continue;
        const double a = static_cast<double>(c.x1 - c.x0) * (c.y1 - c.y0);
        if (a < best_area) {
          best_area = a;
          r = {PickResult::Kind::Cell, sc.cell_ids[k]};
        }
      }
    }
    if (r.kind != PickResult::Kind::None) return r;
  }

  // Macros (last drawn = on top).
  if (L.pickable(LayerSet::kMacros)) {
    for (std::size_t m = sc.macros.size(); m-- > 0;) {
      const Instance& c = sc.macros[m];
      if (px >= c.x0 && px <= c.x1 && py >= c.y0 && py <= c.y1) return {PickResult::Kind::Cell, sc.macro_ids[m]};
    }
  }
  return r;
}

}  // namespace hermes::gui
