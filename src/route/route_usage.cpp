#include "hermes/route/route_usage.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <cctype>
#include <cmath>
#include <stdexcept>
#include <cstdlib>

#include "hermes/db/geometry.hpp"
#include "hermes/log/log.hpp"
#include "hermes/par/parallel.hpp"
#include "hermes/route/pin_access.hpp"
#include "hermes/route/tracks.hpp"
#include "route/blocked_tracks.hpp"

namespace hermes {

namespace {
HERMES_LOG_CHANNEL(log_usage, "route.usage");

template <class T>
void atomic_add(T& slot, T v) {
  std::atomic_ref<T>(slot).fetch_add(v, std::memory_order_relaxed);
}

/// Not rounded: Bookshelf designs have rows of 12 units, so a pitch of 1.33.
double default_pitch(const Design& d) {
  if (d.row_height() > 0) return static_cast<double>(d.row_height()) / 9.0;
  return std::max(1.0, static_cast<double>(std::min(d.die().width(), d.die().height())) / 2000.0);
}

}  // namespace

double RouteUsage3D::total_wirelength() const {
  double s = 0.0;
  for (double w : wirelength) s += w;
  return s;
}

std::uint64_t RouteUsage3D::total_vias() const {
  std::uint64_t s = 0;
  for (auto v : via_count) s += v;
  return s;
}

int layer_index(const LayerStack& st, const std::string& name) {
  auto lower = [](std::string t) {
    for (char& c : t) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    return t;
  };
  const std::string q = lower(name);
  for (int l = 0; l < st.num_layers(); ++l)
    if (lower(st.layers[static_cast<std::size_t>(l)].name) == q) return l;
  const std::size_t d = q.find_last_not_of("0123456789");
  const std::string head = d == std::string::npos ? "" : q.substr(0, d + 1), number = q.substr(head.size());
  if (number.empty() || number.size() > 3) return -1;
  if (head == "m" || head == "metal")
    for (int l = 0; l < st.num_layers(); ++l) {
      const std::string n = lower(st.layers[static_cast<std::size_t>(l)].name);
      if (n == "m" + number || n == "metal" + number || n == "met" + number) return l;
    }
  const int at = std::stoi(number);
  return head.empty() && at >= 1 && at <= st.num_layers() ? at - 1 : -1;
}

/// Sets which layers wires may use (LayerInfo::routable).
static void set_routing_range(LayerStack& st, const RouteUsageOptions& o) {
  const int n = st.num_layers();
  const auto named = [&](const std::string& name, const char* option) {
    if (name.empty()) return -1;
    const int l = layer_index(st, name);
    if (l >= 0) return l;
    std::string all;
    for (const LayerInfo& i : st.layers) all += (all.empty() ? "" : ", ") + i.name;
    throw std::runtime_error(std::string(option) + ": no layer '" + name + "' in this design (" + all + ")");
  };
  const int bottom = named(o.bottom_routing_layer, "gr.user.bottom_routing_layer"), top = named(o.top_routing_layer, "gr.user.top_routing_layer");
  // A layer asked for by name is used, reserved or not.
  const auto usable = [&](int l) {
    const LayerInfo& i = st.layers[static_cast<std::size_t>(l)];
    return i.routable && (!i.reserved || l == bottom || l == top);
  };
  int hi = top;
  if (hi < 0)
    for (hi = n - 1; hi > 0 && !usable(hi);) --hi;
  int lo = bottom;
  if (lo < 0) {
    std::vector<int> wiring;
    for (int l = 0; l <= hi; ++l)
      if (st.source == "route file" || usable(l)) wiring.push_back(l);
    // The file's capacities say which of its layers are for pins only.
    lo = wiring.empty() ? 0 : wiring[st.source != "route file" && wiring.size() >= 3 ? 1 : 0];
  }
  if (lo > hi)
    throw std::runtime_error("the bottom routing layer " + st.layers[static_cast<std::size_t>(lo)].name + " is above the top routing layer " +
                             st.layers[static_cast<std::size_t>(hi)].name + " (gr.user.bottom_routing_layer, gr.user.top_routing_layer)");
  for (int l = 0; l < n; ++l) st.layers[static_cast<std::size_t>(l)].routable = l >= lo && l <= hi && usable(l);
}

static LayerStack base_layer_stack(const Design& d, bool use_route_grid) {
  LayerStack st;
  const double p0 = default_pitch(d);
  if (!d.routing_layers().empty()) {
    st.source = "lef";
    const auto layers = d.routing_layers();
    const int n = static_cast<int>(layers.size());
    for (int i = 0; i < n; ++i) {
      const RoutingLayer& l = layers[static_cast<std::size_t>(i)];
      double pitch = static_cast<double>(l.pitch > 0 ? l.pitch : l.width + l.spacing);
      if (pitch <= 0) pitch = p0;
      st.layers.push_back({l.name, l.dir, pitch, true, !l.reserved.empty(), l.width});
      st.layers.back().right_way_only = l.right_way_only;
    }
    return st;
  }
  const RouteGrid& rg = d.route_grid();
  if (use_route_grid && !rg.empty() && rg.num_layers > 0) {
    st.source = "route file";
    for (int l = 0; l < rg.num_layers; ++l) {
      const auto at = [&](const std::vector<double>& v) {
        return static_cast<std::size_t>(l) < v.size() ? v[static_cast<std::size_t>(l)] : 0.0;
      };
      const double h = at(rg.horizontal_capacity), v = at(rg.vertical_capacity);
      double pitch = std::round(at(rg.min_wire_width) + at(rg.min_wire_spacing));
      if (pitch <= 0) pitch = p0;
      st.layers.push_back({"M" + std::to_string(l + 1), h >= v ? LayerDir::Horizontal : LayerDir::Vertical,
                           pitch, h > 0.0 || v > 0.0, false, static_cast<Dbu>(std::llround(at(rg.min_wire_width)))});
    }
    return st;
  }
  // Default: a typical 6-metal stack for a 9-track library, the lowest one horizontal.
  st.source = "default (assumed)";
  const double mult[6] = {1, 1, 1, 2, 2, 4};
  for (int i = 0; i < 6; ++i) {
    st.layers.push_back({"M" + std::to_string(i + 1), i % 2 == 0 ? LayerDir::Horizontal : LayerDir::Vertical,
                         p0 * mult[i]});
  }
  return st;
}

LayerStack layer_stack_for(const Design& d, const RouteUsageOptions& o) {
  LayerStack st = base_layer_stack(d, o.use_route_grid);
  if (!st.layers.empty()) set_routing_range(st, o);
  for (LayerInfo& l : st.layers) {
    l.exact_width = l.width > 0 ? static_cast<double>(l.width) : l.pitch / 2.0;
    if (l.width <= 0) l.width = std::max<Dbu>(1, static_cast<Dbu>(l.pitch / 2.0));
  }
  for (const RouteRule& r : d.route_rules()) {
    auto& w = st.rule_width.emplace_back();
    for (std::size_t l = 0; l < st.layers.size(); ++l)
      w.push_back(l < r.width.size() && r.width[l] > 0 ? r.width[l] : st.layers[l].width);
  }
  return st;
}

BinGrid route_gcell_grid(const Design& d, const RouteUsageOptions& o) {
  const RouteGrid& rg = d.route_grid();
  if (!rg.empty() && o.use_route_grid) {
    const Rect r{rg.origin.x, rg.origin.y, rg.origin.x + rg.nx * rg.tile_w, rg.origin.y + rg.ny * rg.tile_h};
    return BinGrid(r, rg.nx, rg.ny);
  }
  return BinGrid(d.die(), std::max(1, o.grid_x), std::max(1, o.grid_y));
}

namespace {

/// A GCell edge (from GCell (ix, iy) to the next one along the layer) on the
/// way of a wire to a pin.
struct PinWay {
  int layer, ix, iy;
};

/// The ways out of cells that block whole GCells. The obstructions of a macro
/// leave its pins open: a wire reaches a pin from the nearest side, although
/// the tracks there are blocked from GCell center to GCell center. Without
/// this, a macro that blocks all layers could not be connected. The wire is on
/// the pin's own layer if that runs towards the side, else on the next layer
/// that does, above if there is one. A pin without shapes is on the lowest.
std::vector<PinWay> pin_ways(const Design& d, const MasterShapes& ms, const LayerStack& stack, const BinGrid& g) {
  const PinShapes* pin_shapes = d.pin_shapes().get();
  const auto runs = [&](int l, bool h) {
    const LayerInfo& li = stack.layers[static_cast<std::size_t>(l)];
    return li.routable && (li.dir == LayerDir::Horizontal) == h;
  };
  const auto way_layer = [&](const Pin& pin, bool h) {
    int own = -1, top = 0;
    if (pin_shapes)
      for (const PinShapes::Box& b : pin_shapes->of(pin.shape)) {
        if (b.layer < 0 || b.layer >= stack.num_layers()) continue;
        top = std::max(top, static_cast<int>(b.layer));
        if (runs(b.layer, h)) own = std::max(own, static_cast<int>(b.layer));
      }
    if (own >= 0) return own;
    for (int l = top; l < stack.num_layers(); ++l)
      if (runs(l, h)) return l;
    for (int l = top - 1; l >= 0; --l)
      if (runs(l, h)) return l;
    return -1;
  };
  std::vector<PinWay> out;
  const auto master = d.cell_master_ids();
  for (std::size_t p = 0; p < d.num_pins(); ++p) {
    const Pin& pin = d.pins()[p];
    if (pin.cell < 0 || pin.net < 0 || static_cast<std::size_t>(pin.cell) >= master.size()) continue;
    const Id m = master[static_cast<std::size_t>(pin.cell)];
    if (m < 0 || static_cast<std::size_t>(m) >= ms.masters.size() || !ms.masters[static_cast<std::size_t>(m)].has_obs) continue;
    const Cell& c = d.cell(pin.cell);
    if (c.removed) continue;
    const Rect b = c.bbox();
    const Point at = pin_location(d, static_cast<Id>(p));
    auto [x, y] = g.bin_of(at);
    if (!b.contains(g.bin_rect(x, y).center())) continue;  // also most standard cells
    const std::array<Dbu, 4> dist{at.x - b.xlo, b.xhi - at.x, at.y - b.ylo, b.yhi - at.y};
    const auto side = std::min_element(dist.begin(), dist.end()) - dist.begin();
    const bool h = side < 2, back = side % 2 == 0;
    const int layer = way_layer(pin, h);
    if (layer < 0) continue;
    int& q = h ? x : y;
    while (q + (back ? -1 : 1) >= 0 && q + (back ? -1 : 1) < (h ? g.nx() : g.ny())) {
      if (back) --q;
      out.push_back({layer, x, y});
      if (!back) ++q;
      if (!b.contains(g.bin_rect(x, y).center())) break;
    }
  }
  return out;
}

}  // namespace

std::vector<std::vector<float>> layer_capacity(const Design& d, const LayerStack& stack, const BinGrid& g,
                                               const RouteUsageOptions& o, std::vector<std::vector<float>>* edge,
                                               std::vector<std::vector<float>>* via_room) {
  const RouteGrid& rg = d.route_grid();
  const bool from_file = o.use_route_grid && !rg.empty() && stack.source == "route file";
  const int L = stack.num_layers();
  const int nx = g.nx(), ny = g.ny();
  const std::size_t ng = g.size();
  std::vector<std::vector<float>> capacity(static_cast<std::size_t>(L), std::vector<float>(ng, 0.0f));
  if (edge) edge->assign(static_cast<std::size_t>(L), std::vector<float>(ng, 0.0f));
  if (via_room) via_room->assign(static_cast<std::size_t>(L), std::vector<float>(ng, 0.0f));
  // Power/ground and cell shapes index the LEF's layers.
  const bool lef = stack.source == "lef";
  const PgNetwork* pg = lef ? d.pg().get() : nullptr;
  const MasterShapes* shapes = lef ? d.master_shapes().get() : nullptr;
  // Cells that block whole layers.
  std::vector<std::vector<Rect>> boxes(static_cast<std::size_t>(L));
  const auto block = [&](const Rect& bb, int layer) {
    if (layer >= 0 && layer < L) boxes[static_cast<std::size_t>(layer)].push_back(bb);
  };
  if (from_file && rg.num_blockages() > 0) {
    for (std::size_t i = 0; i < rg.num_blockages(); ++i) {
      const Id c = rg.blockage_cell[i];
      if (c == kInvalidId || static_cast<std::size_t>(c) >= d.num_cells() || d.cell(c).removed) continue;
      for (std::uint32_t k = rg.blockage_begin[i]; k < rg.blockage_begin[i + 1]; ++k)
        block(d.cell(c).bbox(), rg.blockage_layers[k] - 1);
    }
  } else {
    const int nb = std::clamp(o.macro_blocked_layers, 0, std::max(0, L - 2));
    const auto master = d.cell_master_ids();
    for (std::size_t i = 0; i < d.num_cells(); ++i) {
      const Cell& c = d.cells()[i];
      if (!c.is_macro || c.removed) continue;
      // The library says what the macro blocks.
      if (shapes && i < master.size() && master[i] >= 0 && static_cast<std::size_t>(master[i]) < shapes->masters.size() &&
          shapes->masters[static_cast<std::size_t>(master[i])].has_obs)
        continue;
      for (int l = 0; l < nb; ++l) block(c.bbox(), l);
    }
  }
  const auto reserve = [&](std::size_t l) {
    if (pg || o.pg_reserve.empty()) return 0.0;
    const double r = o.pg_reserve.size() == 1 ? o.pg_reserve[0] : l < o.pg_reserve.size() ? o.pg_reserve[l] : 0.0;
    return std::clamp(r, 0.0, 1.0);
  };
  if (pg && std::any_of(o.pg_reserve.begin(), o.pg_reserve.end(), [](double r) { return r > 0; }))
    HLOG_WARN(log_usage, "the PG reserve is ignored: this design has its own power/ground shapes");
  const std::vector<PinWay> ways = shapes ? pin_ways(d, *shapes, stack, g) : std::vector<PinWay>{};
  par::parallel_for_each(0, static_cast<std::size_t>(L), [&](std::size_t l) {
    const LayerInfo& li = stack.layers[l];
    if (!li.routable) return;
    const bool horiz = li.dir == LayerDir::Horizontal;
    double file_tracks = -1.0;
    if (from_file) {
      const auto& cap = horiz ? rg.horizontal_capacity : rg.vertical_capacity;
      file_tracks = l < cap.size() ? cap[l] / std::max(1.0, li.pitch) : 0.0;
    }
    const double keep = 1.0 - reserve(l);
    const auto tracks = [&](int ix, int iy) {
      const Rect br = g.bin_rect(ix, iy);
      return keep * (file_tracks >= 0.0 ? file_tracks : static_cast<double>(horiz ? br.height() : br.width()) / li.pitch);
    };
    const BlockedShare lost = blocked_tracks(d, li, static_cast<int>(l), lef, g, boxes[l], o.pg_mar_factor, via_room != nullptr, o.routing_blockages);
    for (int iy = 0; iy < ny; ++iy)
      for (int ix = 0; ix < nx; ++ix) {
        const std::size_t at = g.index(ix, iy);
        const double all = tracks(ix, iy);
        const auto left = [&](const std::vector<float>& share) {
          const double t = share.empty() ? all : all * (1.0 - static_cast<double>(share[at]));
          return t < 1e-3 ? 0.0f : static_cast<float>(t);
        };
        capacity[l][at] = left(lost.share);
        if (via_room) (*via_room)[l][at] = left(lost.metal);
        if (edge && (horiz ? ix + 1 < nx : iy + 1 < ny)) (*edge)[l][at] = left(lost.edge);
      }
    // One track for the wire to each pin inside a macro, half in each GCell.
    if (lost.edge.empty()) return;
    for (const PinWay& w : ways) {
      if (w.layer != static_cast<int>(l)) continue;
      const std::size_t at = g.index(w.ix, w.iy), to = horiz ? at + 1 : at + static_cast<std::size_t>(nx);
      const float all = static_cast<float>(tracks(w.ix, w.iy));
      if (edge) (*edge)[l][at] = std::min(all, (*edge)[l][at] + 1.0f);
      for (std::size_t c : {at, to}) capacity[l][c] = std::min(all, capacity[l][c] + 0.5f);
    }
  });
  HLOG_DEBUG(log_usage, "layer capacity: {}x{} GCells, {} layers ({})", nx, ny, L, stack.source);
  return capacity;
}

double stacked_via_demand(const Design& d, const LayerStack& stack, const BinGrid& g, int layer) {
  const LayerInfo& li = stack.layers[static_cast<std::size_t>(layer)];
  const double len = static_cast<double>(li.dir == LayerDir::Horizontal ? g.bin_width() : g.bin_height());
  if (!li.routable || len <= 0.0) return 0.0;
  // The metal a via needs on a layer without a wire: the shortest legal one.
  double metal = static_cast<double>(li.width), gap = std::max(0.0, li.pitch - static_cast<double>(li.width));
  if (stack.source == "lef") {
    const RoutingLayer& rl = d.routing_layers()[static_cast<std::size_t>(layer)];
    metal = std::max(metal, static_cast<double>(rl.min_wire_length(li.width)));
    if (rl.spacing > 0) gap = static_cast<double>(rl.spacing);
    if (rl.eol_spacing > 0) gap = static_cast<double>(rl.eol_spacing);
  }
  return std::min(1.0, (metal + gap) / len);
}

RouteUsage3D build_route_usage(const Design& d, const RouteUsageOptions& o) {
  RouteUsage3D u;
  u.stack = layer_stack_for(d, o);
  u.grid = route_gcell_grid(d, o);
  u.source = "estimate (star + L-shape) with greedy length-based layer assignment";
  const BinGrid& g = u.grid;
  const int nx = g.nx(), ny = g.ny();
  const std::size_t ng = g.size();
  const int L = u.stack.num_layers();
  const Rect& reg = g.region();

  // Layers by direction, bottom to top.
  std::vector<int> hl, vl;
  for (int l = 0; l < L; ++l) {
    const LayerInfo& li = u.stack.layers[static_cast<std::size_t>(l)];
    if (!li.routable) continue;
    (li.dir == LayerDir::Horizontal ? hl : vl).push_back(l);
  }
  if (hl.empty()) hl = vl;
  if (vl.empty()) vl = hl;

  u.capacity = layer_capacity(d, u.stack, g, o);

  // Demand: covered length (DBU) per layer and gcell, accumulated with
  // integer atomics so the result is independent of thread count and order.
  // Interior gcells of a run get a full GCell length through a difference
  // array (O(1) per run); only the two end gcells are added directly.
  std::vector<std::vector<std::int64_t>> cov(static_cast<std::size_t>(L)), diff(static_cast<std::size_t>(L));
  for (int l = 0; l < L; ++l) {
    if (!u.stack.layers[static_cast<std::size_t>(l)].routable) continue;
    cov[static_cast<std::size_t>(l)].assign(ng, 0);
    diff[static_cast<std::size_t>(l)].assign(
        u.stack.layers[static_cast<std::size_t>(l)].dir == LayerDir::Horizontal
            ? static_cast<std::size_t>(nx + 1) * ny
            : static_cast<std::size_t>(ny + 1) * nx,
        0);
  }
  // What a via takes of a layer it passes through, DBU of a track.
  std::vector<std::int64_t> through(static_cast<std::size_t>(L), 0);
  for (int l = 0; l < L && o.stacked_via_tracks; ++l)
    through[static_cast<std::size_t>(l)] = std::llround(stacked_via_demand(d, u.stack, g, l) *
        static_cast<double>(u.stack.layers[static_cast<std::size_t>(l)].dir == LayerDir::Horizontal ? g.bin_width() : g.bin_height()));
  const int ncut = std::max(0, L - 1);
  u.vias.assign(static_cast<std::size_t>(ncut), std::vector<std::uint32_t>(ng, 0));
  std::vector<std::int64_t> wl(static_cast<std::size_t>(L), 0);
  std::vector<std::uint64_t> vcount(static_cast<std::size_t>(ncut), 0);
  std::atomic<std::size_t> nseg{0};
  const Dbu bw = g.bin_width(), bh = g.bin_height();

  // The layers of the pins with shapes.
  const std::vector<std::uint8_t> shape_layer =
      u.stack.source == "lef" && !hl.empty() && d.pin_shapes() ? pin_layers(TrackMap(d, u.stack, hl, vl), d.pin_shapes().get()) : std::vector<std::uint8_t>{};

  auto tier = [](int n) {
    int t = 0;
    for (int m = n + 1; m >= 4; m /= 4) ++t;
    return t;
  };
  auto clampx = [&](Dbu x) { return std::clamp(x, reg.xlo, reg.xhi); };
  auto clampy = [&](Dbu y) { return std::clamp(y, reg.ylo, reg.yhi); };

  par::parallel_for(0, d.num_nets(), 1024, [&](std::size_t lo, std::size_t hi) {
    std::vector<std::int64_t> lwl(static_cast<std::size_t>(L), 0);
    std::vector<std::uint64_t> lvc(static_cast<std::size_t>(ncut), 0);
    std::size_t lseg = 0;
    auto add_vias = [&](int ix, int iy, int from, int to) {
      if (from > to) std::swap(from, to);
      for (int c = from; c < to; ++c) {
        atomic_add(u.vias[static_cast<std::size_t>(c)][g.index(ix, iy)], 1u);
        ++lvc[static_cast<std::size_t>(c)];
        if (c > from && through[static_cast<std::size_t>(c)] > 0) atomic_add(cov[static_cast<std::size_t>(c)][g.index(ix, iy)], through[static_cast<std::size_t>(c)]);
      }
    };
    auto h_run = [&](int layer, int iy, Dbu x0, Dbu x1) {
      if (x0 > x1) std::swap(x0, x1);
      const int ix0 = g.bin_of({x0, reg.ylo}).first, ix1 = g.bin_of({x1, reg.ylo}).first;
      auto& c = cov[static_cast<std::size_t>(layer)];
      const std::size_t row = static_cast<std::size_t>(iy) * nx;
      if (ix0 == ix1) {
        atomic_add(c[row + ix0], x1 - x0);
      } else {
        atomic_add(c[row + ix0], g.bin_rect(ix0, iy).xhi - x0);
        atomic_add(c[row + ix1], x1 - g.bin_rect(ix1, iy).xlo);
        if (ix1 > ix0 + 1) {
          auto& df = diff[static_cast<std::size_t>(layer)];
          const std::size_t base = static_cast<std::size_t>(iy) * (nx + 1);
          atomic_add(df[base + ix0 + 1], bw);
          atomic_add(df[base + ix1], -bw);
        }
      }
      lwl[static_cast<std::size_t>(layer)] += x1 - x0;
    };
    auto v_run = [&](int layer, int ix, Dbu y0, Dbu y1) {
      if (y0 > y1) std::swap(y0, y1);
      const int iy0 = g.bin_of({reg.xlo, y0}).second, iy1 = g.bin_of({reg.xlo, y1}).second;
      auto& c = cov[static_cast<std::size_t>(layer)];
      if (iy0 == iy1) {
        atomic_add(c[g.index(ix, iy0)], y1 - y0);
      } else {
        atomic_add(c[g.index(ix, iy0)], g.bin_rect(ix, iy0).yhi - y0);
        atomic_add(c[g.index(ix, iy1)], y1 - g.bin_rect(ix, iy1).ylo);
        if (iy1 > iy0 + 1) {
          auto& df = diff[static_cast<std::size_t>(layer)];
          const std::size_t base = static_cast<std::size_t>(ix) * (ny + 1);
          atomic_add(df[base + iy0 + 1], bh);
          atomic_add(df[base + iy1], -bh);
        }
      }
      lwl[static_cast<std::size_t>(layer)] += y1 - y0;
    };

    for (std::size_t n = lo; n < hi; ++n) {
      const Id net = static_cast<Id>(n);
      if (d.net(net).removed) continue;
      const auto pins = d.net_pins(net);
      if (pins.size() < 2 || hl.empty()) continue;
      Point a = pin_location(d, pins.front());
      a = {clampx(a.x), clampy(a.y)};
      const auto [ax, ay] = g.bin_of(a);
      const auto level = [&](Id p) {
        const std::int32_t q = d.pin(p).shape;
        return q >= 0 && static_cast<std::size_t>(q) < shape_layer.size() ? static_cast<int>(shape_layer[static_cast<std::size_t>(q)]) : 0;
      };
      int src_low = level(pins.front()), src_top = src_low;
      for (std::size_t k = 1; k < pins.size(); ++k) {
        Point b = pin_location(d, pins[k]);
        b = {clampx(b.x), clampy(b.y)};
        const auto [bx, by] = g.bin_of(b);
        int lh = -1, lv = -1;
        if (a.x != b.x) {
          lh = hl[static_cast<std::size_t>(std::min<int>(tier(std::abs(bx - ax)), static_cast<int>(hl.size()) - 1))];
          h_run(lh, ay, a.x, b.x);
        }
        if (a.y != b.y) {
          lv = vl[static_cast<std::size_t>(std::min<int>(tier(std::abs(by - ay)), static_cast<int>(vl.size()) - 1))];
          v_run(lv, bx, a.y, b.y);
        }
        if (lh < 0 && lv < 0) continue;
        ++lseg;
        src_low = std::min(src_low, lh >= 0 ? lh : lv);
        src_top = std::max(src_top, lh >= 0 ? lh : lv);
        add_vias(bx, by, level(pins[k]), lv >= 0 ? lv : lh);
        if (lh >= 0 && lv >= 0) add_vias(bx, ay, lh, lv);
      }
      add_vias(ax, ay, src_low, src_top);
    }
    for (int l = 0; l < L; ++l)
      if (lwl[static_cast<std::size_t>(l)]) atomic_add(wl[static_cast<std::size_t>(l)], lwl[static_cast<std::size_t>(l)]);
    for (int c = 0; c < ncut; ++c)
      if (lvc[static_cast<std::size_t>(c)]) atomic_add(vcount[static_cast<std::size_t>(c)], lvc[static_cast<std::size_t>(c)]);
    nseg.fetch_add(lseg, std::memory_order_relaxed);
  });

  // Integrate the difference arrays and convert covered length to tracks.
  u.demand.assign(static_cast<std::size_t>(L), std::vector<float>(ng, 0.0f));
  par::parallel_for_each(0, static_cast<std::size_t>(L), [&](std::size_t l) {
    if (cov[l].empty()) return;
    auto& c = cov[l];
    const auto& df = diff[l];
    const bool horiz = u.stack.layers[l].dir == LayerDir::Horizontal;
    if (horiz) {
      for (int iy = 0; iy < ny; ++iy) {
        std::int64_t run = 0;
        for (int ix = 0; ix < nx; ++ix) {
          run += df[static_cast<std::size_t>(iy) * (nx + 1) + ix];
          c[g.index(ix, iy)] += run;
        }
      }
    } else {
      for (int ix = 0; ix < nx; ++ix) {
        std::int64_t run = 0;
        for (int iy = 0; iy < ny; ++iy) {
          run += df[static_cast<std::size_t>(ix) * (ny + 1) + iy];
          c[g.index(ix, iy)] += run;
        }
      }
    }
    for (int iy = 0; iy < ny; ++iy)
      for (int ix = 0; ix < nx; ++ix) {
        const Rect br = g.bin_rect(ix, iy);
        const double len = static_cast<double>(horiz ? br.width() : br.height());
        u.demand[l][g.index(ix, iy)] = static_cast<float>(static_cast<double>(c[g.index(ix, iy)]) / len);
      }
    std::vector<std::int64_t>().swap(c);
  });
  u.wirelength.assign(wl.begin(), wl.end());
  u.via_count = std::move(vcount);
  u.num_segments = nseg.load();
  HLOG_DEBUG(log_usage, "3-D usage: {}x{} GCells, {} layers ({}), {} segments, wirelength {:.6g}, {} vias", nx, ny,
             L, u.stack.source, u.num_segments, u.total_wirelength(), u.total_vias());
  return u;
}

}  // namespace hermes
