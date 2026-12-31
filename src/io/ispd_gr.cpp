#include "hermes/io/ispd_gr.hpp"

#include <limits>
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <stdexcept>
#include <vector>

#include "hermes/log/log.hpp"
#include "hermes/par/parallel.hpp"

namespace hermes::io {

namespace {

HERMES_LOG_CHANNEL(lg_gr, "io.gr");

/// Token stream over the file that knows the line for error messages.
class GrTokens {
 public:
  explicit GrTokens(const InputFile& f) : f_(f), tk_(f.text()) {}

  std::string_view word() {
    last_ = tk_.next();
    if (last_.empty()) fail("the file ends too early");
    return last_;
  }
  void expect(std::string_view w) {
    if (word() != w) fail("expected '" + std::string(w) + "', found '" + std::string(last_) + "'");
  }
  double number() {
    double v = 0;
    if (!parse_double(word(), v)) fail("expected a number, found '" + std::string(last_) + "'");
    return v;
  }
  long long integer(long long lo, long long hi) {
    long long v = 0;
    if (!parse_int(word(), v)) fail("expected a whole number, found '" + std::string(last_) + "'");
    if (v < lo || v > hi) fail(std::string(last_) + " is not in " + std::to_string(lo) + " .. " + std::to_string(hi));
    return v;
  }
  bool done() { return tk_.done(); }
  [[noreturn]] void fail(const std::string& msg) const {
    const char* at = last_.empty() ? f_.data() + f_.size() : last_.data();
    throw ParseError(f_.path() + ":" + std::to_string(1 + std::count(f_.data(), at, '\n')) + ": " + msg);
  }

 private:
  const InputFile& f_;
  Tokens tk_;
  std::string_view last_;
};

}  // namespace

Design read_ispd_gr(const std::string& path, const Options& opts, GrReport* report) {
  constexpr long long kMaxCoord = 1LL << 40;
  GrReport local;
  GrReport& rep = report ? *report : local;
  rep = {};
  const long long max_pins = opts.get_int("gr.max_net_pins", 1000);
  const InputFile f(path);
  GrTokens t(f);
  Design d(std::filesystem::path(path).stem().string());

  RouteGrid g;
  t.expect("grid");
  g.nx = static_cast<std::int32_t>(t.integer(1, 65535));
  g.ny = static_cast<std::int32_t>(t.integer(1, 65535));
  g.num_layers = static_cast<std::int32_t>(t.integer(1, std::numeric_limits<std::int32_t>::max()));
  check_layer_count(g.num_layers);
  auto per_layer = [&](std::string_view a, std::string_view b, std::vector<double>& v) {
    t.expect(a);
    t.expect(b);
    for (int l = 0; l < g.num_layers; ++l) v.push_back(t.number());
  };
  per_layer("vertical", "capacity", g.vertical_capacity);
  per_layer("horizontal", "capacity", g.horizontal_capacity);
  per_layer("minimum", "width", g.min_wire_width);
  per_layer("minimum", "spacing", g.min_wire_spacing);
  per_layer("via", "spacing", g.via_spacing);
  for (int l = 0; l < g.num_layers; ++l) {
    const auto i = static_cast<std::size_t>(l);
    if (g.vertical_capacity[i] > 0 && g.horizontal_capacity[i] > 0) {
      ++rep.num_warnings;
      HLOG_WARN(lg_gr, "{}: layer {} has capacity in both directions; the router uses one", path, l + 1);
    }
  }
  g.origin.x = t.integer(-kMaxCoord, kMaxCoord);
  g.origin.y = t.integer(-kMaxCoord, kMaxCoord);
  g.tile_w = t.integer(1, kMaxCoord);
  g.tile_h = t.integer(1, kMaxCoord);
  d.set_die({g.origin.x, g.origin.y, g.origin.x + g.nx * g.tile_w, g.origin.y + g.ny * g.tile_h});

  t.expect("num");
  t.expect("net");
  const long long nets = t.integer(0, 1LL << 31);
  std::size_t wide = 0, high_pins = 0, outside = 0;
  const double min_w = *std::min_element(g.min_wire_width.begin(), g.min_wire_width.end());
  for (long long n = 0; n < nets; ++n) {
    const std::string_view name = t.word();
    Id net = kInvalidId;
    try {
      net = d.add_net(name);
    } catch (const std::invalid_argument& e) {
      t.fail(e.what());
    }
    t.integer(0, 1LL << 40);  // The file's own id.
    const long long pins = t.integer(0, 1LL << 31);
    wide += t.number() > min_w;
    const bool big = max_pins > 0 && pins > max_pins;
    rep.num_big_nets += big;
    for (long long k = 0; k < pins; ++k) {
      const Point p{t.integer(-kMaxCoord, kMaxCoord), t.integer(-kMaxCoord, kMaxCoord)};
      high_pins += t.integer(1, g.num_layers) != 1;
      outside += p.x < d.die().xlo || p.y < d.die().ylo || p.x >= d.die().xhi || p.y >= d.die().yhi;
      if (!big) d.connect(kInvalidId, net, "p", p, k == 0 ? PinDir::Output : PinDir::Input);
    }
    rep.num_pins += static_cast<std::size_t>(pins);
  }
  rep.num_nets = static_cast<std::size_t>(nets);

  if (!t.done()) {
    const long long adj = t.integer(0, 1LL << 40);
    for (long long k = 0; k < adj; ++k) {
      std::int32_t v[6];
      for (int i = 0; i < 6; ++i)
        v[i] = static_cast<std::int32_t>(i % 3 == 2 ? t.integer(1, g.num_layers) : t.integer(0, (i % 3 ? g.ny : g.nx) - 1));
      if (v[2] != v[5] || std::abs(v[0] - v[3]) + std::abs(v[1] - v[4]) != 1)
        t.fail("a capacity adjustment must join two neighboring tiles on one layer");
      g.adjust_edges.insert(g.adjust_edges.end(), v, v + 6);
      g.adjust_capacity.push_back(t.number());
    }
    rep.num_adjustments = static_cast<std::size_t>(adj);
    if (!t.done()) {
      t.word();
      t.fail("text after the capacity adjustments");
    }
  }
  auto warn = [&](std::size_t n, const char* what) {
    if (!n) return;
    ++rep.num_warnings;
    HLOG_WARN(lg_gr, "{}: {} {}", path, n, what);
  };
  warn(wide, "nets are wider than the minimum; they are routed as one track, so the contest's overflow will be higher");
  warn(high_pins, "pins are above layer 1; the router connects pins on layer 1");
  warn(outside, "pins are outside the grid; they count for the nearest tile");
  if (rep.num_big_nets)
    HLOG_INFO(lg_gr, "{} nets with more than {} pins are not routed (io.user.gr.max_net_pins)", rep.num_big_nets, max_pins);
  d.set_route_grid(std::move(g));
  d.flush();
  HLOG_INFO(lg_gr, "read {}: {}x{} tiles, {} layers, {} nets, {} pins, {} capacity adjustments", path, d.route_grid().nx,
            d.route_grid().ny, d.route_grid().num_layers, rep.num_nets, rep.num_pins, rep.num_adjustments);
  return d;
}

void write_ispd_routes(const Design& d, const GlobalRouter& router, const std::string& path) {
  if (!router.routed()) throw std::runtime_error("no global routes to write (run global_route first)");
  if (!router.options().layer_assignment) throw std::runtime_error("the routes have no layers (gr.debug.layer_assignment is off)");
  const std::size_t nn = d.num_nets();
  const std::size_t per = 4096;
  std::vector<std::string> parts((nn + per - 1) / per);
  par::parallel_for_each(0, parts.size(), [&](std::size_t b) {
    std::string& out = parts[b];
    std::vector<WireSegment> wires;
    std::vector<ViaShape> vias;
    auto point = [&](Point p, int layer) {
      out += '(';
      put_int(out, p.x);
      out += ',';
      put_int(out, p.y);
      out += ',';
      put_int(out, layer + 1);
      out += ')';
    };
    for (std::size_t n = b * per; n < std::min(nn, (b + 1) * per); ++n) {
      const Id net = static_cast<Id>(n);
      // Nets inside one tile do not belong in the file: the contest's format
      // only has routes from tile to tile.
      if (d.net(net).removed || router.net_edges(net).empty()) continue;
      wires.clear();
      vias.clear();
      router.net_gcell_shapes(d, net, wires, &vias);
      if (wires.empty()) continue;
      out += d.net_name(net);
      out += ' ';
      put_int(out, net);
      out += ' ';
      put_int(out, static_cast<long long>(wires.size() + vias.size()));
      out += '\n';
      for (const WireSegment& w : wires) {
        point(w.a, w.layer);
        out += '-';
        point(w.b, w.layer);
        out += '\n';
      }
      for (const ViaShape& v : vias) {
        point(v.at, v.from);
        out += '-';
        point(v.at, v.to);
        out += '\n';
      }
      out += "!\n";
    }
  });
  write_parts(path, parts);
  HLOG_INFO(lg_gr, "wrote routes {}", path);
}

}  // namespace hermes::io
