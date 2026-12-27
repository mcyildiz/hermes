#include "local_route.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "net_tree.hpp"
#include "short_wires.hpp"

namespace hermes {

long long LocalRoute::length() const {
  long long s = 0;
  for (const WireSegment& w : wires) s += (w.b.x - w.a.x) + (w.b.y - w.a.y);
  return s;
}

std::uint32_t LocalRoute::via_count() const {
  std::uint32_t n = 0;
  for (const ViaShape& v : vias) n += static_cast<std::uint32_t>(v.to - v.from);
  return n;
}

namespace {

struct Piece {
  int layer;
  bool h;
  Dbu at, a, b;
  bool operator<(const Piece& o) const {
    if (h != o.h) return h;
    if (layer != o.layer) return layer < o.layer;
    return at != o.at ? at < o.at : a != o.a ? a < o.a : b < o.b;
  }
};
/// Layers to join at a place (y, x from `corner`, in one number: faster to
/// sort). Vias go from the lowest to the highest one of all stops there.
struct Stop {
  std::uint64_t at;
  int lo, hi;
  bool operator<(const Stop& o) const { return at < o.at; }
};
/// A wire on a track. It is as long as what is attached to it needs.
struct Wire {
  bool h;
  int layer;
  Dbu at;  // the track
  Dbu lo = std::numeric_limits<Dbu>::max(), hi = std::numeric_limits<Dbu>::min();
  char ends = 0;  // of a run: something is attached in its first (1), last (2) GCell
};
/// Position of p along / across a horizontal or vertical wire.
Dbu along(Point p, bool h) { return h ? p.x : p.y; }
Dbu across(Point p, bool h) { return h ? p.y : p.x; }

/// How a pin reaches wires: over a wire of layer `low` next to it, or one of
/// layer `up`, which runs across.
struct Side {
  bool low_h = false;  // direction of `low`
  int low = 0, up = 0;
  Dbu reach = 0, up_reach = 0;  // longest short piece to a track of those
};
struct WirePin {
  Point p;
  int base;  // its metal
  Side s;
  Dbu track;  // next to it, on s.low
};

/// The wires of one net while they are made.
struct WireSet {
  const TrackMap* t = nullptr;
  Side side;  // the lowest routing layers; half a pitch
  Point corner;
  std::vector<Wire> w;
  std::vector<Piece> pieces;
  std::vector<Piece> shorts;  // from pins to a track
  std::vector<Stop> stops;

  void start(const TrackMap& tracks, Point low_corner) {
    t = &tracks;
    side.low_h = tracks.hl < tracks.vl;
    side.low = std::min(tracks.hl, tracks.vl);
    side.up = std::max(tracks.hl, tracks.vl);
    side.reach = static_cast<Dbu>(tracks.axis(side.low_h, side.low).pitch() / 2 + 1);
    side.up_reach = static_cast<Dbu>(tracks.axis(!side.low_h, side.up).pitch() / 2 + 1);
    corner = low_corner - Point{1 << 30, 1 << 30};  // pins may be outside
  }
  void clear() {
    w.clear();
    shorts.clear();
    stops.clear();
  }
  void stop(Point p, int a, int b) {
    stops.push_back({static_cast<std::uint64_t>(p.y - corner.y) << 32 | static_cast<std::uint64_t>(p.x - corner.x),
                     std::min(a, b), std::max(a, b)});
  }
  int add(bool h, int layer, Dbu at) {
    w.push_back({h, layer, at});
    return static_cast<int>(w.size()) - 1;
  }
  Wire& operator[](int i) { return w[static_cast<std::size_t>(i)]; }
  void attach(int i, Dbu pos) {
    Wire& a = (*this)[i];
    a.lo = std::min(a.lo, pos);
    a.hi = std::max(a.hi, pos);
  }
  /// Joins a horizontal and a vertical wire where they cross.
  void cross(int i, int j) {
    const Dbu ai = (*this)[i].at, aj = (*this)[j].at;
    attach(i, aj);
    attach(j, ai);
    stop((*this)[i].h ? Point{aj, ai} : Point{ai, aj}, (*this)[i].layer, (*this)[j].layer);
  }
  /// The track a pin joins on the lowest layer.
  Dbu low_track(const Side& s, Point p) const { return t->axis(s.low_h, s.low).nearest(across(p, s.low_h)); }
  Dbu up_track(const Side& s, Point p) const { return t->axis(!s.low_h, s.up).nearest(along(p, s.low_h)); }
  /// Pins above the lowest routing layer are joined without a short piece if
  /// a track crosses them: of the next layer (a via), or of their own.
  WirePin wire_pin(Point p, int layer) const {
    WirePin w{p, layer, side, 0};
    if (layer > std::max(side.low, t->jog)) {
      const TrackMap::Crossing c = t->crossing_layers(layer);
      const bool h = c.y == layer;
      const int next = h ? c.x : c.y;
      if (t->axis(!h, next).on(across(p, !h))) w.s = {!h, next, layer, 0, 0};
      else if (t->axis(h, layer).on(across(p, h))) w.s = {h, layer, next, 0, 0};
    }
    w.track = low_track(w.s, p);
    return w;
  }
  /// Layer of a short piece along `h`. Without a better one, the lowest
  /// routing layer that runs that way, beside its tracks.
  int piece_layer(const WirePin& pin, bool h) const {
    if (side.low == side.up) return t->jog;  // wires go both ways there
    const int l = t->right_way_layer(pin.p, pin.base, h);
    return l >= 0 ? l : h ? t->hl : t->vl;
  }
  /// A pin and the short piece from it to wire i, along `h`.
  void short_piece(const WirePin& pin, int i, bool h) {
    const Point p = pin.p;
    const Wire a = (*this)[i];
    const Dbu from = along(p, h), to = a.at;
    if (from != to) {
      const int l = piece_layer(pin, h);
      stop(p, pin.base, l);
      if (l > t->jog && t->axis(h, l).on(across(p, h))) {  // a wire like the others
        const int n = add(h, l, across(p, h));
        attach(n, from);
        cross(i, n);
        return;
      }
      shorts.push_back({l, h, across(p, h), std::min(from, to), std::max(from, to)});
      if (a.layer != l) stop(h ? Point{to, p.y} : Point{p.x, to}, l, a.layer);
    } else {
      stop(p, pin.base, a.layer);
    }
    attach(i, across(p, h));
  }
  /// Whether a piece from the pin can only run along the lowest layer.
  bool only_along(const WirePin& pin) const {
    return side.low != side.up && t->right_way_layer(pin.p, pin.base, !pin.s.low_h) < 0 &&
           t->right_way_layer(pin.p, pin.base, pin.s.low_h) >= 0;
  }
  /// Joins a pin to wire i, of the lowest layer's direction, next to it.
  /// A pin past the last track gets there over a wire of the other direction,
  /// and so does one that would need a piece against its layer's direction.
  void pin_beside(const WirePin& pin, int i) {
    const Side& s = pin.s;
    const Dbu d = std::abs(across(pin.p, s.low_h) - (*this)[i].at);
    if (d <= s.reach && !(d > 0 && only_along(pin))) {
      short_piece(pin, i, !s.low_h);
      return;
    }
    const int n = add(!s.low_h, s.up, up_track(s, pin.p));
    cross(i, n);
    short_piece(pin, n, s.low_h);
  }
  /// Joins a pin to wire i of the other direction: with vias if the pin is on
  /// its track, else over a wire on the track next to it.
  void pin_above(const WirePin& pin, int i) {
    const Side& s = pin.s;
    const Dbu d = std::abs(along(pin.p, s.low_h) - (*this)[i].at);
    if (d == 0 || (d <= s.up_reach && (std::abs(across(pin.p, s.low_h) - pin.track) > s.reach || (across(pin.p, s.low_h) != pin.track && only_along(pin))))) {
      short_piece(pin, i, s.low_h);
      return;
    }
    const int n = add(s.low_h, s.low, pin.track);
    cross(i, n);
    pin_beside(pin, n);
  }

  /// Joins pieces that overlap or touch and appends them to the wires.
  static long long join(std::vector<Piece>& v, std::vector<WireSegment>& out) {
    long long len = 0;
    std::sort(v.begin(), v.end());
    for (std::size_t i = 0; i < v.size();) {
      Piece p = v[i++];
      while (i < v.size() && v[i].h == p.h && v[i].layer == p.layer && v[i].at == p.at && v[i].a <= p.b)
        p.b = std::max(p.b, v[i++].b);
      if (p.h) out.push_back({{p.a, p.at}, {p.b, p.at}, p.layer, 0});
      else out.push_back({{p.at, p.a}, {p.at, p.b}, p.layer, 0});
      len += p.b - p.a;
    }
    return len;
  }
  /// The wires on tracks. Returns the length of all wire; where short pieces
  /// overlap, they count twice.
  long long finish_wires(LocalRoute& out) {
    out.wires.clear();
    pieces.clear();
    for (const Wire& a : w)
      if (a.lo < a.hi) pieces.push_back({a.layer, a.h, a.at, a.lo, a.hi});
    if (side.low == side.up) {  // all on one layer: the short pieces may lie on wires
      pieces.insert(pieces.end(), shorts.begin(), shorts.end());
      shorts.clear();
    }
    long long len = join(pieces, out.wires);
    for (const Piece& p : shorts) len += p.b - p.a;
    return len;
  }
  /// The short pieces and the vias.
  void finish_pins(std::vector<Piece>& pins, std::vector<Stop>& s, LocalRoute& out) const {
    join(pins, out.wires);
    finish_vias(s, out);
  }
  void finish_vias(std::vector<Stop>& s, LocalRoute& out) const {
    out.vias.clear();
    std::sort(s.begin(), s.end());
    for (std::size_t i = 0; i < s.size();) {
      std::size_t j = i + 1;
      int lo = s[i].lo, hi = s[i].hi;
      for (; j < s.size() && s[j].at == s[i].at; ++j) {
        lo = std::min(lo, s[j].lo);
        hi = std::max(hi, s[j].hi);
      }
      if (hi > lo)
        out.vias.push_back({corner + Point{static_cast<Dbu>(s[i].at & 0xffffffffu), static_cast<Dbu>(s[i].at >> 32)}, lo, hi});
      i = j;
    }
  }
};

/// A piece of the tree: from lo to hi along its direction, at `at` across it.
struct Run {
  int at, lo, hi;
  bool operator<(const Run& o) const { return at != o.at ? at < o.at : lo != o.lo ? lo < o.lo : hi < o.hi; }
};
/// Joins runs that overlap or touch.
void merge(std::vector<Run>& r) {
  std::sort(r.begin(), r.end());
  std::size_t w = 0;
  for (std::size_t i = 0; i < r.size(); ++i) {
    if (w > 0 && r[w - 1].at == r[i].at && r[i].lo <= r[w - 1].hi)
      r[w - 1].hi = std::max(r[w - 1].hi, r[i].hi);
    else
      r[w++] = r[i];
  }
  r.resize(w);
}
/// The run at `at` that covers position `n`; -1 if none.
int find_run(const std::vector<Run>& r, int at, int n) {
  const auto it = std::upper_bound(r.begin(), r.end(), std::pair{at, n}, [](const std::pair<int, int>& k, const Run& q) {
    return k.first != q.at ? k.first < q.at : k.second < q.lo;
  });
  if (it == r.begin()) return -1;
  const Run& q = *(it - 1);
  return q.at == at && n <= q.hi ? static_cast<int>(it - r.begin()) - 1 : -1;
}
}  // namespace

// The tree is made on the crossings of the tracks nearest to the pins, so all
// of it is on tracks. Then each pin joins the wire at its crossing.
void route_local(const TrackMap& tracks, std::span<const RoutePin> pins, LocalRoute& out) {
  out.wires.clear();
  out.vias.clear();
  if (pins.size() < 2) return;
  thread_local WireSet ws;
  thread_local std::vector<WirePin> ps;  // distinct pins
  thread_local std::vector<Point> at;    // their crossings
  ws.start(tracks, pins[0].at);
  ws.clear();
  ps.clear();
  for (const RoutePin& p : pins) ps.push_back({p.at, p.layer, ws.side, 0});
  std::sort(ps.begin(), ps.end(), [](const WirePin& a, const WirePin& b) {
    return a.p.y != b.p.y ? a.p.y < b.p.y : a.p.x != b.p.x ? a.p.x < b.p.x : a.base < b.base;
  });
  ps.erase(std::unique(ps.begin(), ps.end(), [](const WirePin& a, const WirePin& b) { return a.p == b.p && a.base == b.base; }), ps.end());
  if (ps.front().p == ps.back().p) {  // at most a via between layers
    if (ps.front().base != ps.back().base) out.vias.push_back({ps[0].p, ps.front().base, ps.back().base});
    return;
  }
  const bool lh = ws.side.low_h;
  at.clear();
  Point o{std::numeric_limits<Dbu>::max(), std::numeric_limits<Dbu>::max()};
  for (WirePin& p : ps) {
    const Dbu a = p.track = ws.low_track(p.s, p.p), b = ws.up_track(p.s, p.p);
    at.push_back(lh ? Point{b, a} : Point{a, b});
    o = {std::min(o.x, at.back().x), std::min(o.y, at.back().y)};
  }
  thread_local std::vector<TreePoint> pts;
  pts.clear();
  for (const Point& p : at) pts.push_back({static_cast<int>(p.x - o.x), static_cast<int>(p.y - o.y)});
  std::sort(pts.begin(), pts.end(), [](TreePoint a, TreePoint b) { return a.y != b.y ? a.y < b.y : a.x < b.x; });
  pts.erase(std::unique(pts.begin(), pts.end()), pts.end());
  if (pts.size() < 2) {
    const int n = ws.add(lh, ws.side.low, across(at[0], lh));
    for (const WirePin& p : ps) ws.pin_beside(p, n);
    ws.finish_wires(out);
    ws.finish_pins(ws.shorts, ws.stops, out);
    return;
  }

  NetTree t;
  if (pts.size() == 2) {
    t.pts = pts;
    t.edges = {{0, 1}};
    t.pins = 2;
  } else {
    t = steiner_tree(pts);
  }
  thread_local std::vector<char> vertical_first;
  choose_l_shapes(t, [](std::size_t, bool) { return 0.0; }, vertical_first);
  thread_local std::vector<Run> hs, vs;
  thread_local std::vector<TreePoint> bends;
  hs.clear();
  vs.clear();
  bends.clear();
  auto horizontal = [&](int y, int a, int b) {
    if (a != b) hs.push_back({y, std::min(a, b), std::max(a, b)});
  };
  auto vertical = [&](int x, int a, int b) {
    if (a != b) vs.push_back({x, std::min(a, b), std::max(a, b)});
  };
  for (std::size_t i = 0; i < t.edges.size(); ++i) {
    const TreePoint a = t.pts[static_cast<std::size_t>(t.edges[i].first)], b = t.pts[static_cast<std::size_t>(t.edges[i].second)];
    bends.push_back(a);
    bends.push_back(b);
    if (vertical_first[i]) {
      vertical(a.x, a.y, b.y);
      horizontal(b.y, a.x, b.x);
      bends.push_back({a.x, b.y});
    } else {
      horizontal(a.y, a.x, b.x);
      vertical(b.x, a.y, b.y);
      bends.push_back({b.x, a.y});
    }
  }
  merge(hs);
  merge(vs);
  for (const Run& r : hs) ws.add(true, tracks.hl, o.y + r.at);
  for (const Run& r : vs) ws.add(false, tracks.vl, o.x + r.at);
  const int nh = static_cast<int>(hs.size());
  auto wires_at = [&](int x, int y) {
    const int h = find_run(hs, y, x), v = find_run(vs, x, y);
    return std::pair{h, v < 0 ? -1 : nh + v};
  };
  for (const TreePoint& b : bends) {
    const auto [h, v] = wires_at(b.x, b.y);
    if (h >= 0 && v >= 0) ws.cross(h, v);
  }
  for (std::size_t i = 0; i < ps.size(); ++i) {
    const auto [h, v] = wires_at(static_cast<int>(at[i].x - o.x), static_cast<int>(at[i].y - o.y));
    const int beside = lh ? h : v, above = lh ? v : h;
    const bool past = std::abs(across(ps[i].p, lh) - ps[i].track) > ws.side.reach;  // the last track
    if (beside >= 0 && (above < 0 || (along(ps[i].p, lh) != ws[above].at && !past))) ws.pin_beside(ps[i], beside);
    else ws.pin_above(ps[i], above);
  }
  ws.finish_wires(out);
  ws.finish_pins(ws.shorts, ws.stops, out);
}

namespace {

/// Consecutive runs in one row or column.
struct Line {
  int at, lo, hi;      // GCells
  int r0, r1;          // its runs [r0, r1)
  Dbu c = 0;           // where it runs, across its direction
};
struct Junction {
  int h, v;  // lines
};
struct Pull {
  int line;
  Dbu at;
  bool pin;
};
/// A wire inside the current GCell.
struct Seg {
  bool h;
  Dbu at, a, b;  // across; from a to b along
  int wire;
  int line;      // of a run: its line, else -1
  char end;      // of a run: this is its first (1), last (2) GCell
  Point nearest(Point p) const {
    return h ? Point{std::clamp(p.x, a, b), at} : Point{at, std::clamp(p.y, a, b)};
  }
};
Dbu gap(Point a, Point b) { return std::abs(a.x - b.x) + std::abs(a.y - b.y); }

void add_low(const LocalRoute& tree, LocalRoute& out) {
  out.wires.insert(out.wires.end(), tree.wires.begin(), tree.wires.end());
  out.vias.insert(out.vias.end(), tree.vias.begin(), tree.vias.end());
}
/// Joins wires that touch end to end or lie on each other, and vias on top of
/// each other. They come from several trees that may share a pin.
void join_trees(LocalRoute& out) {
  thread_local std::vector<Piece> p;
  p.clear();
  for (const WireSegment& w : out.wires) {
    if (w.a.y == w.b.y) p.push_back({w.layer, true, w.a.y, w.a.x, w.b.x});
    else p.push_back({w.layer, false, w.a.x, w.a.y, w.b.y});
  }
  out.wires.clear();
  WireSet::join(p, out.wires);
  auto& v = out.vias;
  std::sort(v.begin(), v.end(), [](const ViaShape& a, const ViaShape& b) {
    return a.at.y != b.at.y ? a.at.y < b.at.y : a.at.x != b.at.x ? a.at.x < b.at.x : a.from < b.from;
  });
  std::size_t m = 0;
  for (std::size_t i = 0; i < v.size(); ++i) {
    if (m > 0 && v[m - 1].at == v[i].at && v[i].from <= v[m - 1].to) v[m - 1].to = std::max(v[m - 1].to, v[i].to);
    else v[m++] = v[i];
  }
  v.resize(m);
}

struct PinRouter {
  std::vector<Line> lines;
  std::vector<Dbu> track;       // per run
  std::vector<char> joined_up;  // per run: joined to the next one of its line
  std::vector<Junction> joints;
  std::vector<Pull> pulls;
  std::vector<Seg> segs;
  WireSet ws;               // the first wires are the runs
  std::vector<Stop> kept;  // the stops and short pieces of the wires kept so far
  std::vector<Piece> kept_shorts;
  struct Pin {
    int gx, gy, h, v;
    Point p;
    int layer;
  };
  std::vector<Pin> pin;
  std::vector<WirePin> ends;  // per pin
  struct Best {
    Dbu d;
    int seg;
  };
  std::vector<Best> best;
  std::vector<int> open;
  std::vector<Pull> fixed, joined;  // pulls of other lines; pins that joined a line directly
  LocalRoute next;
  // Pins joined directly to a pin joined before.
  struct Link {
    int pin, to;
    Dbu d;
  };
  const ShortWires* direct = nullptr;
  std::vector<Link> links, kept_links;
  std::vector<Link> near;            // per pin of a GCell: the closest one it may be linked to
  std::vector<int> of_group;         // per pin: the last of `groups` it is in
  std::vector<std::vector<RoutePin>> groups;
  std::vector<int> group_layer;
  std::vector<RoutePin> far;         // in GCells the route does not reach

  void run(const BinGrid& g, const TrackMap& t, std::span<const GcellRun> runs, std::span<const RoutePin> pins,
           const ShortWires& direct_wires, std::uint32_t seed, LocalRoute& out);
  void draw_links(LocalRoute& out);
  long long draw(const BinGrid& g, std::span<const GcellRun> runs, int nh, LocalRoute& out);
  void place_lines(const BinGrid& g, const TrackMap& t, std::span<const GcellRun> runs, int nh, std::uint32_t seed);
  void connect_pins(const BinGrid& g, std::span<const GcellRun> runs, std::size_t lo, std::size_t hi);
  void join_runs(int a, int b, Dbu near, bool snap);
};

/// Lowest and highest position inside GCell column / row i.
std::pair<Dbu, Dbu> span_x(const BinGrid& g, int i) {
  const Rect r = g.bin_rect(i, 0);
  return {r.xlo, std::max(r.xlo, r.xhi - 1)};
}
std::pair<Dbu, Dbu> span_y(const BinGrid& g, int i) {
  const Rect r = g.bin_rect(0, i);
  return {r.ylo, std::max(r.ylo, r.yhi - 1)};
}

/// Every line to the track nearest to the median of what it connects to: that is where the wires
/// across it are shortest. A line of the other direction that ends on it
/// pulls it all the way toward its side; one that goes through does not pull.
void PinRouter::place_lines(const BinGrid& g, const TrackMap& t, std::span<const GcellRun> runs, int nh,
                            std::uint32_t seed) {
  track.resize(runs.size());
  std::sort(pulls.begin(), pulls.end(), [](const Pull& a, const Pull& b) {
    return a.line != b.line ? a.line < b.line : a.at != b.at ? a.at < b.at : a.pin > b.pin;
  });
  std::size_t k = 0;
  for (int i = 0; i < static_cast<int>(lines.size()); ++i) {
    const std::size_t k0 = k;
    while (k < pulls.size() && pulls[k].line == i) ++k;
    Line& l = lines[static_cast<std::size_t>(i)];
    auto [a, b] = i < nh ? span_y(g, l.at) : span_x(g, l.at);
    bool pa = false, pb = false;
    if (k > k0) {
      const Pull &x = pulls[k0 + (k - k0 - 1) / 2], &y = pulls[k0 + (k - k0) / 2];
      a = x.at;
      b = y.at;
      pa = x.pin;
      pb = y.pin;
    }
    if (a == b || pa) {
      l.c = a;
    } else if (pb) {
      l.c = b;
    } else {  // any place between is as short: spread the nets
      const double u = (static_cast<double>(seed) + 1.0) * (i < nh ? 0.5698402909980532 : 0.7548776662466927);
      l.c = a + static_cast<Dbu>((u - std::floor(u)) * static_cast<double>(b - a));
    }
    // The run with the widest pitch first: the others can often use the same
    // position, and need no wire between them.
    const auto [s0, s1] = i < nh ? span_y(g, l.at) : span_x(g, l.at);
    auto axis = [&](int r) -> const TrackAxis& { return t.axis(i < nh, runs[static_cast<std::size_t>(r)].layer); };
    int wide = l.r0;
    for (int r = l.r0 + 1; r < l.r1; ++r)
      if (axis(r).pitch() > axis(wide).pitch()) wide = r;
    l.c = axis(wide).nearest_in(l.c, s0, s1);
    for (int r = l.r0; r < l.r1; ++r) track[static_cast<std::size_t>(r)] = r == wide ? l.c : axis(r).nearest_in(l.c, s0, s1);
  }
}

/// Joins two runs of one direction that meet: with vias if they are on the
/// same position, else over a wire between them, on a layer in between.
/// `near`: where, along them; `snap`: moved to a track of that layer.
void PinRouter::join_runs(int a, int b, Dbu near, bool snap) {
  const bool h = ws[a].h;
  const int layer = ws.t->between(ws[a].layer, ws[b].layer, !h);
  const bool same = ws[a].at == ws[b].at;
  if (snap || !same) near = ws.t->axis(!h, layer).nearest(near);
  if (same) {
    ws.attach(a, near);
    ws.attach(b, near);
    ws.stop(h ? Point{near, ws[a].at} : Point{ws[a].at, near}, ws[a].layer, ws[b].layer);
    return;
  }
  const int n = ws.add(!h, layer, near);
  ws.cross(a, n);
  ws.cross(b, n);
}

/// Connects pin[lo, hi), all in one GCell, to the wires there: the closest
/// pin first, each to the nearest wire so far.
void PinRouter::connect_pins(const BinGrid& g, std::span<const GcellRun> runs, std::size_t lo, std::size_t hi) {
  const int gx = pin[lo].gx, gy = pin[lo].gy;
  segs.clear();
  auto add_line = [&](int li, bool h, int node) {
    const Line& l = lines[static_cast<std::size_t>(li)];
    const auto [c0, c1] = h ? span_x(g, node) : span_y(g, node);
    for (int r = l.r0; r < l.r1; ++r) {
      const GcellRun& q = runs[static_cast<std::size_t>(r)];
      if (q.hi < node) continue;
      if (q.lo > node) break;
      const Wire& w = ws[r];
      Seg s{h, w.at, c0, c1 + 1, r, li, 0};
      // Its first and last GCell: from what is attached there, else the border.
      if (q.lo == node) {
        s.end |= 1;
        s.a = std::min(w.lo, c1 + 1);
      }
      if (q.hi == node) {
        s.end |= 2;
        s.b = std::max(w.hi, c0);
      }
      if (s.a <= s.b) segs.push_back(s);
    }
  };
  if (pin[lo].h >= 0) add_line(pin[lo].h, true, gx);
  if (pin[lo].v >= 0) add_line(pin[lo].v, false, gy);

  best.assign(hi - lo, {std::numeric_limits<Dbu>::max(), -1});
  open.clear();
  auto offer = [&](std::size_t i, int s) {
    const Dbu d = gap(pin[lo + i].p, segs[static_cast<std::size_t>(s)].nearest(pin[lo + i].p));
    if (d < best[i].d) best[i] = {d, s};
  };
  for (std::size_t i = 0; i < hi - lo; ++i) {
    for (int s = 0; s < static_cast<int>(segs.size()); ++s) offer(i, s);
    open.push_back(static_cast<int>(i));
  }
  // The pins still open that could be joined directly to pin i.
  near.assign(hi - lo, {-1, -1, std::numeric_limits<Dbu>::max()});
  const auto offer_direct = [&](std::size_t i) {
    if (!direct->on()) return;
    const Pin& a = pin[lo + i];
    for (int k : open) {
      const Pin& b = pin[lo + static_cast<std::size_t>(k)];
      Link& q = near[static_cast<std::size_t>(k)];
      const Dbu d = gap(a.p, b.p);
      if (d < q.d && direct->joins({a.p, a.layer, a.gx, a.gy}, {b.p, b.layer, b.gx, b.gy})) q = {static_cast<int>(lo) + k, static_cast<int>(lo + i), d};
    }
  };
  // As long as another way, only one without vias is better.
  const auto straight = [&](const Link& q) {
    const Pin &a = pin[static_cast<std::size_t>(q.pin)], &b = pin[static_cast<std::size_t>(q.to)];
    return direct->straight({a.p, a.layer}, {b.p, b.layer});
  };
  const auto cost = [&](int k) { return std::min(best[static_cast<std::size_t>(k)].d, near[static_cast<std::size_t>(k)].d); };
  while (!open.empty()) {
    std::size_t m = 0;
    for (std::size_t k = 1; k < open.size(); ++k)
      if (cost(open[k]) < cost(open[m])) m = k;
    const auto i = static_cast<std::size_t>(open[m]);
    open.erase(open.begin() + static_cast<std::ptrdiff_t>(m));
    if (const Link& q = near[i]; q.pin >= 0 && (q.d < best[i].d || (q.d == best[i].d && straight(q)))) {
      links.push_back(q);
      offer_direct(i);
      continue;
    }
    offer_direct(i);
    const Point p = pin[lo + i].p;
    const WirePin& end = ends[lo + i];
    const bool lh = end.s.low_h;
    const int si = best[i].seg;
    const Seg s = segs[static_cast<std::size_t>(si)];
    const Point q = s.nearest(p);
    ws[s.wire].ends = static_cast<char>(ws[s.wire].ends | s.end);
    if (s.line >= 0) {
      const auto [a, b] = s.h ? span_y(g, gy) : span_x(g, gx);
      joined.push_back({s.line, std::clamp(s.h ? p.y : p.x, a, b), true});
    }
    // Straight on along the wire first, or away from it first.
    bool straight = true;
    if (q.x != p.x && q.y != p.y && !open.empty() && open.size() <= 64) {
      const Point on = s.h ? Point{p.x, q.y} : Point{q.x, p.y}, off = s.h ? Point{q.x, p.y} : Point{p.x, q.y};
      Dbu c_on = 0, c_off = 0;
      auto seg_gap = [](Point z, Point a, Point b) {
        return gap(z, {std::clamp(z.x, std::min(a.x, b.x), std::max(a.x, b.x)), std::clamp(z.y, std::min(a.y, b.y), std::max(a.y, b.y))});
      };
      for (int k : open) {
        const Point z = pin[lo + static_cast<std::size_t>(k)].p;
        const Dbu d = best[static_cast<std::size_t>(k)].d;
        c_on += std::min({d, seg_gap(z, q, on), seg_gap(z, on, p)});
        c_off += std::min({d, seg_gap(z, q, off), seg_gap(z, off, p)});
      }
      straight = c_on <= c_off;
    }
    const int first = static_cast<int>(ws.w.size());
    if (s.h == lh) {
      if (std::abs(across(p, lh) - s.at) <= end.s.reach) {
        ws.pin_beside(end, s.wire);
      } else if (direct->on() && ws.t->rule[static_cast<std::size_t>(end.base)].horizontal != lh && direct->reaches({p, end.base}, s.at)) {
        ws.short_piece(end, s.wire, !lh);
      } else {
        const int n = ws.add(!lh, end.s.up, ws.up_track(end.s, straight ? p : q));
        ws.cross(s.wire, n);
        ws.pin_above(end, n);
      }
    } else {
      const Dbu c = straight ? end.track : ws.low_track(end.s, q);
      if (c == end.track || along(p, lh) == s.at) {
        ws.pin_above(end, s.wire);
      } else {
        const int n = ws.add(lh, end.s.low, c);
        ws.cross(s.wire, n);
        const int k = ws.add(!lh, end.s.up, ws.up_track(end.s, p));
        ws.cross(n, k);
        ws.pin_above(end, k);
      }
    }
    if (open.empty()) break;
    // The wire may be longer now, and there may be new ones.
    Seg& e = segs[static_cast<std::size_t>(si)];
    const Wire& w = ws[s.wire];
    const auto [c0, c1] = s.h ? span_x(g, gx) : span_y(g, gy);
    const Dbu a = s.line < 0 || (s.end & 1) ? std::min(e.a, w.lo) : e.a, b = s.line < 0 || (s.end & 2) ? std::max(e.b, w.hi) : e.b;
    const bool longer = a < e.a || b > e.b;
    e.a = s.line < 0 ? a : std::min(a, c1 + 1);
    e.b = s.line < 0 ? b : std::max(b, c0);
    if (longer)
      for (int k : open) offer(static_cast<std::size_t>(k), si);
    for (int n = first; n < static_cast<int>(ws.w.size()); ++n) {
      const Wire& v = ws[n];
      segs.push_back({v.h, v.at, v.lo, v.hi, n, -1, 0});
      for (int k : open) offer(static_cast<std::size_t>(k), static_cast<int>(segs.size()) - 1);
    }
  }
}

void PinRouter::run(const BinGrid& g, const TrackMap& t, std::span<const GcellRun> runs, std::span<const RoutePin> pins,
                    const ShortWires& direct_wires, std::uint32_t seed, LocalRoute& out) {
  direct = &direct_wires;
  ws.start(t, Point{g.region().xlo, g.region().ylo});
  lines.clear();
  joints.clear();
  pin.clear();
  int nh = 0;
  for (std::size_t r = 0; r < runs.size(); ++r) {
    const GcellRun& q = runs[r];
    if (r > 0 && runs[r - 1].horizontal == q.horizontal && runs[r - 1].at == q.at && runs[r - 1].hi == q.lo) {
      lines.back().hi = q.hi;
      lines.back().r1 = static_cast<int>(r) + 1;
      continue;
    }
    lines.push_back({q.at, q.lo, q.hi, static_cast<int>(r), static_cast<int>(r) + 1});
    nh += q.horizontal;
  }
  const int nl = static_cast<int>(lines.size());
  // The line through a GCell: `at` across, `n` along; -1 if none.
  auto find = [&](int a, int b, int at, int n) {
    const auto it = std::upper_bound(lines.begin() + a, lines.begin() + b, std::pair{at, n},
                                     [](const std::pair<int, int>& k, const Line& l) { return k.first != l.at ? k.first < l.at : k.second < l.lo; });
    if (it == lines.begin() + a) return -1;
    const Line& l = *(it - 1);
    return l.at == at && l.lo <= n && n <= l.hi ? static_cast<int>(it - lines.begin()) - 1 : -1;
  };
  pulls.clear();
  if (nh < nl)
    for (int h = 0; h < nh; ++h) {
      const Line& a = lines[static_cast<std::size_t>(h)];
      for (int x = a.lo; x <= a.hi; ++x) {
        const int v = find(nh, nl, x, a.at);
        if (v < 0) continue;
        const Line& b = lines[static_cast<std::size_t>(v)];
        joints.push_back({h, v});
        if (b.lo == a.at) pulls.push_back({h, span_y(g, a.at).second, false});
        if (b.hi == a.at) pulls.push_back({h, span_y(g, a.at).first, false});
        if (a.lo == x) pulls.push_back({v, span_x(g, x).second, false});
        if (a.hi == x) pulls.push_back({v, span_x(g, x).first, false});
      }
    }
  far.clear();
  for (const RoutePin& p : pins) {
    const int h = find(0, nh, p.gy, p.gx), v = find(nh, nl, p.gx, p.gy);
    if (h >= 0 || v >= 0) pin.push_back({p.gx, p.gy, h, v, p.at, p.layer});
    else if (direct->on()) far.push_back(p);
  }
  std::sort(pin.begin(), pin.end(), [](const Pin& a, const Pin& b) {
    return a.gy != b.gy ? a.gy < b.gy : a.gx != b.gx ? a.gx < b.gx : a.p.y != b.p.y ? a.p.y < b.p.y : a.p.x != b.p.x ? a.p.x < b.p.x : a.layer < b.layer;
  });
  pin.erase(std::unique(pin.begin(), pin.end(), [](const Pin& a, const Pin& b) { return a.gx == b.gx && a.gy == b.gy && a.p == b.p && a.layer == b.layer; }), pin.end());
  ends.clear();
  for (const Pin& p : pin) ends.push_back(ws.wire_pin(p.p, p.layer));
  // Pins pull the line they join; where a GCell has both kinds, the nearer
  // one, known once the lines are placed.
  const std::size_t base = pulls.size();
  bool both = false;
  auto pull_pins = [&](bool placed) {
    for (const Pin& p : pin) {
      int l = p.h >= 0 ? p.h : p.v;
      if (p.h >= 0 && p.v >= 0) {
        both = true;
        if (!placed) continue;
        if (std::abs(p.p.x - lines[static_cast<std::size_t>(p.v)].c) < std::abs(p.p.y - lines[static_cast<std::size_t>(p.h)].c)) l = p.v;
      }
      const auto [a, b] = l < nh ? span_y(g, p.gy) : span_x(g, p.gx);
      pulls.push_back({l, std::clamp(l < nh ? p.p.y : p.p.x, a, b), true});
    }
  };
  fixed.assign(pulls.begin(), pulls.begin() + static_cast<std::ptrdiff_t>(base));
  pull_pins(false);
  place_lines(g, t, runs, nh, seed);
  for (int pass = 0; both && pass < 2; ++pass) {
    pulls.assign(fixed.begin(), fixed.end());
    pull_pins(true);
    place_lines(g, t, runs, nh, seed);
  }
  long long len = draw(g, runs, nh, out);
  std::swap(kept, ws.stops);
  std::swap(kept_shorts, ws.shorts);
  std::swap(kept_links, links);
  // Again with only the pins that joined a line directly: the others reach it
  // over their neighbors' wire. Kept while the net gets shorter.
  for (int pass = 0; pass < 3 && joined.size() > 1; ++pass) {
    pulls.assign(fixed.begin(), fixed.end());
    pulls.insert(pulls.end(), joined.begin(), joined.end());
    place_lines(g, t, runs, nh, seed);
    const long long l = draw(g, runs, nh, next);
    if (l >= len) break;
    len = l;
    std::swap(out.wires, next.wires);
    std::swap(kept, ws.stops);
    std::swap(kept_shorts, ws.shorts);
    std::swap(kept_links, links);
  }
  ws.finish_pins(kept_shorts, kept, out);
  if (direct->on()) draw_links(out);
}

/// The wires for the lines as placed, without the short pieces, and the stops
/// for the vias. Returns their length with those pieces.
long long PinRouter::draw(const BinGrid& g, std::span<const GcellRun> runs, int nh, LocalRoute& out) {
  ws.clear();
  joined.clear();
  links.clear();
  for (std::size_t r = 0; r < runs.size(); ++r) ws.add(runs[r].horizontal, runs[r].layer, track[r]);
  joined_up.assign(runs.size(), 0);
  for (const Junction& j : joints) {
    // The runs that meet here, up to two of each line, by layer. Each is
    // joined to the next.
    const Line &h = lines[static_cast<std::size_t>(j.h)], &v = lines[static_cast<std::size_t>(j.v)];
    int at[4], n = 0;
    auto collect = [&](const Line& l, int node) {
      int r = l.r0;
      while (runs[static_cast<std::size_t>(r)].hi < node) ++r;
      const int first = r;
      for (; r < l.r1 && runs[static_cast<std::size_t>(r)].lo <= node; ++r) {
        const GcellRun& q = runs[static_cast<std::size_t>(r)];
        ws[r].ends = static_cast<char>(ws[r].ends | (q.lo == node ? 1 : 0) | (q.hi == node ? 2 : 0));
        if (r > first) joined_up[static_cast<std::size_t>(r - 1)] = 1;
        int k = n++;
        for (; k > 0 && ws[at[k - 1]].layer > ws[r].layer; --k) at[k] = at[k - 1];
        at[k] = r;
      }
      return first;
    };
    const int rh = collect(h, v.at), rv = collect(v, h.at);
    for (int k = 0; k + 1 < n; ++k) {
      if (ws[at[k]].h != ws[at[k + 1]].h) ws.cross(at[k], at[k + 1]);
      else join_runs(at[k], at[k + 1], ws[ws[at[k]].h ? rv : rh].at, false);
    }
  }
  for (int i = 0; i < static_cast<int>(lines.size()); ++i) {
    const Line& l = lines[static_cast<std::size_t>(i)];
    for (int r = l.r0; r + 1 < l.r1; ++r) {
      if (joined_up[static_cast<std::size_t>(r)]) continue;
      const int node = runs[static_cast<std::size_t>(r)].hi;
      const auto [a, b] = i < nh ? span_x(g, node) : span_y(g, node);
      join_runs(r, r + 1, a + (b - a) / 2, true);
      ws[r].ends |= 2;
      ws[r + 1].ends |= 1;
    }
  }
  for (std::size_t a = 0; a < pin.size();) {
    std::size_t b = a + 1;
    while (b < pin.size() && pin[b].gx == pin[a].gx && pin[b].gy == pin[a].gy) ++b;
    connect_pins(g, runs, a, b);
    a = b;
  }
  // Ends with nothing attached (a pin has moved away): at the border of the
  // last GCell.
  for (int r = 0; r < static_cast<int>(runs.size()); ++r) {
    const GcellRun& q = runs[static_cast<std::size_t>(r)];
    if (!(ws[r].ends & 1)) ws.attach(r, q.horizontal ? span_x(g, q.lo + 1).first : span_y(g, q.lo + 1).first);
    if (!(ws[r].ends & 2)) ws.attach(r, q.horizontal ? span_x(g, q.hi).first : span_y(g, q.hi).first);
  }
  long long len = ws.finish_wires(out);
  for (const Link& q : links) len += q.d;
  return len;
}

/// Adds the direct wires: a tree for the pins linked to each other, and the
/// pins the route does not reach to the closest one of the others.
void PinRouter::draw_links(LocalRoute& out) {
  // One tree per group of linked pins. Large ones are split at a pin: that
  // keeps the trees quick to make. A group has one
  // layer, and at most one pin above it: its tree must not join two directly.
  constexpr std::size_t kMost = 12;
  if (kept_links.empty() && far.empty()) return;
  std::size_t used = 0;
  of_group.assign(pin.size(), -1);
  const auto has_high = [](const std::vector<RoutePin>& v, int l) { return std::any_of(v.begin(), v.end(), [l](const RoutePin& p) { return p.layer > l; }); };
  const auto link = [&](std::size_t a, std::size_t to) {
    int k = of_group[to];
    const int l = std::min(pin[a].layer, pin[to].layer);
    if (k < 0 || groups[static_cast<std::size_t>(k)].size() >= kMost || group_layer[static_cast<std::size_t>(k)] != l ||
        (pin[a].layer > l && has_high(groups[static_cast<std::size_t>(k)], l))) {
      k = static_cast<int>(used++);
      if (groups.size() < used) groups.emplace_back(), group_layer.push_back(0);
      group_layer[static_cast<std::size_t>(k)] = l;
      groups[static_cast<std::size_t>(k)].assign(1, {pin[to].p, pin[to].layer});
      of_group[to] = k;
    }
    groups[static_cast<std::size_t>(k)].push_back({pin[a].p, pin[a].layer});
    of_group[a] = k;
  };
  for (const Link& q : kept_links) link(static_cast<std::size_t>(q.pin), static_cast<std::size_t>(q.to));  // `to` is linked before
  std::sort(far.begin(), far.end(), [](const RoutePin& a, const RoutePin& b) {
    return a.at.y != b.at.y ? a.at.y < b.at.y : a.at.x != b.at.x ? a.at.x < b.at.x : a.layer < b.layer;
  });
  while (!far.empty()) {
    Dbu d = std::numeric_limits<Dbu>::max();
    std::size_t f = 0, to = 0;
    for (std::size_t i = 0; i < far.size(); ++i)
      for (std::size_t k = 0; k < pin.size(); ++k) {
        const Dbu q = gap(far[i].at, pin[k].p);
        if (q >= d || !direct->joins(far[i], {pin[k].p, pin[k].layer, pin[k].gx, pin[k].gy})) continue;
        d = q, f = i, to = k;
      }
    if (d == std::numeric_limits<Dbu>::max()) break;
    pin.push_back({far[f].gx, far[f].gy, -1, -1, far[f].at, far[f].layer});
    of_group.push_back(-1);
    link(pin.size() - 1, to);
    far.erase(far.begin() + static_cast<std::ptrdiff_t>(f));
  }
  thread_local LocalRoute tree;
  for (std::size_t k = 0; k < used; ++k) {
    route_local(direct->tracks(group_layer[k]), groups[k], tree);
    add_low(tree, out);
  }
  join_trees(out);
}

}  // namespace

void route_local(const TrackMap& tracks, const ShortWires& direct, std::span<const RoutePin> pins, LocalRoute& out) {
  constexpr std::size_t kMost = 64;
  if (!direct.on() || pins.size() < 2 || pins.size() > kMost) return route_local(tracks, pins, out);
  // The shortest tree on the pins; its connections that may be direct are.
  thread_local std::vector<RoutePin> p, ports, group;
  p.assign(pins.begin(), pins.end());
  std::sort(p.begin(), p.end(), [](const RoutePin& a, const RoutePin& b) {
    return a.at.y != b.at.y ? a.at.y < b.at.y : a.at.x != b.at.x ? a.at.x < b.at.x : a.layer < b.layer;
  });
  const std::size_t n = p.size();
  struct Edge {
    Dbu d;
    bool up;  // not direct
    std::size_t a, b;
  };
  Edge tree[kMost];
  Edge to[kMost];
  bool in[kMost] = {};
  for (std::size_t i = 0; i < n; ++i) to[i] = {std::numeric_limits<Dbu>::max(), true, i, 0};
  std::size_t at = 0, edges = 0;
  in[0] = true;
  for (std::size_t k = 1; k < n; ++k) {
    std::size_t next = n;
    for (std::size_t i = 0; i < n; ++i) {
      if (in[i]) continue;
      const Dbu d = gap(p[i].at, p[at].at);
      const bool up = !direct.joins(p[i], p[at]);
      if (d < to[i].d || (d == to[i].d && up < to[i].up)) to[i] = {d, up, i, at};
      if (next == n || to[i].d < to[next].d || (to[i].d == to[next].d && to[i].up < to[next].up)) next = i;
    }
    tree[edges++] = to[next];
    in[at = next] = true;
  }
  std::sort(tree, tree + edges, [](const Edge& a, const Edge& b) { return a.d != b.d ? a.d < b.d : a.a != b.a ? a.a < b.a : a.b < b.b; });
  std::size_t root[kMost];
  // Per group: its lowest layer, and whether one tree there can join it: with
  // two pins above that layer, it could join these directly.
  int low_layer[kMost], high[kMost];
  bool mixed[kMost] = {};
  for (std::size_t i = 0; i < n; ++i) root[i] = i, low_layer[i] = p[i].layer, high[i] = 0;
  std::size_t groups = n;
  for (std::size_t e = 0; e < edges; ++e) {
    const std::size_t a = root[tree[e].a], b = root[tree[e].b];
    if (tree[e].up) continue;
    for (std::size_t i = 0; i < n; ++i)
      if (root[i] == b) root[i] = a;
    low_layer[a] = std::min(low_layer[a], low_layer[b]);
    --groups;
  }
  for (std::size_t i = 0; i < n; ++i) high[root[i]] += p[i].layer > low_layer[root[i]];
  for (std::size_t e = 0; e < edges; ++e)
    if (const std::size_t a = root[tree[e].a]; !tree[e].up && ShortWires::layer(p[tree[e].a], p[tree[e].b]) != low_layer[a]) mixed[a] = true;
  const auto one_tree = [&](std::size_t r) { return high[r] <= 1 && !mixed[r]; };
  if (groups == n) return route_local(tracks, pins, out);
  if (groups == 1 && one_tree(root[0])) return route_local(direct.tracks(low_layer[root[0]]), pins, out);
  // One pin of each group, the closest to another group, goes up.
  thread_local LocalRoute part;
  ports.clear();
  thread_local LocalRoute low;
  low.wires.clear();
  low.vias.clear();
  for (std::size_t r = 0; r < n; ++r) {
    if (root[r] != r) continue;
    group.clear();
    std::size_t port = r;
    Dbu d = std::numeric_limits<Dbu>::max();
    for (std::size_t i = 0; i < n; ++i) {
      if (root[i] != r) continue;
      group.push_back(p[i]);
      for (std::size_t k = 0; k < n; ++k)
        if (const Dbu q = gap(p[i].at, p[k].at); root[k] != r && q < d) d = q, port = i;
    }
    ports.push_back(p[port]);
    if (group.size() < 2) continue;
    if (one_tree(r)) {
      route_local(direct.tracks(low_layer[r]), group, part);
      add_low(part, low);
      continue;
    }
    // Else one by one.
    for (std::size_t e = 0; e < edges; ++e) {
      if (tree[e].up || root[tree[e].a] != r) continue;
      const RoutePin two[] = {p[tree[e].a], p[tree[e].b]};
      route_local(direct.tracks(ShortWires::layer(two[0], two[1])), two, part);
      add_low(part, low);
    }
  }
  route_local(tracks, ports, out);
  add_low(low, out);
  join_trees(out);
}

void route_pins(const BinGrid& grid, const TrackMap& tracks, std::span<const GcellRun> runs, std::span<const RoutePin> pins,
                const ShortWires& direct, std::uint32_t seed, LocalRoute& out) {
  thread_local PinRouter r;
  r.run(grid, tracks, runs, pins, direct, seed, out);
}

}  // namespace hermes
