#include "hermes/io/design_file.hpp"

#include <bit>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <functional>
#include <limits>

#include "codec.hpp"
#include "design_sections.hpp"
#include "hermes/db/design_access.hpp"
#include "hermes/io/common.hpp"
#include "hermes/log/log.hpp"
#include "hermes/par/parallel.hpp"

static_assert(std::endian::native == std::endian::little, "design files assume a little-endian host");
static_assert(sizeof(std::size_t) == 8, "design files assume 64-bit size_t");

namespace hermes::io {

namespace {

HERMES_LOG_CHANNEL(lg_hdb, "io.hdb");
using DA = hermes::detail::DesignAccess;
using namespace detail;

constexpr char kMagic[8] = {'H', 'E', 'R', 'M', 'E', 'S', 'D', 'B'};
constexpr std::size_t kHeaderBytes = 64;
constexpr std::size_t kTagBytes = 40;
constexpr std::size_t kAlign = 64;
constexpr std::uint64_t kRawChunk = std::uint64_t{1} << 63;  // chunk-table flag: stored unfiltered-uncompressed

enum Codec : std::uint8_t { kRaw = 0, kLz = 1 };

#pragma pack(push, 1)
struct Header {
  char magic[8];
  std::uint16_t major, minor;
  std::uint32_t header_bytes;
  std::uint64_t toc_offset, toc_bytes, toc_hash, file_bytes;
  std::uint32_t num_sections, flags;
  std::uint8_t reserved[8];
};
struct TocEntry {
  char tag[kTagBytes];
  std::uint32_t elem_size;
  std::uint8_t codec, filter;
  std::uint16_t version;
  std::uint64_t count, raw_bytes, offset, stored_bytes;
  std::uint32_t chunk_elems, num_chunks;
  std::uint64_t hash;
};
#pragma pack(pop)
static_assert(sizeof(Header) == kHeaderBytes);
static_assert(sizeof(TocEntry) == 96);

// --- Sections on the save side ---------------------------------------------

template <class T>
OutSection out_span(std::string tag, std::span<const T> v, std::uint8_t filter) {
  OutSection s;
  s.tag = std::move(tag);
  s.elem = sizeof(T);
  s.filter = filter;
  s.count = v.size();
  s.fill = [v](std::size_t lo, std::size_t hi, std::uint8_t* dst) {
    std::memcpy(dst, v.data() + lo, (hi - lo) * sizeof(T));
  };
  return s;
}

OutSection out_blob(std::string tag, std::vector<std::uint8_t> bytes) {
  auto owned = std::make_shared<std::vector<std::uint8_t>>(std::move(bytes));
  OutSection s;
  s.tag = std::move(tag);
  s.elem = 1;
  s.count = owned->size();
  s.fill = [owned](std::size_t lo, std::size_t hi, std::uint8_t* dst) {
    std::memcpy(dst, owned->data() + lo, hi - lo);
  };
  return s;
}

void add_names(std::vector<OutSection>& out, const std::string& prefix, const NameTable& t) {
  out.push_back(out_span<char>(prefix + ".chars", t.chars(), kNoFilter));
  out.push_back(out_span<std::size_t>(prefix + ".offsets", t.offsets(), kDelta | kShuffle));
}

// Small binary writer/reader for blobs (route grid).
struct BlobWriter {
  std::vector<std::uint8_t> b;
  template <class T>
  void put(T v) {
    const auto* p = reinterpret_cast<const std::uint8_t*>(&v);
    b.insert(b.end(), p, p + sizeof(T));
  }
  template <class T>
  void vec(const std::vector<T>& v) {
    put<std::uint64_t>(v.size());
    const auto* p = reinterpret_cast<const std::uint8_t*>(v.data());
    b.insert(b.end(), p, p + v.size() * sizeof(T));
  }
};
struct BlobReader {
  const std::uint8_t* p;
  std::size_t n, pos = 0;
  template <class T>
  T get() {
    if (pos + sizeof(T) > n) throw ParseError("design file: truncated blob");
    T v;
    std::memcpy(&v, p + pos, sizeof(T));
    pos += sizeof(T);
    return v;
  }
  template <class T>
  void vec(std::vector<T>& v) {
    const std::uint64_t k = get<std::uint64_t>();
    if (k > (n - pos) / sizeof(T)) throw ParseError("design file: truncated blob");
    v.resize(k);
    std::memcpy(v.data(), p + pos, k * sizeof(T));
    pos += k * sizeof(T);
  }
};

std::vector<std::uint8_t> route_blob(const RouteGrid& g) {
  BlobWriter w;
  w.put(g.nx);
  w.put(g.ny);
  w.put(g.num_layers);
  w.put(g.origin.x);
  w.put(g.origin.y);
  w.put(g.tile_w);
  w.put(g.tile_h);
  w.put(g.blockage_porosity);
  w.vec(g.vertical_capacity);
  w.vec(g.horizontal_capacity);
  w.vec(g.min_wire_width);
  w.vec(g.min_wire_spacing);
  w.vec(g.via_spacing);
  w.vec(g.pin_layer_cell);
  w.vec(g.pin_layer);
  w.vec(g.blockage_cell);
  w.vec(g.blockage_begin);
  w.vec(g.blockage_layers);
  w.vec(g.adjust_edges);
  w.vec(g.adjust_capacity);
  return std::move(w.b);
}

// Routing layers: count, then per layer: dir, pitch, width, spacing, name.
std::vector<std::uint8_t> layers_blob(std::span<const RoutingLayer> layers) {
  BlobWriter w;
  w.put<std::uint64_t>(layers.size());
  for (const RoutingLayer& l : layers) {
    w.put(static_cast<std::uint8_t>(l.dir));
    w.put(l.pitch);
    w.put(l.width);
    w.put(l.spacing);
    w.vec(std::vector<char>(l.name.begin(), l.name.end()));
  }
  return std::move(w.b);
}

std::vector<RoutingLayer> parse_layers_blob(const std::uint8_t* p, std::size_t n) {
  BlobReader r{p, n};
  const std::uint64_t k = r.get<std::uint64_t>();
  if (k > n) throw ParseError("design file: bad route.layers section");
  std::vector<RoutingLayer> out(k);
  for (RoutingLayer& l : out) {
    l.dir = r.get<std::uint8_t>() ? LayerDir::Vertical : LayerDir::Horizontal;
    l.pitch = r.get<Dbu>();
    l.width = r.get<Dbu>();
    l.spacing = r.get<Dbu>();
    std::vector<char> name;
    r.vec(name);
    l.name.assign(name.begin(), name.end());
  }
  return out;
}

// The rest of the routing layers (route.layers keeps its first format, so
// older versions still read it): count, then per layer: offset, RC.
std::vector<std::uint8_t> layer_rc_blob(std::span<const RoutingLayer> layers) {
  BlobWriter w;
  w.put<std::uint64_t>(layers.size());
  for (const RoutingLayer& l : layers) {
    w.put(l.offset);
    w.put(l.res_sq);
    w.put(l.cap_area);
    w.put(l.cap_edge);
  }
  return std::move(w.b);
}

void parse_layer_rc_blob(const std::uint8_t* p, std::size_t n, std::vector<RoutingLayer>& layers) {
  BlobReader r{p, n};
  if (r.get<std::uint64_t>() != layers.size()) throw ParseError("design file: bad route.layer_rc section");
  for (RoutingLayer& l : layers) {
    l.offset = r.get<Dbu>();
    l.res_sq = r.get<double>();
    l.cap_area = r.get<double>();
    l.cap_edge = r.get<double>();
  }
}

// End-of-line spacing and minimum area of each layer.
std::vector<std::uint8_t> layer_rules_blob(std::span<const RoutingLayer> layers) {
  BlobWriter w;
  w.put<std::uint64_t>(layers.size());
  for (const RoutingLayer& l : layers) {
    w.put(l.eol_spacing);
    w.put(l.min_area);
  }
  return std::move(w.b);
}

void parse_layer_rules_blob(const std::uint8_t* p, std::size_t n, std::vector<RoutingLayer>& layers) {
  BlobReader r{p, n};
  if (r.get<std::uint64_t>() != layers.size()) throw ParseError("design file: bad route.layer_rules section");
  for (RoutingLayer& l : layers) {
    l.eol_spacing = r.get<Dbu>();
    l.min_area = r.get<double>();
  }
}

// Per layer: what reserves it (RoutingLayer::reserved), as length and text.
std::vector<std::uint8_t> layer_reserved_blob(std::span<const RoutingLayer> layers) {
  BlobWriter w;
  w.put<std::uint64_t>(layers.size());
  for (const RoutingLayer& l : layers) {
    w.put<std::uint64_t>(l.reserved.size());
    for (char c : l.reserved) w.put(c);
  }
  return std::move(w.b);
}

void parse_layer_reserved_blob(const std::uint8_t* p, std::size_t n, std::vector<RoutingLayer>& layers) {
  BlobReader r{p, n};
  if (r.get<std::uint64_t>() != layers.size()) throw ParseError("design file: bad route.layer_reserved section");
  for (RoutingLayer& l : layers) {
    const auto len = r.get<std::uint64_t>();
    if (len > n) throw ParseError("design file: bad route.layer_reserved section");
    for (std::uint64_t i = 0; i < len; ++i) l.reserved += r.get<char>();
  }
}

// Per layer: RoutingLayer::right_way_only.
std::vector<std::uint8_t> layer_right_way_blob(std::span<const RoutingLayer> layers) {
  BlobWriter w;
  w.put<std::uint64_t>(layers.size());
  for (const RoutingLayer& l : layers) w.put(static_cast<std::uint8_t>(l.right_way_only));
  return std::move(w.b);
}

void parse_layer_right_way_blob(const std::uint8_t* p, std::size_t n, std::vector<RoutingLayer>& layers) {
  BlobReader r{p, n};
  if (r.get<std::uint64_t>() != layers.size()) throw ParseError("design file: bad route.layer_right_way section");
  for (RoutingLayer& l : layers) l.right_way_only = r.get<std::uint8_t>() != 0;
}

// Tracks: count, then per grid: layer, direction, start, step, count.
std::vector<std::uint8_t> tracks_blob(std::span<const TrackGrid> tracks) {
  BlobWriter w;
  w.put<std::uint64_t>(tracks.size());
  for (const TrackGrid& t : tracks) {
    w.put(t.layer);
    w.put(static_cast<std::uint8_t>(t.dir));
    w.put(t.start);
    w.put(t.step);
    w.put(t.count);
  }
  return std::move(w.b);
}

std::vector<TrackGrid> parse_tracks_blob(const std::uint8_t* p, std::size_t n, std::size_t num_layers) {
  BlobReader r{p, n};
  const std::uint64_t k = r.get<std::uint64_t>();
  if (k > n) throw ParseError("design file: bad route.tracks section");
  std::vector<TrackGrid> out(k);
  for (TrackGrid& t : out) {
    t.layer = r.get<std::int32_t>();
    t.dir = r.get<std::uint8_t>() ? LayerDir::Vertical : LayerDir::Horizontal;
    t.start = r.get<Dbu>();
    t.step = r.get<Dbu>();
    t.count = r.get<std::int64_t>();
    if (t.layer < 0 || static_cast<std::size_t>(t.layer) >= num_layers || t.step <= 0)
      throw ParseError("design file: bad route.tracks section");
  }
  return out;
}

// Non-default rules: count, then per rule: from_lef, widths, spacings, name.
std::vector<std::uint8_t> rules_blob(std::span<const RouteRule> rules) {
  BlobWriter w;
  w.put<std::uint64_t>(rules.size());
  for (const RouteRule& r : rules) {
    w.put(static_cast<std::uint8_t>(r.from_lef));
    w.vec(r.width);
    w.vec(r.spacing);
    w.vec(std::vector<char>(r.name.begin(), r.name.end()));
  }
  return std::move(w.b);
}

std::vector<RouteRule> parse_rules_blob(const std::uint8_t* p, std::size_t n) {
  BlobReader r{p, n};
  const std::uint64_t k = r.get<std::uint64_t>();
  if (k > n) throw ParseError("design file: bad route.rules section");
  std::vector<RouteRule> out(k);
  for (RouteRule& u : out) {
    u.from_lef = r.get<std::uint8_t>() != 0;
    r.vec(u.width);
    r.vec(u.spacing);
    std::vector<char> name;
    r.vec(name);
    u.name.assign(name.begin(), name.end());
  }
  return out;
}

// Cell edge rules: classes, gaps (min, flags, forbidden), then the class of
// each master's left and right edge.
std::vector<std::uint8_t> edge_rules_blob(const CellEdgeRules& e) {
  BlobWriter w;
  w.put(e.num_classes);
  for (const CellEdgeRules::Gap& g : e.gaps) {
    w.put(g.min);
    w.put(static_cast<std::uint8_t>(g.abut_ok));
    w.put(g.forbidden);
  }
  w.vec(e.left);
  w.vec(e.right);
  return std::move(w.b);
}

CellEdgeRules parse_edge_rules_blob(const std::uint8_t* p, std::size_t n) {
  BlobReader r{p, n};
  CellEdgeRules e;
  e.num_classes = r.get<std::int32_t>();
  const auto k = static_cast<std::size_t>(std::max(0, e.num_classes));
  if (k > n || k * k > n) throw ParseError("design file: bad cell.edge_rules section");
  e.gaps.resize(k * k);
  for (CellEdgeRules::Gap& g : e.gaps) {
    g.min = r.get<Dbu>();
    g.abut_ok = r.get<std::uint8_t>() != 0;
    g.forbidden = r.get<Dbu>();
  }
  r.vec(e.left);
  r.vec(e.right);
  return e;
}

// Power/ground: nets, via types and spacing tables in one blob; the shapes
// themselves are the column sections pg.wire.* and pg.via.*.
// The via types here are only for hermes versions before via.types.
std::vector<std::uint8_t> pg_blob(const PgNetwork& pg, const ViaTypes* types) {
  BlobWriter w;
  const auto text = [&](const std::string& s) { w.vec(std::vector<char>(s.begin(), s.end())); };
  w.put<std::uint64_t>(pg.nets.size());
  for (const auto& n : pg.nets) {
    w.put(static_cast<std::uint8_t>(n.use));
    text(n.name);
  }
  const auto all = types ? types->all() : std::span<const ViaType>();
  w.put<std::uint64_t>(all.size());
  for (const ViaType& v : all) {
    text(v.name);
    w.put<std::uint64_t>(v.pads.size());
    for (const auto& p : v.pads) {
      w.put(p.layer);
      w.put(p.box.xlo);
      w.put(p.box.ylo);
      w.put(p.box.xhi);
      w.put(p.box.yhi);
    }
  }
  w.put<std::uint64_t>(pg.spacing.size());
  for (const auto& t : pg.spacing) {
    w.vec(t.widths);
    w.vec(t.lengths);
    w.vec(t.spacing);
  }
  return std::move(w.b);
}

/// `types`: the via types of a file without a section of their own.
PgNetwork parse_pg_blob(const std::uint8_t* p, std::size_t n, ViaTypes& types) {
  BlobReader r{p, n};
  PgNetwork pg;
  const auto count = [&] {
    const std::uint64_t k = r.get<std::uint64_t>();
    if (k > n) throw ParseError("design file: bad pg.info section");
    return static_cast<std::size_t>(k);
  };
  const auto text = [&](std::string& s) {
    std::vector<char> v;
    r.vec(v);
    s.assign(v.begin(), v.end());
  };
  pg.nets.resize(count());
  for (auto& u : pg.nets) {
    u.use = static_cast<PgNetwork::Use>(std::min<int>(r.get<std::uint8_t>(), 2));
    text(u.name);
  }
  for (std::size_t k = count(); k > 0; --k) {
    ViaType v;
    text(v.name);
    v.pads.resize(count());
    for (auto& q : v.pads) {
      q.layer = r.get<std::int32_t>();
      q.box.xlo = r.get<Dbu>();
      q.box.ylo = r.get<Dbu>();
      q.box.xhi = r.get<Dbu>();
      q.box.yhi = r.get<Dbu>();
    }
    types.add(std::move(v));
  }
  pg.spacing.resize(count());
  for (auto& t : pg.spacing) {
    r.vec(t.widths);
    r.vec(t.lengths);
    r.vec(t.spacing);
  }
  return pg;
}

// Via types: version, cut layers, then the types.
constexpr std::uint32_t kViaTypesVersion = 1;

std::vector<std::uint8_t> via_types_blob(const ViaTypes& types) {
  BlobWriter w;
  const auto text = [&](const std::string& s) { w.vec(std::vector<char>(s.begin(), s.end())); };
  w.put(kViaTypesVersion);
  w.put<std::uint64_t>(types.cut_layers().size());
  for (const CutLayer& c : types.cut_layers()) {
    text(c.name);
    w.put(c.below);
    w.put(c.above);
    w.put(c.resistance);
  }
  w.put<std::uint64_t>(types.size());
  for (const ViaType& t : types.all()) {
    text(t.name);
    w.put(static_cast<std::uint8_t>(t.source));
    w.put(static_cast<std::uint8_t>(t.orient));
    w.put(static_cast<std::uint8_t>(t.is_default));
    w.put(t.cut_layer);
    w.put(t.resistance);
    text(t.rule);
    w.vec(t.cuts);
    w.put<std::uint64_t>(t.pads.size());
    for (const ViaType::Pad& p : t.pads) {
      w.put(p.layer);
      w.put(p.box);
    }
  }
  return std::move(w.b);
}

ViaTypes parse_via_types_blob(const std::uint8_t* p, std::size_t n) {
  BlobReader r{p, n};
  const auto count = [&] {
    const std::uint64_t k = r.get<std::uint64_t>();
    if (k > n) throw ParseError("design file: bad via.types section");
    return static_cast<std::size_t>(k);
  };
  const auto text = [&] {
    std::vector<char> v;
    r.vec(v);
    return std::string(v.begin(), v.end());
  };
  if (r.get<std::uint32_t>() != kViaTypesVersion) throw ParseError("design file: via types of a newer hermes");
  ViaTypes out;
  std::vector<CutLayer> cuts(count());
  for (CutLayer& c : cuts) {
    c.name = text();
    c.below = r.get<std::int32_t>();
    c.above = r.get<std::int32_t>();
    c.resistance = r.get<double>();
  }
  out.set_cut_layers(std::move(cuts));
  for (std::size_t k = count(); k > 0; --k) {
    ViaType t;
    t.name = text();
    t.source = static_cast<ViaSource>(std::min<int>(r.get<std::uint8_t>(), static_cast<int>(ViaSource::Generated)));
    t.orient = static_cast<Orient>(r.get<std::uint8_t>() & 7);
    t.is_default = r.get<std::uint8_t>() != 0;
    t.cut_layer = r.get<std::int32_t>();
    t.resistance = r.get<double>();
    t.rule = text();
    r.vec(t.cuts);
    t.pads.resize(count());
    for (ViaType::Pad& q : t.pads) {
      q.layer = r.get<std::int32_t>();
      q.box = r.get<Rect>();
    }
    out.add(std::move(t));
  }
  return out;
}

// Rules for vias: version, grid, rules per cut layer (in the order of
// via.types), VIARULEs, then the width rules of the routing layers. Written
// and read by the same function, so the two cannot differ.
constexpr std::uint32_t kViaRulesVersion = 1;

struct ViaRuleWriter {
  BlobWriter w;
  template <class T>
  void operator()(const T& v) { w.put(v); }
  void text(const std::string& s) { w.vec(std::vector<char>(s.begin(), s.end())); }
  template <class T, class F>
  void list(const std::vector<T>& v, F&& f) {
    w.put<std::uint64_t>(v.size());
    for (const T& x : v) f(x);
  }
};

struct ViaRuleReader {
  BlobReader r;
  template <class T>
  void operator()(T& v) {
    if constexpr (std::is_same_v<T, bool>) v = r.get<std::uint8_t>() != 0;
    else v = r.get<T>();
  }
  void text(std::string& s) {
    std::vector<char> v;
    r.vec(v);
    s.assign(v.begin(), v.end());
  }
  template <class T, class F>
  void list(std::vector<T>& v, F&& f) {
    const std::uint64_t k = r.get<std::uint64_t>();
    if (k > r.n) throw ParseError("design file: bad via.rules section");
    v.resize(k);
    for (T& x : v) f(x);
  }
};

template <class IO, class Rules>
void cut_rules_io(IO& io, Rules& r) {
  io(r.width);
  io.list(r.classes, [&](auto& c) { io.text(c.name), io(c.width), io(c.length), io(c.cuts), io(c.turn); });
  io.list(r.spacings, [&](auto& s) { io(s.spacing), io(s.centers), io(s.between), io(s.adjacent), io(s.within), io(s.min_area); });
  io.list(r.tables, [&](auto& t) {
    const auto key = [&](auto& k) { io(k.cut_class), io(k.edge); };
    const auto value = [&](auto& v) { io(v); };
    io(t.between), io(t.centers), io(t.prl);
    io.list(t.cols, key), io.list(t.rows, key);
    io.list(t.apart, value), io.list(t.facing, value);
  });
  io.list(r.enclosures, [&](auto& e) {
    io(e.kind), io(e.cut_class), io(e.below), io(e.above), io(e.a), io(e.b), io(e.eol_width), io(e.min_width), io(e.min_length);
  });
  io.list(r.line_ends, [&](auto& e) { io(e.cut_class), io(e.below), io(e.above), io(e.width), io(e.reach); });
  io.list(r.not_applied, [&](auto& n) { io.text(n); });
}

template <class IO, class Rule>
void via_rule_io(IO& io, Rule& r) {
  io.text(r.name), io(r.is_default), io(r.cut_layer), io(r.cut), io(r.pitch_x), io(r.pitch_y);
  for (auto& m : r.metal) io(m.layer), io(m.a), io(m.b), io(m.min_width), io(m.max_width);
}

template <class IO, class Layer>
void metal_rules_io(IO& io, Layer& l) {
  const auto value = [&](auto& v) { io(v); };
  io(l.min_width), io(l.max_width);
  io.list(l.width_table, value), io.list(l.wrong_way_width_table, value);
  io.list(l.min_cuts, [&](auto& m) { io(m.cuts), io(m.width), io(m.from_below), io(m.from_above); });
}

std::vector<std::uint8_t> via_rules_blob(const ViaTypes& types, std::span<const RoutingLayer> layers) {
  ViaRuleWriter io;
  io(kViaRulesVersion);
  io(types.grid());
  io(static_cast<std::uint64_t>(types.cut_layers().size()));
  for (const CutLayer& c : types.cut_layers()) cut_rules_io(io, c.rules);
  io.list(std::vector<ViaRule>(types.rules().begin(), types.rules().end()), [&](const ViaRule& r) { via_rule_io(io, r); });
  io(static_cast<std::uint64_t>(layers.size()));
  for (const RoutingLayer& l : layers) metal_rules_io(io, l);
  return std::move(io.w.b);
}

/// A section of a newer hermes is skipped: the file then has no rules.
void parse_via_rules_blob(const std::uint8_t* p, std::size_t n, ViaTypes& types, std::vector<RoutingLayer>& layers) {
  ViaRuleReader io{{p, n}};
  if (io.r.get<std::uint32_t>() != kViaRulesVersion) return;
  types.set_grid(io.r.get<Dbu>());
  std::vector<CutLayer> cuts(types.cut_layers().begin(), types.cut_layers().end());
  const auto same = [&](std::size_t k) {
    if (io.r.get<std::uint64_t>() != k) throw ParseError("design file: bad via.rules section");
  };
  same(cuts.size());
  for (CutLayer& c : cuts) cut_rules_io(io, c.rules);
  types.set_cut_layers(std::move(cuts));
  std::vector<ViaRule> rules;
  io.list(rules, [&](ViaRule& r) { via_rule_io(io, r); });
  types.set_rules(std::move(rules));
  same(layers.size());
  for (RoutingLayer& l : layers) metal_rules_io(io, l);
}

std::vector<std::uint8_t> master_shapes_blob(const MasterShapes& m) {
  BlobWriter w;
  w.put<std::uint64_t>(m.masters.size());
  for (const auto& x : m.masters) {
    w.put(x.begin);
    w.put(x.end);
    w.put(x.width);
    w.put(x.height);
    w.put(static_cast<std::uint8_t>(x.has_obs));
  }
  w.put<std::uint64_t>(m.shapes.size());
  for (const auto& s : m.shapes) {
    w.put(s.box.xlo);
    w.put(s.box.ylo);
    w.put(s.box.xhi);
    w.put(s.box.yhi);
    w.put(s.layer);
    w.put(s.rule_width);
    w.put(s.spacing);
  }
  w.put<std::uint64_t>(m.spacing.size());
  for (const auto& t : m.spacing) {
    w.vec(t.widths);
    w.vec(t.lengths);
    w.vec(t.spacing);
  }
  // At the end: files from before obs_end was kept stop here.
  for (const auto& x : m.masters) w.put(x.obs_end);
  return std::move(w.b);
}

std::vector<std::uint8_t> library_blob(const CellLibrary& l) {
  BlobWriter w;
  w.put<std::uint64_t>(l.masters.size());
  for (const auto& m : l.masters) {
    w.put(m.begin);
    w.put(m.end);
    w.put(m.width);
    w.put(m.height);
  }
  w.put<std::uint64_t>(l.pins.size());
  for (const auto& p : l.pins) {
    w.put(p.name);
    w.put(static_cast<std::uint8_t>(p.dir));
    for (std::size_t s = 0; s < 4; ++s) {
      w.put(p.at[s].x);
      w.put(p.at[s].y);
      w.put(p.shape[s]);
    }
  }
  return std::move(w.b);
}

CellLibrary parse_library_blob(const std::uint8_t* p, std::size_t n) {
  BlobReader r{p, n};
  CellLibrary l;
  const auto count = [&] {
    const std::uint64_t k = r.get<std::uint64_t>();
    if (k > n) throw ParseError("design file: bad cell.library section");
    return static_cast<std::size_t>(k);
  };
  l.masters.resize(count());
  for (auto& m : l.masters) {
    m.begin = r.get<std::uint32_t>();
    m.end = r.get<std::uint32_t>();
    m.width = r.get<Dbu>();
    m.height = r.get<Dbu>();
  }
  l.pins.resize(count());
  for (auto& q : l.pins) {
    q.name = r.get<Id>();
    q.dir = static_cast<PinDir>(r.get<std::uint8_t>());
    for (std::size_t s = 0; s < 4; ++s) {
      q.at[s].x = r.get<Dbu>();
      q.at[s].y = r.get<Dbu>();
      q.shape[s] = r.get<std::int32_t>();
    }
  }
  return l;
}

MasterShapes parse_master_shapes_blob(const std::uint8_t* p, std::size_t n) {
  BlobReader r{p, n};
  MasterShapes m;
  const auto count = [&] {
    const std::uint64_t k = r.get<std::uint64_t>();
    if (k > n) throw ParseError("design file: bad cell.master_shapes section");
    return static_cast<std::size_t>(k);
  };
  m.masters.resize(count());
  for (auto& x : m.masters) {
    x.begin = r.get<std::uint32_t>();
    x.end = r.get<std::uint32_t>();
    x.width = r.get<Dbu>();
    x.height = r.get<Dbu>();
    x.has_obs = r.get<std::uint8_t>() != 0;
  }
  m.shapes.resize(count());
  for (auto& s : m.shapes) {
    s.box.xlo = r.get<Dbu>();
    s.box.ylo = r.get<Dbu>();
    s.box.xhi = r.get<Dbu>();
    s.box.yhi = r.get<Dbu>();
    s.layer = r.get<std::int32_t>();
    s.rule_width = r.get<Dbu>();
    s.spacing = r.get<Dbu>();
  }
  m.spacing.resize(count());
  for (auto& t : m.spacing) {
    r.vec(t.widths);
    r.vec(t.lengths);
    r.vec(t.spacing);
  }
  if (r.pos < n) {
    for (auto& x : m.masters) x.obs_end = r.get<std::uint32_t>();
  } else {  // An older file: only obstructions have a rule of their own (USEMINSPACING OBS ON).
    for (auto& x : m.masters) {
      x.obs_end = x.begin;
      while (x.obs_end < x.end && x.end <= m.shapes.size() &&
             (m.shapes[x.obs_end].rule_width >= 0 || m.shapes[x.obs_end].spacing >= 0))
        ++x.obs_end;
    }
  }
  return m;
}

RouteGrid parse_route_blob(const std::uint8_t* p, std::size_t n) {
  BlobReader r{p, n};
  RouteGrid g;
  g.nx = r.get<std::int32_t>();
  g.ny = r.get<std::int32_t>();
  g.num_layers = r.get<std::int32_t>();
  g.origin.x = r.get<Dbu>();
  g.origin.y = r.get<Dbu>();
  g.tile_w = r.get<Dbu>();
  g.tile_h = r.get<Dbu>();
  g.blockage_porosity = r.get<double>();
  r.vec(g.vertical_capacity);
  r.vec(g.horizontal_capacity);
  r.vec(g.min_wire_width);
  r.vec(g.min_wire_spacing);
  r.vec(g.via_spacing);
  r.vec(g.pin_layer_cell);
  r.vec(g.pin_layer);
  r.vec(g.blockage_cell);
  r.vec(g.blockage_begin);
  r.vec(g.blockage_layers);
  r.vec(g.adjust_edges);
  r.vec(g.adjust_capacity);
  return g;
}

std::string meta_text(const Design& d, const SaveOptions& o, const DesignCounts& n) {
  std::string m;
  auto kv = [&](std::string_view k, const std::string& v) {
    m += k;
    m += '=';
    for (char c : v) m += (c == '\n' || c == '\r') ? ' ' : c;
    m += '\n';
  };
  kv("writer", "hermes 0.1.0");
  kv("created", std::to_string(std::time(nullptr)));
  kv("name", d.name());
  kv("num_cells", std::to_string(n.cells));
  kv("num_nets", std::to_string(n.nets));
  kv("num_pins", std::to_string(n.pins));
  kv("num_rows", std::to_string(d.rows().size()));
  const Rect& r = d.die();
  kv("die", std::to_string(r.xlo) + " " + std::to_string(r.ylo) + " " + std::to_string(r.xhi) + " " +
                std::to_string(r.yhi));
  kv("row_height", std::to_string(d.row_height()));
  std::string dbu;
  put_double(dbu, d.dbu_per_micron());
  kv("dbu_per_micron", dbu);
  if (!o.note.empty()) kv("note", o.note);
  return m;
}

std::map<std::string, std::string> parse_meta(std::string_view t) {
  std::map<std::string, std::string> m;
  while (!t.empty()) {
    const std::size_t nl = t.find('\n');
    const std::string_view line = t.substr(0, nl);
    const std::size_t eq = line.find('=');
    if (eq != std::string_view::npos) m[std::string(line.substr(0, eq))] = std::string(line.substr(eq + 1));
    if (nl == std::string_view::npos) break;
    t.remove_prefix(nl + 1);
  }
  return m;
}

}  // namespace

std::vector<std::uint8_t> detail::meta_section(const Design& d, const SaveOptions& o, const DesignCounts& n) {
  const std::string m = meta_text(d, o, n);
  return {m.begin(), m.end()};
}

namespace {
// The wires of nets. Bit fields are written as numbers whose bits are fixed
// here, whatever the compiler makes of the struct.
constexpr int kWireLayerShift = 24;
constexpr std::uint32_t kWireSpecial = 1u << 23, kWireOwnRule = 1u << 31;
std::uint32_t wire_bits(const PackedWire& w) {
  return w.length | (w.special ? kWireSpecial : 0u) | (w.layer << kWireLayerShift) | (w.own_rule ? kWireOwnRule : 0u);
}
constexpr std::size_t kOddColumns = 4, kPatchColumns = 6;

void add_wires(std::vector<OutSection>& s, const StoredWires& wires) {
  const StoredWires::Data& w = wires.data();
  BlobWriter info;
  info.vec(std::vector<std::int64_t>{w.from.x, w.from.y});
  std::vector<std::uint8_t> vertical(w.vertical.size());
  for (std::size_t l = 0; l < vertical.size(); ++l) vertical[l] = w.vertical[l];
  info.vec(vertical);
  s.push_back(out_blob("wires.info", std::move(info.b)));
  const auto& n = w.nets;
  s.push_back(out_col<Id>("wires.net", n.size(), kDelta | kShuffle, [&n](std::size_t i) { return n[i].net; }));
  s.push_back(out_col<std::uint32_t>("wires.net.wire", n.size(), kDelta | kShuffle, [&n](std::size_t i) { return n[i].wire; }));
  s.push_back(out_col<std::uint32_t>("wires.net.via", n.size(), kDelta | kShuffle, [&n](std::size_t i) { return n[i].via; }));
  s.push_back(out_col<std::int32_t>("wires.wire.x", w.wires.size(), kDelta | kShuffle, [&w](std::size_t i) { return w.wires[i].x; }));
  s.push_back(out_col<std::int32_t>("wires.wire.y", w.wires.size(), kDelta | kShuffle, [&w](std::size_t i) { return w.wires[i].y; }));
  s.push_back(out_col<std::uint32_t>("wires.wire.bits", w.wires.size(), kShuffle, [&w](std::size_t i) { return wire_bits(w.wires[i]); }));
  s.push_back(out_col<std::uint8_t>("wires.wire.mark", w.wires.size(), kNoFilter, [&w](std::size_t i) {
    const StoredWires::Mark m = w.wire_marks[i];
    return static_cast<std::uint8_t>(m.status | (m.lo << 4) | (m.hi << 6));
  }));
  s.push_back(out_col<std::int32_t>("wires.via.x", w.vias.size(), kDelta | kShuffle, [&w](std::size_t i) { return w.vias[i].x; }));
  s.push_back(out_col<std::int32_t>("wires.via.y", w.vias.size(), kDelta | kShuffle, [&w](std::size_t i) { return w.vias[i].y; }));
  s.push_back(out_col<std::uint32_t>("wires.via.bits", w.vias.size(), kShuffle, [&w](std::size_t i) { return w.vias[i].lo | (w.vias[i].hi << kLayerBits) | (w.vias[i].type_code << (2 * kLayerBits)); }));
  s.push_back(out_span<WireStatus>("wires.via.status", w.via_status, kNoFilter));
  // Most designs have none of these.
  if (!w.patches.empty()) {
    s.push_back(out_col<std::uint32_t>("wires.net.patch", n.size(), kDelta | kShuffle, [&n](std::size_t i) { return n[i].patch; }));
    s.push_back(out_col<std::int32_t>("wires.patch.box", kPatchColumns * w.patches.size(), kShuffle, [&w](std::size_t i) {
      const WirePatch& p = w.patches[i / kPatchColumns];
      return std::array<std::int32_t, kPatchColumns>{p.x, p.y, p.xlo, p.ylo, p.xhi, p.yhi}[i % kPatchColumns];
    }));
    s.push_back(out_col<std::uint8_t>("wires.patch.layer", w.patches.size(), kNoFilter, [&w](std::size_t i) { return w.patches[i].layer; }));
    s.push_back(out_col<std::uint8_t>("wires.patch.status", w.patches.size(), kNoFilter, [&w](std::size_t i) { return static_cast<std::uint8_t>(w.patches[i].status); }));
  }
  if (!w.odd.empty())
    s.push_back(out_col<std::int32_t>("wires.odd", kOddColumns * w.odd.size(), kShuffle, [&w](std::size_t i) {
      const StoredWires::Odd& o = w.odd[i / kOddColumns];
      return std::array<std::int32_t, kOddColumns>{static_cast<std::int32_t>(o.wire), o.form.beyond_lo, o.form.beyond_hi, o.form.rule}[i % kOddColumns];
    }));
}
}  // namespace

std::vector<OutSection> detail::design_sections(const Design& d, const SaveOptions& o) {
  std::vector<OutSection> s;
  s.push_back(out_blob("meta", meta_section(d, o, {d.num_cells(), d.num_nets(), d.num_pins()})));
  const std::span<const Cell> cells = d.cells();
  const std::size_t nc = cells.size();
  s.push_back(out_col<Dbu>("cell.x", nc, kShuffle, [cells](std::size_t i) { return cells[i].loc.x; }));
  s.push_back(out_col<Dbu>("cell.y", nc, kShuffle, [cells](std::size_t i) { return cells[i].loc.y; }));
  s.push_back(out_col<Dbu>("cell.w", nc, kShuffle, [cells](std::size_t i) { return cells[i].width; }));
  s.push_back(out_col<Dbu>("cell.h", nc, kShuffle, [cells](std::size_t i) { return cells[i].height; }));
  s.push_back(out_col<std::uint8_t>("cell.flags", nc, kNoFilter, [cells](std::size_t i) { return cell_flags(cells[i]); }));
  const std::span<const Net> nets = d.nets();
  s.push_back(out_col<double>("net.weight", nets.size(), kShuffle, [nets](std::size_t i) { return nets[i].weight; }));
  s.push_back(out_col<std::uint8_t>("net.flags", nets.size(), kNoFilter,
                                    [nets](std::size_t i) { return static_cast<std::uint8_t>(nets[i].removed); }));
  const std::span<const Pin> pins = d.pins();
  const std::size_t np = pins.size();
  s.push_back(out_col<Id>("pin.cell", np, kDelta | kShuffle, [pins](std::size_t i) { return pins[i].cell; }));
  s.push_back(out_col<Id>("pin.net", np, kDelta | kShuffle, [pins](std::size_t i) { return pins[i].net; }));
  s.push_back(out_col<Dbu>("pin.dx", np, kShuffle, [pins](std::size_t i) { return pins[i].offset.x; }));
  s.push_back(out_col<Dbu>("pin.dy", np, kShuffle, [pins](std::size_t i) { return pins[i].offset.y; }));
  s.push_back(out_col<std::uint8_t>("pin.dir", np, kNoFilter,
                                    [pins](std::size_t i) { return static_cast<std::uint8_t>(pins[i].dir); }));
  if (const PinShapes* ps = d.pin_shapes().get()) {  // only designs with LEF pins
    s.push_back(out_col<std::int32_t>("pin.shape", np, kShuffle, [pins](std::size_t i) { return pins[i].shape; }));
    s.push_back(out_span<std::uint32_t>("pin.shape.begin", std::span<const std::uint32_t>(ps->begin), kDelta | kShuffle));
    static_assert(sizeof(PinShapes::Box) == 5 * sizeof(std::int32_t));
    const std::span<const PinShapes::Box> b = ps->boxes;
    s.push_back(out_col<std::int32_t>("pin.shape.box", b.size() * 5, kShuffle, [b](std::size_t i) {
      const PinShapes::Box& q = b[i / 5];
      const std::int32_t v[5] = {q.xlo, q.ylo, q.xhi, q.yhi, q.layer};
      return v[i % 5];
    }));
  }
  s.push_back(out_span<Id>("pin.name", d.pin_name_ids(), kShuffle));
  // Connectivity pools: list sizes + items in list order (holes dropped).
  auto add_pool = [&](const std::string& tag, const IdListPool& pool) {
    const auto ranges = pool.ranges();
    const auto raw = pool.raw_data();
    s.push_back(out_col<std::uint32_t>(tag + ".sizes", ranges.size(), kShuffle,
                                       [ranges](std::size_t i) { return ranges[i].size; }));
    if (pool.wasted_slots() == 0 && raw.size() == pool.num_items()) {
      bool packed = true;  // Ranges in order and contiguous: copy as is.
      std::uint64_t pos = 0;
      for (const auto& r : ranges) {
        if (r.begin != pos) {
          packed = false;
          break;
        }
        pos += r.size;
      }
      if (packed) {
        s.push_back(out_span<Id>(tag + ".data", raw, kDelta | kShuffle));
        return;
      }
    }
    auto flat = std::make_shared<std::vector<Id>>();
    flat->reserve(pool.num_items());
    for (std::size_t l = 0; l < ranges.size(); ++l) {
      const auto li = pool.list(static_cast<Id>(l));
      flat->insert(flat->end(), li.begin(), li.end());
    }
    OutSection o2 = out_span<Id>(tag + ".data", std::span<const Id>(*flat), kDelta | kShuffle);
    auto fill = o2.fill;
    o2.fill = [flat, fill](std::size_t lo, std::size_t hi, std::uint8_t* dst) { fill(lo, hi, dst); };
    s.push_back(std::move(o2));
  };
  add_pool("net_pins", d.net_pin_pool());
  add_pool("cell_pins", d.cell_pin_pool());
  s.push_back(out_span<Id>("io_pins", d.io_pins(), kDelta | kShuffle));
  add_names(s, "names.cell", d.cell_names());
  add_names(s, "names.net", d.net_names());
  add_names(s, "names.pin", d.pin_names());
  add_names(s, "names.master", d.master_names());
  add_names(s, "names.site", d.site_names());
  s.push_back(out_span<Id>("cell.master", d.cell_master_ids(), kShuffle));
  const std::span<const Row> rows = d.rows();
  const std::size_t nr = rows.size();
  s.push_back(out_col<Dbu>("row.x", nr, kShuffle, [rows](std::size_t i) { return rows[i].origin.x; }));
  s.push_back(out_col<Dbu>("row.y", nr, kDelta | kShuffle, [rows](std::size_t i) { return rows[i].origin.y; }));
  s.push_back(out_col<Dbu>("row.site_w", nr, kShuffle, [rows](std::size_t i) { return rows[i].site_width; }));
  s.push_back(out_col<Dbu>("row.site_h", nr, kShuffle, [rows](std::size_t i) { return rows[i].site_height; }));
  s.push_back(out_col<Dbu>("row.step", nr, kShuffle, [rows](std::size_t i) { return rows[i].site_step; }));
  s.push_back(out_col<std::int32_t>("row.num_sites", nr, kShuffle, [rows](std::size_t i) { return rows[i].num_sites; }));
  s.push_back(out_col<std::uint8_t>("row.orient", nr, kNoFilter,
                                    [rows](std::size_t i) { return static_cast<std::uint8_t>(rows[i].orient); }));
  s.push_back(out_col<Id>("row.site", nr, kShuffle, [rows](std::size_t i) { return rows[i].site; }));
  if (!d.route_grid().empty()) s.push_back(out_blob("route.grid", route_blob(d.route_grid())));
  if (!d.routing_layers().empty()) {
    s.push_back(out_blob("route.layers", layers_blob(d.routing_layers())));
    s.push_back(out_blob("route.layer_rc", layer_rc_blob(d.routing_layers())));
    s.push_back(out_blob("route.layer_rules", layer_rules_blob(d.routing_layers())));
    if (std::any_of(d.routing_layers().begin(), d.routing_layers().end(), [](const RoutingLayer& l) { return !l.reserved.empty(); }))
      s.push_back(out_blob("route.layer_reserved", layer_reserved_blob(d.routing_layers())));
    if (std::any_of(d.routing_layers().begin(), d.routing_layers().end(), [](const RoutingLayer& l) { return l.right_way_only; }))
      s.push_back(out_blob("route.layer_right_way", layer_right_way_blob(d.routing_layers())));
  }
  if (!d.tracks().empty()) s.push_back(out_blob("route.tracks", tracks_blob(d.tracks())));
  if (!d.soft_blockages().empty()) {
    BlobWriter w;
    w.vec(std::vector<Rect>(d.soft_blockages().begin(), d.soft_blockages().end()));
    s.push_back(out_blob("place.soft_blockages", std::move(w.b)));
  }
  if (!d.routing_blockages().empty()) {
    std::vector<Rect> boxes;
    std::vector<std::int64_t> rules;  // layer, rule width, spacing
    for (const RoutingBlockage& b : d.routing_blockages()) {
      boxes.push_back(b.box);
      rules.insert(rules.end(), {b.layer, b.rule_width, b.spacing});
    }
    BlobWriter w;
    w.vec(boxes);
    w.vec(rules);
    s.push_back(out_blob("route.blockages", std::move(w.b)));
  }
  if (!d.hard_blockages().empty()) {
    BlobWriter w;
    w.vec(std::vector<Rect>(d.hard_blockages().begin(), d.hard_blockages().end()));
    s.push_back(out_blob("place.hard_blockages", std::move(w.b)));
  }
  if (!d.cell_edge_rules().empty()) s.push_back(out_blob("cell.edge_rules", edge_rules_blob(d.cell_edge_rules())));
  if (d.library()) s.push_back(out_blob("cell.library", library_blob(*d.library())));
  if (std::any_of(nets.begin(), nets.end(), [](const Net& n) { return n.has_layers() || n.layers_by != LayersBy::User; })) {
    s.push_back(out_col<std::int8_t>("net.min_layer", nets.size(), kNoFilter, [nets](std::size_t i) { return nets[i].min_layer.raw(); }));
    s.push_back(out_col<std::int8_t>("net.max_layer", nets.size(), kNoFilter, [nets](std::size_t i) { return nets[i].max_layer.raw(); }));
    s.push_back(out_col<std::uint8_t>("net.layers_by", nets.size(), kNoFilter, [nets](std::size_t i) { return static_cast<std::uint8_t>(nets[i].layers_by); }));
  }
  if (d.master_shapes()) s.push_back(out_blob("cell.master_shapes", master_shapes_blob(*d.master_shapes())));
  if (d.via_types()) s.push_back(out_blob("via.types", via_types_blob(*d.via_types())));
  if (d.via_types()) s.push_back(out_blob("via.rules", via_rules_blob(*d.via_types(), d.routing_layers())));
  if (const PgNetwork* pg = d.pg().get()) {
    s.push_back(out_blob("pg.info", pg_blob(*pg, d.via_types().get())));
    const std::span<const PgNetwork::Wire> w = pg->wires;
    s.push_back(out_col<Dbu>("pg.wire.xlo", w.size(), kDelta | kShuffle, [w](std::size_t i) { return w[i].box.xlo; }));
    s.push_back(out_col<Dbu>("pg.wire.ylo", w.size(), kDelta | kShuffle, [w](std::size_t i) { return w[i].box.ylo; }));
    s.push_back(out_col<Dbu>("pg.wire.w", w.size(), kShuffle, [w](std::size_t i) { return w[i].box.width(); }));
    s.push_back(out_col<Dbu>("pg.wire.h", w.size(), kShuffle, [w](std::size_t i) { return w[i].box.height(); }));
    s.push_back(out_col<std::int32_t>("pg.wire.net", w.size(), kShuffle, [w](std::size_t i) { return w[i].net; }));
    s.push_back(out_col<std::int32_t>("pg.wire.layer", w.size(), kShuffle, [w](std::size_t i) { return w[i].layer; }));
    const std::span<const PgNetwork::Via> v = pg->vias;
    s.push_back(out_col<Dbu>("pg.via.x", v.size(), kDelta | kShuffle, [v](std::size_t i) { return v[i].at.x; }));
    s.push_back(out_col<Dbu>("pg.via.y", v.size(), kDelta | kShuffle, [v](std::size_t i) { return v[i].at.y; }));
    s.push_back(out_col<std::int32_t>("pg.via.def", v.size(), kShuffle, [v](std::size_t i) { return v[i].type; }));
    s.push_back(out_col<std::int32_t>("pg.via.net", v.size(), kShuffle, [v](std::size_t i) { return v[i].net; }));
  }
  // Only designs with non-default rules carry these two.
  if (!d.route_rules().empty()) {
    s.push_back(out_blob("route.rules", rules_blob(d.route_rules())));
    s.push_back(out_col<Id>("net.rule", nets.size(), kShuffle, [nets](std::size_t i) { return nets[i].rule; }));
  }
  if (o.wires && !o.wires->empty()) add_wires(s, *o.wires);
  for (const auto& [tag, bytes] : o.extra) {
    if (tag.size() + 2 >= kTagBytes) throw std::invalid_argument("extra section tag too long: " + tag);
    s.push_back(out_blob("x." + tag, bytes));
  }
  return s;
}

namespace {

class File {
 public:
  explicit File(const std::string& path) : path_(path), f_(std::fopen(path.c_str(), "wb")) {
    if (!f_) throw std::runtime_error("cannot write " + path + ": " + std::strerror(errno));
    std::setvbuf(f_, nullptr, _IOFBF, 1 << 22);
  }
  ~File() {
    if (f_) std::fclose(f_);
  }
  void write(const void* p, std::size_t n) {
    if (n && std::fwrite(p, 1, n, f_) != n) throw std::runtime_error("error writing " + path_);
    pos_ += n;
  }
  void pad_to(std::size_t off) {
    static const std::uint8_t zeros[kAlign] = {};
    while (pos_ < off) write(zeros, std::min(kAlign, off - pos_));
  }
  /// Overwrites bytes written before; pos() stays at the end.
  void rewrite(std::size_t off, const void* p, std::size_t n) {
    if (fseeko(f_, static_cast<off_t>(off), SEEK_SET) != 0 || (n && std::fwrite(p, 1, n, f_) != n))
      throw std::runtime_error("error writing " + path_);
  }
  void close() {
    const int rc = std::fclose(f_);
    f_ = nullptr;
    if (rc != 0) throw std::runtime_error("error writing " + path_);
  }
  std::size_t pos() const { return pos_; }

 private:
  std::string path_;
  std::FILE* f_;
  std::size_t pos_ = 0;
};

std::size_t align_up(std::size_t v) { return (v + kAlign - 1) / kAlign * kAlign; }

struct ParsedFile {
  Header h{};
  std::vector<TocEntry> toc;
};

ParsedFile parse_header(const InputFile& f, bool verify) {
  ParsedFile pf;
  const std::string& path = f.path();
  if (f.size() < kHeaderBytes || std::memcmp(f.data(), kMagic, 8) != 0) {
    throw ParseError(path + ": not a hermes design file");
  }
  std::memcpy(&pf.h, f.data(), kHeaderBytes);
  if (pf.h.major != kDesignFileMajor) {
    throw ParseError(path + ": design file format " + std::to_string(pf.h.major) + "." +
                     std::to_string(pf.h.minor) + " is not supported by this hermes (reads format " +
                     std::to_string(kDesignFileMajor) + ".x)");
  }
  if (pf.h.toc_offset > f.size() || pf.h.toc_bytes > f.size() - pf.h.toc_offset ||
      pf.h.toc_bytes != std::uint64_t{pf.h.num_sections} * sizeof(TocEntry)) {
    throw ParseError(path + ": corrupt section table (file truncated?)");
  }
  const auto* toc = reinterpret_cast<const std::uint8_t*>(f.data()) + pf.h.toc_offset;
  if (verify && codec::hash64(toc, pf.h.toc_bytes) != pf.h.toc_hash) {
    throw ParseError(path + ": section table checksum mismatch");
  }
  pf.toc.resize(pf.h.num_sections);
  std::memcpy(pf.toc.data(), toc, pf.h.toc_bytes);
  for (const TocEntry& e : pf.toc) {
    if (e.offset > f.size() || e.stored_bytes > f.size() - e.offset || e.elem_size == 0 ||
        e.raw_bytes != e.count * e.elem_size) {
      throw ParseError(path + ": corrupt section '" + std::string(e.tag, strnlen(e.tag, kTagBytes)) + "'");
    }
  }
  return pf;
}

std::string tag_of(const TocEntry& e) { return std::string(e.tag, strnlen(e.tag, kTagBytes)); }

}  // namespace

// ---------------------------------------------------------------------------
// Save
// ---------------------------------------------------------------------------

SaveReport save_design(const Design& d, const std::string& path, const SaveOptions& opts) {
  const auto t0 = std::chrono::steady_clock::now();
  SaveReport rep = write_sections(design_sections(d, opts), path, opts);
  rep.seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  HLOG_INFO(lg_hdb, "saved {}: {} cells, {} nets, {} pins, {:.1f} MB ({:.1f} MB raw) in {:.3f} s", path,
            d.num_cells(), d.num_nets(), d.num_pins(), rep.file_bytes / 1e6, rep.raw_bytes / 1e6, rep.seconds);
  return rep;
}

SaveReport detail::write_sections(const std::vector<OutSection>& secs, const std::string& path,
                                  const SaveOptions& opts) {
  const auto t0 = std::chrono::steady_clock::now();
  struct Job {
    std::size_t sec, chunk;
  };
  std::vector<TocEntry> toc(secs.size());
  std::vector<Job> jobs;
  SaveReport rep;
  for (std::size_t i = 0; i < secs.size(); ++i) {
    const OutSection& s = secs[i];
    TocEntry& e = toc[i];
    std::memset(&e, 0, sizeof(e));
    if (s.tag.size() >= kTagBytes) throw std::logic_error("section tag too long");
    std::memcpy(e.tag, s.tag.data(), s.tag.size());
    e.elem_size = s.elem;
    e.codec = opts.compress ? kLz : kRaw;
    e.filter = opts.compress ? s.filter : static_cast<std::uint8_t>(kNoFilter);
    e.version = s.version;
    e.count = s.count;
    e.raw_bytes = s.count * s.elem;
    e.chunk_elems = static_cast<std::uint32_t>(std::max<std::size_t>(1, opts.chunk_bytes / s.elem));
    e.num_chunks = static_cast<std::uint32_t>((s.count + e.chunk_elems - 1) / e.chunk_elems);
    for (std::size_t c = 0; c < e.num_chunks; ++c) jobs.push_back({i, c});
    rep.raw_bytes += e.raw_bytes;
  }

  namespace fs = std::filesystem;
  if (const fs::path parent = fs::path(path).parent_path(); !parent.empty()) fs::create_directories(parent);
  const std::string tmp = path + ".tmp";
  File f(tmp);
  Header h{};
  f.write(&h, sizeof(h));  // Placeholder, rewritten at the end.

  // Chunk tables and checksums, known once a section's chunks are written.
  std::vector<std::vector<std::uint64_t>> table(secs.size()), hashes(secs.size());
  std::size_t opened = 0;  // sections whose start is written
  auto open_section = [&] {
    TocEntry& e = toc[opened];
    f.pad_to(align_up(f.pos()));
    e.offset = f.pos();
    if (e.codec != kRaw) {
      table[opened].reserve(e.num_chunks);
      const std::vector<std::uint64_t> blank(e.num_chunks);
      f.write(blank.data(), blank.size() * 8);
    }
    hashes[opened].reserve(e.num_chunks);
    ++opened;
  };

  // Batches of chunks: filled, filtered, compressed and hashed in parallel,
  // then written in order, so only one batch is in memory.
  const std::size_t batch = std::max<std::size_t>(64, static_cast<std::size_t>(par::num_threads()) * 16);
  std::vector<std::vector<std::uint8_t>> out(std::min(batch, jobs.size()));
  std::vector<std::uint64_t> chunk_hash(out.size());
  std::vector<std::uint8_t> chunk_raw(out.size());
  for (std::size_t j0 = 0; j0 < jobs.size(); j0 += batch) {
    const std::size_t nj = std::min(batch, jobs.size() - j0);
    par::parallel_for_each(0, nj, [&](std::size_t j) {
      const Job& job = jobs[j0 + j];
      const OutSection& s = secs[job.sec];
      const TocEntry& e = toc[job.sec];
      const std::size_t lo = job.chunk * e.chunk_elems;
      const std::size_t hi = std::min<std::size_t>(s.count, lo + e.chunk_elems);
      const std::size_t n = (hi - lo) * s.elem;
      std::vector<std::uint8_t> buf(n);
      s.fill(lo, hi, buf.data());
      chunk_raw[j] = 0;
      if (e.codec == kRaw) {
        out[j] = std::move(buf);
      } else {
        if (e.filter & kDelta) codec::delta_encode(buf.data(), hi - lo, s.elem);
        if ((e.filter & kShuffle) && s.elem > 1) {
          std::vector<std::uint8_t> sh(n);
          codec::shuffle(buf.data(), sh.data(), hi - lo, s.elem);
          buf.swap(sh);
        }
        out[j].clear();
        codec::compress(buf.data(), n, out[j]);
        if (out[j].size() >= n) {  // Incompressible: keep the filtered bytes.
          out[j] = std::move(buf);
          chunk_raw[j] = 1;
        }
      }
      chunk_hash[j] = codec::hash64(out[j].data(), out[j].size());
    });
    for (std::size_t j = 0; j < nj; ++j) {
      const std::size_t sec = jobs[j0 + j].sec;
      while (opened <= sec) open_section();
      f.write(out[j].data(), out[j].size());
      if (toc[sec].codec != kRaw) table[sec].push_back(out[j].size() | (chunk_raw[j] ? kRawChunk : 0));
      hashes[sec].push_back(chunk_hash[j]);
      toc[sec].stored_bytes += out[j].size();
      std::vector<std::uint8_t>().swap(out[j]);
    }
  }
  while (opened < secs.size()) open_section();
  for (std::size_t i = 0; i < secs.size(); ++i) {
    toc[i].stored_bytes += table[i].size() * 8;
    toc[i].hash = codec::hash64(reinterpret_cast<const std::uint8_t*>(hashes[i].data()), hashes[i].size() * 8, i);
  }

  const std::size_t toc_off = align_up(f.pos());
  f.pad_to(toc_off);
  f.write(toc.data(), toc.size() * sizeof(TocEntry));
  std::memcpy(h.magic, kMagic, 8);
  h.major = kDesignFileMajor;
  h.minor = kDesignFileMinor;
  h.header_bytes = kHeaderBytes;
  h.toc_offset = toc_off;
  h.toc_bytes = toc.size() * sizeof(TocEntry);
  h.toc_hash = codec::hash64(reinterpret_cast<const std::uint8_t*>(toc.data()), h.toc_bytes);
  h.file_bytes = f.pos();
  h.num_sections = static_cast<std::uint32_t>(toc.size());
  for (std::size_t i = 0; i < secs.size(); ++i) f.rewrite(toc[i].offset, table[i].data(), table[i].size() * 8);
  f.rewrite(0, &h, sizeof(h));
  f.close();
  fs::rename(tmp, path);
  rep.file_bytes = h.file_bytes;
  rep.sections = secs.size();
  rep.chunks = jobs.size();
  rep.seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  return rep;
}

// ---------------------------------------------------------------------------
// Load
// ---------------------------------------------------------------------------

namespace {

struct Sink {
  std::uint32_t elem = 1;
  bool required = true;
  /// Called once (serially) with the element count before decoding.
  std::function<void(std::uint64_t count)> prepare;
  /// Called per decoded chunk (in parallel): elements [lo, hi).
  std::function<void(std::size_t lo, std::size_t hi, const std::uint8_t* src)> put;
};

template <class T>
Sink vec_sink(std::vector<T>& v, bool required = true) {
  Sink s;
  s.elem = sizeof(T);
  s.required = required;
  s.prepare = [&v](std::uint64_t n) { v.resize(n); };
  s.put = [&v](std::size_t lo, std::size_t hi, const std::uint8_t* src) {
    std::memcpy(v.data() + lo, src, (hi - lo) * sizeof(T));
  };
  return s;
}

template <class T, class Obj, class Set>
Sink field_sink(std::vector<Obj>& v, std::uint64_t expect, const char* tag, Set set, bool required = true) {
  Sink s;
  s.elem = sizeof(T);
  s.required = required;
  s.prepare = [expect, tag](std::uint64_t n) {
    if (n != expect) throw ParseError(std::string("design file: section ") + tag + " has the wrong length");
  };
  s.put = [&v, set](std::size_t lo, std::size_t hi, const std::uint8_t* src) {
    for (std::size_t i = lo; i < hi; ++i) {
      T x;
      std::memcpy(&x, src + (i - lo) * sizeof(T), sizeof(T));
      set(v[i], x);
    }
  };
  return s;
}

std::uint64_t meta_u64(const std::map<std::string, std::string>& m, const char* key) {
  const auto it = m.find(key);
  long long v = 0;
  if (it == m.end() || !parse_int(it->second, v) || v < 0) {
    throw ParseError(std::string("design file: bad or missing meta '") + key + "'");
  }
  return static_cast<std::uint64_t>(v);
}

}  // namespace

DesignFileInfo inspect_design_file(const std::string& path) {
  const InputFile f(path);
  const ParsedFile pf = parse_header(f, true);
  DesignFileInfo info;
  info.major = pf.h.major;
  info.minor = pf.h.minor;
  info.file_bytes = f.size();
  for (const TocEntry& e : pf.toc) {
    SectionInfo si;
    si.tag = tag_of(e);
    si.elem_size = e.elem_size;
    si.count = e.count;
    si.raw_bytes = e.raw_bytes;
    si.stored_bytes = e.stored_bytes;
    si.compressed = e.codec != kRaw;
    si.version = e.version;
    info.sections.push_back(si);
    if (si.tag == "meta" && e.codec == kRaw) {
      info.meta = parse_meta({f.data() + e.offset, e.raw_bytes});
    }
  }
  if (info.meta.empty()) {
    // Compressed meta: decode just that section.
    for (const TocEntry& e : pf.toc) {
      if (tag_of(e) != "meta" || e.codec == kRaw) continue;
      std::vector<std::uint8_t> raw(e.raw_bytes);
      const auto* base = reinterpret_cast<const std::uint8_t*>(f.data()) + e.offset;
      const auto* table = reinterpret_cast<const std::uint64_t*>(base);
      std::size_t pos = std::size_t{e.num_chunks} * 8, lo = 0;
      for (std::uint32_t c = 0; c < e.num_chunks; ++c) {
        const std::size_t n = std::min<std::size_t>(e.chunk_elems, e.count - lo);
        const std::uint64_t sz = table[c] & ~kRawChunk;
        if (table[c] & kRawChunk) {
          std::memcpy(raw.data() + lo, base + pos, n);
        } else if (!codec::decompress(base + pos, sz, raw.data() + lo, n)) {
          throw ParseError(path + ": corrupt meta section");
        }
        pos += sz;
        lo += n;
      }
      info.meta = parse_meta({reinterpret_cast<const char*>(raw.data()), raw.size()});
    }
  }
  return info;
}

bool is_design_file(const std::string& path) {
  std::FILE* f = std::fopen(path.c_str(), "rb");
  if (!f) return false;
  char m[8] = {};
  const bool ok = std::fread(m, 1, 8, f) == 8 && std::memcmp(m, kMagic, 8) == 0;
  std::fclose(f);
  return ok;
}

Design load_design(const std::string& path, const LoadOptions& opts, DesignFileInfo* info_out,
                   std::map<std::string, std::vector<std::uint8_t>>* extra) {
  const auto t0 = std::chrono::steady_clock::now();
  const InputFile f(path);
  const ParsedFile pf = parse_header(f, opts.verify);
  const auto* base = reinterpret_cast<const std::uint8_t*>(f.data());

  // Decodes one section's chunk c into dst (raw bytes, unfiltered).
  struct SecLayout {
    const TocEntry* e = nullptr;
    std::vector<std::uint64_t> pos, size;  // per chunk: file offset, stored bytes
    std::vector<std::uint8_t> raw;         // per chunk: stored without codec
  };
  std::map<std::string, SecLayout> layout;
  for (const TocEntry& e : pf.toc) {
    SecLayout L;
    L.e = &e;
    if (e.codec == kRaw) {
      std::uint64_t p = e.offset;
      for (std::uint32_t c = 0; c < e.num_chunks; ++c) {
        const std::uint64_t n = std::min<std::uint64_t>(e.chunk_elems, e.count - std::uint64_t{c} * e.chunk_elems) * e.elem_size;
        L.pos.push_back(p);
        L.size.push_back(n);
        L.raw.push_back(1);
        p += n;
      }
      if (p - e.offset != e.stored_bytes) throw ParseError(path + ": corrupt section '" + tag_of(e) + "'");
    } else {
      if (std::uint64_t{e.num_chunks} * 8 > e.stored_bytes) throw ParseError(path + ": corrupt section '" + tag_of(e) + "'");
      std::uint64_t p = e.offset + std::uint64_t{e.num_chunks} * 8;
      for (std::uint32_t c = 0; c < e.num_chunks; ++c) {
        std::uint64_t t;
        std::memcpy(&t, base + e.offset + c * 8, 8);
        L.pos.push_back(p);
        L.size.push_back(t & ~kRawChunk);
        L.raw.push_back((t & kRawChunk) != 0);
        p += t & ~kRawChunk;
      }
      if (p != e.offset + e.stored_bytes) throw ParseError(path + ": corrupt section '" + tag_of(e) + "'");
    }
    if (e.version > 1) {
      HLOG_VERBOSE(lg_hdb, "{}: section {} has version {} (newer than this reader)", path, tag_of(e), e.version);
    }
    layout.emplace(tag_of(e), std::move(L));
  }

  auto decode_chunk = [&](const SecLayout& L, std::uint32_t c, std::vector<std::uint8_t>& tmp,
                          std::vector<std::uint8_t>& out) -> const std::uint8_t* {
    const TocEntry& e = *L.e;
    const std::size_t lo = std::size_t{c} * e.chunk_elems;
    const std::size_t n_el = std::min<std::size_t>(e.chunk_elems, e.count - lo);
    const std::size_t n = n_el * e.elem_size;
    const std::uint8_t* src = base + L.pos[c];
    if (e.codec == kRaw) return src;  // Straight from the mapping.
    tmp.resize(n);
    if (L.raw[c]) {
      if (L.size[c] != n) throw ParseError(path + ": corrupt chunk in '" + tag_of(e) + "'");
      std::memcpy(tmp.data(), src, n);
    } else if (!codec::decompress(src, L.size[c], tmp.data(), n)) {
      throw ParseError(path + ": corrupt chunk in '" + tag_of(e) + "'");
    }
    const std::uint8_t* p = tmp.data();
    if ((e.filter & kShuffle) && e.elem_size > 1) {
      out.resize(n);
      codec::unshuffle(tmp.data(), out.data(), n_el, e.elem_size);
      p = out.data();
    }
    if (e.filter & kDelta) {
      auto* w = const_cast<std::uint8_t*>(p);
      codec::delta_decode(w, n_el, e.elem_size);
    }
    return p;
  };
  auto read_whole = [&](const std::string& tag) {
    const SecLayout& L = layout.at(tag);
    std::vector<std::uint8_t> all(L.e->raw_bytes), tmp, out;
    for (std::uint32_t c = 0; c < L.e->num_chunks; ++c) {
      const std::uint8_t* p = decode_chunk(L, c, tmp, out);
      const std::size_t lo = std::size_t{c} * L.e->chunk_elems;
      const std::size_t n = std::min<std::size_t>(L.e->chunk_elems, L.e->count - lo) * L.e->elem_size;
      std::memcpy(all.data() + lo * L.e->elem_size, p, n);
    }
    return all;
  };

  if (!layout.count("meta")) throw ParseError(path + ": no meta section");
  const std::vector<std::uint8_t> meta_bytes = read_whole("meta");
  const auto meta = parse_meta({reinterpret_cast<const char*>(meta_bytes.data()), meta_bytes.size()});
  const std::uint64_t nc = meta_u64(meta, "num_cells"), nn = meta_u64(meta, "num_nets"),
                      np = meta_u64(meta, "num_pins");

  Design d(meta.count("name") ? meta.at("name") : std::string("top"));
  std::vector<Cell>& cells = DA::cells(d);
  std::vector<Net>& nets = DA::nets(d);
  std::vector<Pin>& pins = DA::pins(d);
  par::parallel_invoke([&] { cells.resize(nc); }, [&] { nets.resize(nn); }, [&] { pins.resize(np); });

  std::vector<std::uint32_t> net_sizes, cell_sizes;
  std::vector<Id> net_data, cell_data;
  struct Names {
    std::vector<char> chars;
    std::vector<std::size_t> offsets;
  } n_cell, n_net, n_pin, n_master, n_site;
  std::vector<Dbu> row_x, row_y, row_w, row_h, row_step;
  std::vector<std::int32_t> row_n;
  std::vector<std::uint8_t> row_o;
  std::vector<Id> row_site;

  std::map<std::string, Sink> sinks;
  sinks["cell.x"] = field_sink<Dbu>(cells, nc, "cell.x", [](Cell& c, Dbu v) { c.loc.x = v; });
  sinks["cell.y"] = field_sink<Dbu>(cells, nc, "cell.y", [](Cell& c, Dbu v) { c.loc.y = v; });
  sinks["cell.w"] = field_sink<Dbu>(cells, nc, "cell.w", [](Cell& c, Dbu v) { c.width = v; });
  sinks["cell.h"] = field_sink<Dbu>(cells, nc, "cell.h", [](Cell& c, Dbu v) { c.height = v; });
  sinks["cell.flags"] = field_sink<std::uint8_t>(cells, nc, "cell.flags", [](Cell& c, std::uint8_t f) {
    c.orient = static_cast<Orient>(f & 7);
    c.is_macro = f & 8;
    c.fixed = f & 16;
    c.removed = f & 32;
    c.placed = f & 64;
  });
  sinks["net.weight"] = field_sink<double>(nets, nn, "net.weight", [](Net& n, double w) { n.weight = w; });
  sinks["net.flags"] = field_sink<std::uint8_t>(nets, nn, "net.flags", [](Net& n, std::uint8_t f) { n.removed = f & 1; });
  sinks["net.min_layer"] = field_sink<std::int8_t>(nets, nn, "net.min_layer", [](Net& n, std::int8_t l) { n.min_layer = LayerOrNone::of_raw(l); }, false);
  sinks["net.max_layer"] = field_sink<std::int8_t>(nets, nn, "net.max_layer", [](Net& n, std::int8_t l) { n.max_layer = LayerOrNone::of_raw(l); }, false);
  sinks["net.layers_by"] = field_sink<std::uint8_t>(nets, nn, "net.layers_by", [](Net& n, std::uint8_t f) { n.layers_by = static_cast<LayersBy>(std::min<int>(f, 2)); }, false);
  sinks["net.own_layers"] = field_sink<std::uint8_t>(nets, nn, "net.own_layers", [](Net& n, std::uint8_t f) { n.layers_by = f ? LayersBy::Hermes : LayersBy::User; }, false);  // files of 2026-12-30
  sinks["net.rule"] = field_sink<Id>(nets, nn, "net.rule", [](Net& n, Id r) { n.rule = r; }, false);
  sinks["pin.cell"] = field_sink<Id>(pins, np, "pin.cell", [](Pin& p, Id v) { p.cell = v; });
  sinks["pin.net"] = field_sink<Id>(pins, np, "pin.net", [](Pin& p, Id v) { p.net = v; });
  sinks["pin.dx"] = field_sink<Dbu>(pins, np, "pin.dx", [](Pin& p, Dbu v) { p.offset.x = v; });
  sinks["pin.dy"] = field_sink<Dbu>(pins, np, "pin.dy", [](Pin& p, Dbu v) { p.offset.y = v; });
  sinks["pin.dir"] = field_sink<std::uint8_t>(pins, np, "pin.dir", [](Pin& p, std::uint8_t v) { p.dir = static_cast<PinDir>(v); });
  sinks["pin.shape"] = field_sink<std::int32_t>(pins, np, "pin.shape", [](Pin& p, std::int32_t v) { p.shape = v; }, false);
  PinShapes pin_shapes;
  std::vector<std::int32_t> pin_boxes;
  sinks["pin.shape.begin"] = vec_sink(pin_shapes.begin, false);
  sinks["pin.shape.box"] = vec_sink(pin_boxes, false);
  sinks["pin.name"] = vec_sink(DA::pin_name_ids(d));
  sinks["net_pins.sizes"] = vec_sink(net_sizes);
  sinks["net_pins.data"] = vec_sink(net_data);
  sinks["cell_pins.sizes"] = vec_sink(cell_sizes);
  sinks["cell_pins.data"] = vec_sink(cell_data);
  sinks["io_pins"] = vec_sink(DA::io_pins(d));
  auto names = [&](const std::string& p, Names& n, bool req) {
    sinks[p + ".chars"] = vec_sink(n.chars, req);
    sinks[p + ".offsets"] = vec_sink(n.offsets, req);
  };
  names("names.cell", n_cell, true);
  names("names.net", n_net, true);
  names("names.pin", n_pin, true);
  names("names.master", n_master, false);
  names("names.site", n_site, false);
  sinks["cell.master"] = vec_sink(DA::cell_master(d), false);
  sinks["row.x"] = vec_sink(row_x, false);
  sinks["row.y"] = vec_sink(row_y, false);
  sinks["row.site_w"] = vec_sink(row_w, false);
  sinks["row.site_h"] = vec_sink(row_h, false);
  sinks["row.step"] = vec_sink(row_step, false);
  sinks["row.num_sites"] = vec_sink(row_n, false);
  sinks["row.orient"] = vec_sink(row_o, false);
  sinks["row.site"] = vec_sink(row_site, false);
  PgNetwork pg;
  if (layout.count("pg.info")) {
    const auto rows_of = [&](const char* tag) { return layout.count(tag) ? static_cast<std::size_t>(layout.at(tag).e->count) : 0; };
    const std::size_t nw = rows_of("pg.wire.xlo"), nv = rows_of("pg.via.x");
    pg.wires.resize(nw);
    pg.vias.resize(nv);
    using W = PgNetwork::Wire;
    using V = PgNetwork::Via;
    sinks["pg.wire.xlo"] = field_sink<Dbu>(pg.wires, nw, "pg.wire.xlo", [](W& w, Dbu v) { w.box.xlo = v; });
    sinks["pg.wire.ylo"] = field_sink<Dbu>(pg.wires, nw, "pg.wire.ylo", [](W& w, Dbu v) { w.box.ylo = v; });
    // Sizes for now: the corners follow once all columns are in.
    sinks["pg.wire.w"] = field_sink<Dbu>(pg.wires, nw, "pg.wire.w", [](W& w, Dbu v) { w.box.xhi = v; });
    sinks["pg.wire.h"] = field_sink<Dbu>(pg.wires, nw, "pg.wire.h", [](W& w, Dbu v) { w.box.yhi = v; });
    sinks["pg.wire.net"] = field_sink<std::int32_t>(pg.wires, nw, "pg.wire.net", [](W& w, std::int32_t v) { w.net = v; });
    sinks["pg.wire.layer"] = field_sink<std::int32_t>(pg.wires, nw, "pg.wire.layer", [](W& w, std::int32_t v) { w.layer = v; });
    sinks["pg.via.x"] = field_sink<Dbu>(pg.vias, nv, "pg.via.x", [](V& u, Dbu v) { u.at.x = v; });
    sinks["pg.via.y"] = field_sink<Dbu>(pg.vias, nv, "pg.via.y", [](V& u, Dbu v) { u.at.y = v; });
    sinks["pg.via.def"] = field_sink<std::int32_t>(pg.vias, nv, "pg.via.def", [](V& u, std::int32_t v) { u.type = v; });
    sinks["pg.via.net"] = field_sink<std::int32_t>(pg.vias, nv, "pg.via.net", [](V& u, std::int32_t v) { u.net = v; });
  }
  StoredWires::Data wires;
  std::vector<std::int32_t> patch_boxes, odd_columns;
  const bool want_wires = opts.wires && layout.count("wires.info");
  if (opts.wires) opts.wires->reset();
  if (want_wires) {
    const auto rows_of = [&](const char* tag) { return layout.count(tag) ? static_cast<std::size_t>(layout.at(tag).e->count) : 0; };
    const std::size_t n = rows_of("wires.net"), nw = rows_of("wires.wire.x"), nv = rows_of("wires.via.x"), nq = rows_of("wires.patch.layer");
    wires.nets.resize(n);
    par::parallel_invoke([&] { wires.wires.resize(nw), wires.wire_marks.resize(nw); }, [&] { wires.vias.resize(nv), wires.via_status.resize(nv); });
    wires.patches.resize(nq);
    using N = StoredWires::Net;
    sinks["wires.net"] = field_sink<Id>(wires.nets, n, "wires.net", [](N& x, Id v) { x.net = v; });
    sinks["wires.net.wire"] = field_sink<std::uint32_t>(wires.nets, n, "wires.net.wire", [](N& x, std::uint32_t v) { x.wire = v; });
    sinks["wires.net.via"] = field_sink<std::uint32_t>(wires.nets, n, "wires.net.via", [](N& x, std::uint32_t v) { x.via = v; });
    sinks["wires.net.patch"] = field_sink<std::uint32_t>(wires.nets, n, "wires.net.patch", [](N& x, std::uint32_t v) { x.patch = v; }, false);
    sinks["wires.wire.x"] = field_sink<std::int32_t>(wires.wires, nw, "wires.wire.x", [](PackedWire& w, std::int32_t v) { w.x = v; });
    sinks["wires.wire.y"] = field_sink<std::int32_t>(wires.wires, nw, "wires.wire.y", [](PackedWire& w, std::int32_t v) { w.y = v; });
    sinks["wires.wire.bits"] = field_sink<std::uint32_t>(wires.wires, nw, "wires.wire.bits", [](PackedWire& w, std::uint32_t v) {
      w.length = v & PackedWire::kMaxLength;
      w.special = (v & kWireSpecial) != 0;
      w.layer = (v >> kWireLayerShift) & 127u;
      w.own_rule = (v & kWireOwnRule) != 0;
    });
    sinks["wires.wire.mark"] = field_sink<std::uint8_t>(wires.wire_marks, nw, "wires.wire.mark", [](StoredWires::Mark& m, std::uint8_t v) {
      m.status = v & 15u;
      m.lo = (v >> 4) & 3u;
      m.hi = (v >> 6) & 3u;
    });
    sinks["wires.via.x"] = field_sink<std::int32_t>(wires.vias, nv, "wires.via.x", [](ViaStack& u, std::int32_t v) { u.x = v; });
    sinks["wires.via.y"] = field_sink<std::int32_t>(wires.vias, nv, "wires.via.y", [](ViaStack& u, std::int32_t v) { u.y = v; });
    sinks["wires.via.bits"] = field_sink<std::uint32_t>(wires.vias, nv, "wires.via.bits", [](ViaStack& u, std::uint32_t v) {
      u.lo = v & kMaxRoutingLayers;
      u.hi = (v >> kLayerBits) & kMaxRoutingLayers;
      u.type_code = v >> (2 * kLayerBits);
    });
    sinks["wires.via.status"] = vec_sink(wires.via_status);
    sinks["wires.patch.layer"] = field_sink<std::uint8_t>(wires.patches, nq, "wires.patch.layer", [](WirePatch& p, std::uint8_t v) { p.layer = v; }, false);
    sinks["wires.patch.status"] = field_sink<std::uint8_t>(wires.patches, nq, "wires.patch.status", [](WirePatch& p, std::uint8_t v) { p.status = static_cast<WireStatus>(v); }, false);
    sinks["wires.patch.box"] = vec_sink(patch_boxes, false);
    sinks["wires.odd"] = vec_sink(odd_columns, false);
  }

  // Match sections to sinks; collect the chunk jobs.
  struct Job {
    const SecLayout* L;
    const Sink* sink;
    std::uint32_t chunk;
  };
  std::vector<Job> jobs;
  std::vector<std::function<void()>> prepares;
  for (auto& [tag, sink] : sinks) {
    const auto it = layout.find(tag);
    if (it == layout.end()) {
      if (sink.required) throw ParseError(path + ": missing section '" + tag + "'");
      continue;
    }
    const TocEntry& e = *it->second.e;
    if (e.elem_size != sink.elem) throw ParseError(path + ": section '" + tag + "' has an unexpected element size");
    prepares.push_back([&sink, n = e.count] { sink.prepare(n); });
    for (std::uint32_t c = 0; c < e.num_chunks; ++c) jobs.push_back({&it->second, &sink, c});
  }
  // Allocate the destinations concurrently (first touch is most of the cost).
  par::parallel_for_each(0, prepares.size(), [&](std::size_t i) { prepares[i](); });
  for (const auto& [tag, L] : layout) {
    if (!sinks.count(tag) && tag != "meta" && tag != "route.grid" && tag != "route.layers" && tag != "route.rules" &&
        tag != "pg.info" && tag != "via.types" && tag != "via.rules" && tag.rfind("x.", 0) != 0) {
      HLOG_VERBOSE(lg_hdb, "{}: skipping unknown section '{}' (written by a newer hermes?)", path, tag);
    }
  }
  std::vector<std::uint64_t> hashes(opts.verify ? jobs.size() : 0);
  par::parallel_for_each(0, jobs.size(), [&](std::size_t j) {
    thread_local std::vector<std::uint8_t> tmp, out;
    const Job& job = jobs[j];
    if (opts.verify) hashes[j] = codec::hash64(base + job.L->pos[job.chunk], job.L->size[job.chunk]);
    const std::uint8_t* p = decode_chunk(*job.L, job.chunk, tmp, out);
    const std::size_t lo = std::size_t{job.chunk} * job.L->e->chunk_elems;
    const std::size_t hi = std::min<std::size_t>(job.L->e->count, lo + job.L->e->chunk_elems);
    job.sink->put(lo, hi, p);
  });
  if (opts.verify) {
    // Section checksum = hash of its chunk hashes (jobs are in chunk order per section).
    std::size_t j = 0;
    while (j < jobs.size()) {
      const SecLayout* L = jobs[j].L;
      std::vector<std::uint64_t> hs;
      while (j < jobs.size() && jobs[j].L == L) hs.push_back(hashes[j++]);
      const std::size_t idx = static_cast<std::size_t>(L->e - pf.toc.data());
      if (codec::hash64(reinterpret_cast<const std::uint8_t*>(hs.data()), hs.size() * 8, idx) != L->e->hash) {
        throw ParseError(path + ": checksum mismatch in section '" + tag_of(*L->e) + "'");
      }
    }
  }

  // Assemble pools and names.
  try {
    DA::net_pins(d).assign(std::move(net_data), net_sizes);
    DA::cell_pins(d).assign(std::move(cell_data), cell_sizes);
    std::vector<std::uint8_t> cell_unmapped(nc), net_unmapped(nn);
    for (std::size_t i = 0; i < nc; ++i) cell_unmapped[i] = cells[i].removed;
    for (std::size_t i = 0; i < nn; ++i) net_unmapped[i] = nets[i].removed;
    auto assign = [](NameTable& t, Names& n, std::span<const std::uint8_t> um) {
      if (n.offsets.empty()) n.offsets.push_back(0);
      t.assign(std::move(n.chars), std::move(n.offsets), um);
    };
    par::parallel_invoke([&] { assign(DA::cell_names(d), n_cell, cell_unmapped); },
                         [&] { assign(DA::net_names(d), n_net, net_unmapped); },
                         [&] { assign(DA::pin_names(d), n_pin, {}); },
                         [&] { assign(DA::master_names(d), n_master, {}); },
                         [&] { assign(DA::site_names(d), n_site, {}); });
  } catch (const std::invalid_argument& e) {
    throw ParseError(path + ": " + e.what());
  }
  for (std::size_t p = 0; p < np; ++p) {
    if (pins[p].cell == kInvalidId) continue;
    if (pins[p].cell < 0 || static_cast<std::uint64_t>(pins[p].cell) >= nc) throw ParseError(path + ": bad pin cell id");
  }
  try {
    DA::finish(d);
  } catch (const std::exception& e) {
    throw ParseError(path + ": " + e.what());
  }

  // Floorplan.
  {
    long long v[4] = {};
    if (meta.count("die") && std::sscanf(meta.at("die").c_str(), "%lld %lld %lld %lld", &v[0], &v[1], &v[2], &v[3]) == 4) {
      d.set_die({v[0], v[1], v[2], v[3]});
    }
    std::vector<Row> rows(row_x.size());
    if (row_y.size() != rows.size() || row_w.size() != rows.size() || row_h.size() != rows.size() ||
        row_step.size() != rows.size() || row_n.size() != rows.size() || row_o.size() != rows.size() ||
        row_site.size() != rows.size()) {
      throw ParseError(path + ": row sections disagree");
    }
    for (std::size_t i = 0; i < rows.size(); ++i) {
      rows[i] = {{row_x[i], row_y[i]}, row_w[i], row_h[i], row_step[i], row_n[i], static_cast<Orient>(row_o[i] & 7), row_site[i]};
    }
    DA::rows(d) = std::move(rows);
    d.set_row_height(static_cast<Dbu>(meta_u64(meta, "row_height")));
    double dbu = 0;
    if (meta.count("dbu_per_micron")) parse_double(meta.at("dbu_per_micron"), dbu);
    d.set_dbu_per_micron(dbu);
    if (layout.count("route.grid")) {
      const auto b = read_whole("route.grid");
      d.set_route_grid(parse_route_blob(b.data(), b.size()));
    }
    if (layout.count("route.layers")) {
      const auto b = read_whole("route.layers");
      auto layers = parse_layers_blob(b.data(), b.size());
      if (layout.count("route.layer_rc")) {
        const auto rc = read_whole("route.layer_rc");
        parse_layer_rc_blob(rc.data(), rc.size(), layers);
      }
      if (layout.count("route.layer_rules")) {
        const auto b2 = read_whole("route.layer_rules");
        parse_layer_rules_blob(b2.data(), b2.size(), layers);
      }
      if (layout.count("route.layer_reserved")) {
        const auto b2 = read_whole("route.layer_reserved");
        parse_layer_reserved_blob(b2.data(), b2.size(), layers);
      }
      if (layout.count("route.layer_right_way")) {
        const auto b2 = read_whole("route.layer_right_way");
        parse_layer_right_way_blob(b2.data(), b2.size(), layers);
      }
      d.set_routing_layers(std::move(layers));
    }
    if (layout.count("cell.master_shapes")) {
      const auto b = read_whole("cell.master_shapes");
      try {
        d.set_master_shapes(std::make_shared<const MasterShapes>(parse_master_shapes_blob(b.data(), b.size())));
      } catch (const std::invalid_argument& e) {
        throw ParseError(path + ": " + e.what());
      }
    }
    if (layout.count("via.types")) {
      const auto b = read_whole("via.types");
      try {
        auto types = std::make_shared<ViaTypes>(parse_via_types_blob(b.data(), b.size()));
        if (layout.count("via.rules")) {
          const auto b2 = read_whole("via.rules");
          std::vector<RoutingLayer> layers(d.routing_layers().begin(), d.routing_layers().end());
          parse_via_rules_blob(b2.data(), b2.size(), *types, layers);
          d.set_routing_layers(std::move(layers));
        }
        d.set_via_types(std::move(types));
      } catch (const std::invalid_argument& e) {
        throw ParseError(path + ": " + e.what());
      }
    }
    if (layout.count("pg.info")) {
      const auto b = read_whole("pg.info");
      auto types = std::make_shared<ViaTypes>();
      PgNetwork info = parse_pg_blob(b.data(), b.size(), *types);
      for (PgNetwork::Wire& w : pg.wires) {
        w.box.xhi += w.box.xlo;
        w.box.yhi += w.box.ylo;
      }
      info.wires = std::move(pg.wires);
      info.vias = std::move(pg.vias);
      try {
        if (!layout.count("via.types")) d.set_via_types(std::move(types));
        d.set_pg(std::make_shared<const PgNetwork>(std::move(info)));
      } catch (const std::invalid_argument& e) {
        throw ParseError(path + ": " + e.what());
      }
    }
    if (layout.count("pin.shape")) {
      if (pin_boxes.size() % 5) throw ParseError(path + ": bad pin.shape.box section");
      for (std::size_t i = 0; i < pin_boxes.size(); i += 5)
        pin_shapes.boxes.push_back({pin_boxes[i], pin_boxes[i + 1], pin_boxes[i + 2], pin_boxes[i + 3], pin_boxes[i + 4]});
      const auto n = static_cast<std::int64_t>(pin_shapes.begin.size()) - 1;
      for (const Pin& p : d.pins())
        if (p.shape < -1 || p.shape >= n) throw ParseError(path + ": pin with an unknown shape");
      try {
        d.set_pin_shapes(std::make_shared<const PinShapes>(std::move(pin_shapes)));
      } catch (const std::invalid_argument& e) {
        throw ParseError(path + ": " + e.what());
      }
    }
    if (layout.count("cell.library")) {
      const auto b = read_whole("cell.library");
      try {
        d.set_library(std::make_shared<const CellLibrary>(parse_library_blob(b.data(), b.size())));
      } catch (const std::invalid_argument& e) {
        throw ParseError(path + ": " + e.what());
      }
    }
    if (layout.count("route.tracks")) {
      const auto b = read_whole("route.tracks");
      d.set_tracks(parse_tracks_blob(b.data(), b.size(), d.routing_layers().size()));
    }
    if (layout.count("place.soft_blockages")) {
      const auto b = read_whole("place.soft_blockages");
      BlobReader r{b.data(), b.size()};
      std::vector<Rect> rects;
      r.vec(rects);
      d.set_soft_blockages(std::move(rects));
    }
    if (layout.count("route.blockages")) {
      const auto b = read_whole("route.blockages");
      BlobReader r{b.data(), b.size()};
      std::vector<Rect> boxes;
      std::vector<std::int64_t> rules;
      r.vec(boxes);
      r.vec(rules);
      if (rules.size() != 3 * boxes.size()) throw ParseError("design file: bad route.blockages section");
      std::vector<RoutingBlockage> all;
      for (std::size_t i = 0; i < boxes.size(); ++i) all.push_back({boxes[i], static_cast<std::int32_t>(rules[3 * i]), rules[3 * i + 1], rules[3 * i + 2]});
      d.set_routing_blockages(std::move(all));
    }
    if (layout.count("place.hard_blockages")) {
      const auto b = read_whole("place.hard_blockages");
      BlobReader r{b.data(), b.size()};
      std::vector<Rect> rects;
      r.vec(rects);
      d.set_hard_blockages(std::move(rects));
    }
    if (layout.count("cell.edge_rules")) {
      const auto b = read_whole("cell.edge_rules");
      d.set_cell_edge_rules(parse_edge_rules_blob(b.data(), b.size()));
    }
    if (layout.count("route.rules")) {
      const auto b = read_whole("route.rules");
      d.set_route_rules(parse_rules_blob(b.data(), b.size()));
    }
    if (layout.count("net.rule")) {
      const Id nrules = static_cast<Id>(d.route_rules().size());
      for (const Net& n : d.nets())
        if (n.rule < kInvalidId || n.rule >= nrules) throw ParseError(path + ": net with an unknown route rule");
    }
    if (want_wires) {
      const auto b = read_whole("wires.info");
      BlobReader r{b.data(), b.size()};
      std::vector<std::int64_t> from;
      std::vector<std::uint8_t> vertical;
      r.vec(from);
      r.vec(vertical);
      if (from.size() != 2 || vertical.size() > wires.vertical.size() || patch_boxes.size() != kPatchColumns * wires.patches.size() || odd_columns.size() % kOddColumns != 0) throw ParseError(path + ": bad wires sections");
      wires.from = {from[0], from[1]};
      for (std::size_t l = 0; l < vertical.size(); ++l) wires.vertical[l] = vertical[l] != 0;
      for (std::size_t i = 0; i < wires.patches.size(); ++i) {
        const std::int32_t* v = &patch_boxes[kPatchColumns * i];
        WirePatch& q = wires.patches[i];
        q.x = v[0], q.y = v[1], q.xlo = v[2], q.ylo = v[3], q.xhi = v[4], q.yhi = v[5];
      }
      const auto nrules = static_cast<Id>(d.route_rules().size());
      for (std::size_t i = 0; i < odd_columns.size(); i += kOddColumns) {
        const std::int32_t* v = &odd_columns[i];
        if (v[3] < WireForm::kNetRule || v[3] >= nrules) throw ParseError(path + ": wire with an unknown route rule");
        wires.odd.push_back({static_cast<std::uint32_t>(v[0]), {v[1], v[2], v[3]}});
      }
      const auto ntypes = static_cast<std::int32_t>(d.via_types() ? d.via_types()->size() : 0);
      for (const ViaStack& v : wires.vias)
        if (v.type() >= ntypes) throw ParseError(path + ": via of an unknown type");
      try {
        // Layers of a design without named ones: whoever uses the wires checks them.
        const std::size_t nl = d.routing_layers().empty() ? kMaxRoutingLayers : d.routing_layers().size();
        *opts.wires = std::make_shared<StoredWires>(std::move(wires), nn, nl);
      } catch (const std::invalid_argument& e) {
        throw ParseError(path + ": " + e.what());
      }
    }
  }
  if (extra) {
    extra->clear();
    for (const auto& [tag, L] : layout) {
      if (tag.rfind("x.", 0) == 0) (*extra)[tag.substr(2)] = read_whole(tag);
    }
  }
  d.flush();
  if (info_out) {
    info_out->major = pf.h.major;
    info_out->minor = pf.h.minor;
    info_out->meta = meta;
    info_out->file_bytes = f.size();
    info_out->sections.clear();
    for (const TocEntry& e : pf.toc) {
      info_out->sections.push_back({tag_of(e), e.elem_size, e.count, e.raw_bytes, e.stored_bytes, e.codec != kRaw, e.version});
    }
  }
  const double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  HLOG_INFO(lg_hdb, "loaded {}: {} cells, {} nets, {} pins in {:.3f} s", path, nc, nn, np, secs);
  return d;
}

JobHandle start_save_job(Design copy, std::string path, SaveOptions opts, SaveReport* report) {
  auto d = std::make_shared<Design>(std::move(copy));
  return start_job("save " + path, [d, path = std::move(path), opts = std::move(opts), report](RunControl& ctl) {
    ctl.progress(0.0, "saving");
    const SaveReport r = save_design(*d, path, opts);
    if (report) *report = r;
    ctl.progress(1.0, "saved");
  });
}

}  // namespace hermes::io
