#include "timing/wire_cap.hpp"

#include <algorithm>
#include <cmath>
#include <format>
#include <stdexcept>
#include <utility>

#include "hermes/io/common.hpp"
#include "hermes/par/parallel.hpp"

namespace hermes {

namespace {

/// Capacitance of one side of a wire, fF per um, by the distance to the next wire (um).
struct SpacingTable {
  double width = 0.0;  // of the wire, um
  std::vector<std::pair<double, double>> cap;
  double at(double spacing) const {
    if (spacing <= cap.front().first) return cap.front().second;
    for (std::size_t i = 1; i < cap.size(); ++i)
      if (spacing <= cap[i].first) return std::lerp(cap[i - 1].second, cap[i].second, (spacing - cap[i - 1].first) / (cap[i].first - cap[i - 1].first));
    return cap.back().second;
  }
};

std::vector<std::string_view> words_of(std::string_view line) {
  std::vector<std::string_view> w;
  for (std::size_t p = 0; p < line.size();) {
    while (p < line.size() && (line[p] == ' ' || line[p] == '\t' || line[p] == '\r')) ++p;
    std::size_t e = p;
    while (e < line.size() && line[e] != ' ' && line[e] != '\t' && line[e] != '\r') ++e;
    if (e > p) w.push_back(line.substr(p, e - p));
    p = e;
  }
  return w;
}

}  // namespace

WireCapTables::WireCapTables(std::string_view text, const std::string& path, const Design& design) {
  const auto layers = design.routing_layers();
  layers_ = static_cast<int>(layers.size());
  if (layers_ == 0) throw std::runtime_error("timing: extraction rules need the routing layers of a LEF");
  const double um = design.dbu_per_micron() > 0 ? 1.0 / design.dbu_per_micron() : 0.001;
  index_.assign(at(layers_ - 1, layers_ - 1, layers_) + 1, -1);
  std::vector<double> best(index_.size(), 0.0);  // width of the table it has

  int line_no = 0;
  const auto fail = [&](const std::string& what) { throw std::runtime_error(std::format("{}:{}: {}", path, line_no, what)); };
  const auto number = [&](std::string_view w) {
    double v = 0;
    if (!io::parse_double(w, v)) fail(std::format("expected a number, got '{}'", w));
    return v;
  };
  // "Metal L OVER a", "Metal L UNDER b" and "Metal L OVER a UNDER b" start a
  // group: metal L with metal a below and b above, 0 being the substrate. Then
  // for each width "DIST count n width w" and n lines "spacing coupling ground
  // resistance", fF per nm for one side. Other groups (resistance, diagonal) are skipped.
  int layer = -1, below = -1, above = 0;
  bool use = false, in_table = false;
  SpacingTable t;
  const auto finish = [&] {
    if (!in_table || t.cap.empty()) return;
    const RoutingLayer& l = layers[static_cast<std::size_t>(layer)];
    const double w = static_cast<double>(l.width) * um, pitch = static_cast<double>(l.pitch) * um;
    const std::size_t k = at(layer, below, above);
    if (index_[k] >= 0 && std::abs(best[k] - w) <= std::abs(t.width - w)) return;
    if (index_[k] < 0) index_[k] = static_cast<int>(tables_.size()), tables_.emplace_back();
    best[k] = t.width;
    constexpr int kFar = 12;  // tracks
    for (int i = 0; i <= kSteps; ++i) {
      const double u = static_cast<double>(i) / kSteps;
      double c = 0.0, none = 1.0;
      for (int n = 1; n <= kFar; ++n) {
        c += none * u * t.at(n * pitch - w);
        none *= 1.0 - u;
      }
      tables_[static_cast<std::size_t>(index_[k])][static_cast<std::size_t>(i)] = static_cast<float>(2.0 * (c + none * t.cap.back().second));
    }
  };
  for (std::size_t p = 0; p < text.size();) {
    const std::size_t e = std::min(text.find('\n', p), text.size());
    ++line_no;
    const auto w = words_of(text.substr(p, e - p));
    p = e + 1;
    if (w.empty()) continue;
    if (w[0] == "Metal") {
      const bool over = w.size() >= 4 && w[2] == "OVER", under = w.size() == 4 && w[2] == "UNDER";
      use = (over && (w.size() == 4 || (w.size() == 6 && w[4] == "UNDER"))) || under;
      if (!use) continue;
      layer = static_cast<int>(number(w[1])) - 1;
      below = over ? static_cast<int>(number(w[3])) - 1 : -1;
      above = under ? static_cast<int>(number(w[3])) - 1 : w.size() == 6 ? static_cast<int>(number(w[5])) - 1 : layers_;
      if (above >= layers_ && above != layers_) use = false;
      if (layer < 0 || layer >= layers_ || below < -1 || below >= layer || above <= layer || layers[static_cast<std::size_t>(layer)].pitch <= 0) use = false;
    } else if (w[0] == "DIST" && use) {
      if (w.size() < 5 || w[3] != "width") fail("expected 'DIST count <n> width <w>'");
      t = {number(w[4]), {}};
      in_table = true;
    } else if (w[0] == "END") {
      finish();
      in_table = false;
    } else if (in_table) {
      if (w.size() < 3) fail("expected spacing, coupling and ground capacitance");
      const double s = number(w[0]);
      if (!t.cap.empty() && s <= t.cap.back().first) fail("the spacings must grow");
      t.cap.emplace_back(s, (number(w[1]) + number(w[2])) * 1e3);
    }
  }
  if (tables_.empty()) throw std::runtime_error("timing: no capacitance rules for the layers of this design in " + path);
}

const WireCapTables::Table* WireCapTables::find(int layer, int below, int above) const {
  const int i = index_[at(layer, below, above)];
  return i < 0 ? nullptr : &tables_[static_cast<std::size_t>(i)];
}

float WireCapTables::cap(int layer, std::span<const float> fill) const {
  if (layer < 0 || layer >= layers_) return -1.0f;
  const float x = std::clamp(fill[static_cast<std::size_t>(layer)], 0.0f, 1.0f) * kSteps;
  const int i = std::min(static_cast<int>(x), kSteps - 1);
  const float f = x - static_cast<float>(i);
  const auto covers = [&](int l) { return std::clamp(fill[static_cast<std::size_t>(l)], 0.0f, 1.0f); };
  float sum = 0.0f, weight = 0.0f;
  float down = 1.0f;  // nothing between here and there
  for (int d = 1; d <= kDepth + 1 && down > 0.0f; ++d) {
    const bool substrate = d > kDepth || layer - d < 0;
    const int below = substrate ? -1 : layer - d;
    const float wb = substrate ? down : down * covers(below);
    down -= wb;
    if (wb <= 0.0f) continue;
    float up = 1.0f;
    for (int a = 1; a <= kDepth + 1 && up > 0.0f; ++a) {
      const bool open = a > kDepth || layer + a >= layers_;
      const int above = open ? layers_ : layer + a;
      const float wa = open ? up : up * covers(above);
      up -= wa;
      if (wa <= 0.0f) continue;
      const Table* t = find(layer, below, above);
      if (!t) t = find(layer, below, layers_);
      if (!t) t = find(layer, -1, layers_);
      if (!t) continue;
      const auto k = static_cast<std::size_t>(i);
      sum += wb * wa * ((1 - f) * (*t)[k] + f * (*t)[k + 1]);
      weight += wb * wa;
    }
  }
  return weight > 0.0f ? sum / weight : -1.0f;
}

WireCapMap::WireCapMap(const WireCapTables& tables, const TrackFill& fill, std::span<const int> layer) : grid_(fill.grid), cap_(fill.share.size()) {
  std::size_t top = 0;
  for (int l : layer) top = std::max(top, static_cast<std::size_t>(l + 1));
  const std::vector<float> none(top, 0.0f);
  for (std::size_t l = 0; l < cap_.size(); ++l)
    if (l < layer.size() && !fill.share[l].empty() && tables.cap(layer[l], none) >= 0.0f) cap_[l].resize(grid_.size());
  par::parallel_for(0, grid_.size(), 1024, [&](std::size_t lo, std::size_t hi) {
    std::vector<float> u(top, 0.0f);
    for (std::size_t g = lo; g < hi; ++g) {
      for (std::size_t l = 0; l < cap_.size() && l < layer.size(); ++l)
        if (layer[l] >= 0 && !fill.share[l].empty()) u[static_cast<std::size_t>(layer[l])] = static_cast<float>(fill.share[l][g]) / 255.0f;
      for (std::size_t l = 0; l < cap_.size(); ++l)
        if (!cap_[l].empty()) cap_[l][g] = static_cast<std::uint16_t>(std::clamp(std::lround(tables.cap(layer[l], u) / kUnit), 0L, 65535L));
    }
  });
  // Means by the wire there is. Whole numbers: the same in any order.
  std::vector<double> length(cap_.size(), 0.0);  // tracks times GCells
  mean_.assign(cap_.size(), -1.0);
  double sum = 0.0, wire = 0.0;
  for (std::size_t l = 0; l < cap_.size(); ++l) {
    if (cap_[l].empty()) continue;
    std::uint64_t c = 0, w = 0, plain = 0;
    for (std::size_t g = 0; g < grid_.size(); ++g) {
      c += static_cast<std::uint64_t>(fill.wires[l][g]) * cap_[l][g];
      w += fill.wires[l][g];
      plain += cap_[l][g];
    }
    mean_[l] = kUnit * (w > 0 ? static_cast<double>(c) / static_cast<double>(w) : static_cast<double>(plain) / static_cast<double>(grid_.size()));
    length[l] = static_cast<double>(w) * fill.tracks[l];
    sum += length[l] * mean_[l];
    wire += length[l];
  }
  if (wire <= 0.0) return;
  all_ = sum / wire;
  // Where a GCell has hardly any wire, the layers count as in the whole design.
  for (double& x : length) x /= wire;
  mix_.resize(grid_.size());
  par::parallel_for(0, grid_.size(), 4096, [&](std::size_t lo, std::size_t hi) {
    for (std::size_t g = lo; g < hi; ++g) {
      double c = 0.0, w = 0.0;
      for (std::size_t l = 0; l < cap_.size(); ++l) {
        if (cap_[l].empty()) continue;
        const double x = fill.wires[l][g] * fill.tracks[l] / 255.0 + length[l];
        c += x * cap_[l][g];
        w += x;
      }
      mix_[g] = static_cast<std::uint16_t>(std::lround(c / w));
    }
  });
}

double WireCapMap::along(const std::vector<std::uint16_t>& c, bool h, Point a, Point b) const {
  const Dbu lo = h ? std::min(a.x, b.x) : std::min(a.y, b.y), hi = h ? std::max(a.x, b.x) : std::max(a.y, b.y);
  const auto [x0, y0] = grid_.bin_of(h ? Point{lo, a.y} : Point{a.x, lo});
  const auto [x1, y1] = grid_.bin_of(h ? Point{hi, a.y} : Point{a.x, hi});
  const Dbu size = h ? grid_.bin_width() : grid_.bin_height(), from = h ? grid_.region().xlo : grid_.region().ylo;
  const int i0 = h ? x0 : y0, i1 = h ? x1 : y1;
  double sum = 0.0;
  for (int i = i0; i <= i1; ++i) {
    const Dbu s = i == i0 ? lo : from + i * size, e = i == i1 ? hi : from + (i + 1) * size;
    sum += static_cast<double>(e - s) * c[h ? grid_.index(i, y0) : grid_.index(x0, i)];
  }
  return sum;
}

double WireCapMap::wire(int layer, Point a, Point b, double um) const {
  if (layer < 0 || static_cast<std::size_t>(layer) >= cap_.size() || cap_[static_cast<std::size_t>(layer)].empty()) return -1.0;
  return along(cap_[static_cast<std::size_t>(layer)], a.y == b.y, a, b) * kUnit * um;
}

double WireCapMap::factor(Point a, Point b) const {
  if (mix_.empty() || all_ <= 0.0) return 1.0;
  const double one = kUnit / all_;
  const auto [ax, ay] = grid_.bin_of(a);
  const auto [bx, by] = grid_.bin_of(b);
  if (ax == bx && ay == by) return mix_[grid_.index(ax, ay)] * one;
  const Point c{b.x, a.y}, d{a.x, b.y};
  const double sum = along(mix_, true, a, c) + along(mix_, false, c, b) + along(mix_, false, a, d) + along(mix_, true, d, b);
  return sum * one / (2.0 * static_cast<double>(std::abs(a.x - b.x) + std::abs(a.y - b.y)));
}

std::size_t WireCapMap::memory_bytes() const {
  std::size_t n = mix_.capacity() * sizeof(std::uint16_t);
  for (const auto& c : cap_) n += c.capacity() * sizeof(std::uint16_t);
  return n;
}

}  // namespace hermes
