#include "row_area.hpp"

#include <utility>

namespace hermes {

namespace {

RowArea clipped_rows(const Design& design, const Rect& clip, bool whole_height) {
  std::vector<Rect> rows;
  std::vector<Dbu> ys;
  for (const Row& r : design.rows()) {
    const Rect b = r.bbox();
    if (whole_height && (b.ylo < clip.ylo || b.yhi > clip.yhi)) continue;
    const Rect c{std::max(b.xlo, clip.xlo), std::max(b.ylo, clip.ylo), std::min(b.xhi, clip.xhi), std::min(b.yhi, clip.yhi)};
    if (c.xlo >= c.xhi || c.ylo >= c.yhi) continue;
    rows.push_back(c);
    ys.push_back(c.ylo);
    ys.push_back(c.yhi);
  }
  if (rows.empty()) return {clip, {}};

  RowArea out{rows.front(), {}};
  for (const Rect& r : rows)
    out.core = {std::min(out.core.xlo, r.xlo), std::min(out.core.ylo, r.ylo), std::max(out.core.xhi, r.xhi),
                std::max(out.core.yhi, r.yhi)};
  std::sort(ys.begin(), ys.end());
  ys.erase(std::unique(ys.begin(), ys.end()), ys.end());

  // Row spans per band between neighboring y's (a row crosses several bands
  // when rows of different heights overlap).
  using Span = std::pair<Dbu, Dbu>;
  std::vector<std::vector<Span>> bands(ys.size() - 1);
  for (const Rect& r : rows) {
    for (auto b = static_cast<std::size_t>(std::lower_bound(ys.begin(), ys.end(), r.ylo) - ys.begin());
         b < bands.size() && ys[b] < r.yhi; ++b)
      bands[b].push_back({r.xlo, r.xhi});
  }
  std::vector<Span> last;  // spans of the band at the end of out.rects
  Dbu last_top = clip.ylo;
  for (std::size_t b = 0; b < bands.size(); ++b) {
    std::sort(bands[b].begin(), bands[b].end());
    std::vector<Span> spans;
    for (const Span& s : bands[b]) {
      if (!spans.empty() && s.first <= spans.back().second) spans.back().second = std::max(spans.back().second, s.second);
      else spans.push_back(s);
    }
    if (!spans.empty() && spans == last && last_top == ys[b]) {
      for (std::size_t i = out.rects.size() - spans.size(); i < out.rects.size(); ++i) out.rects[i].yhi = ys[b + 1];
    } else {
      for (const Span& s : spans) out.rects.push_back({s.first, ys[b], s.second, ys[b + 1]});
    }
    last = std::move(spans);
    last_top = ys[b + 1];
  }
  return out;
}

}  // namespace

RowArea row_area(const Design& design) {
  RowArea a = clipped_rows(design, design.die(), false);
  if (a.rects.empty()) a.rects = {a.core};
  return a;
}

RowArea row_area(const Design& design, const Rect& area) {
  if (design.rows().empty()) return {area, {area}};
  return clipped_rows(design, area, true);
}

}  // namespace hermes
