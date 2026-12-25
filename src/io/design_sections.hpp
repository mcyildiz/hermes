#pragma once

// Save side of the .hdb format, for the two writers of it: save_design() and
// the big-design generator (which has no Design in memory). A file is a list
// of sections; each produces any range of its elements on demand, so only the
// chunks being compressed are in memory.

#include <cstdint>
#include <cstring>
#include <functional>
#include <string>
#include <utility>
#include <vector>

#include "hermes/io/design_file.hpp"

namespace hermes::io::detail {

enum Filter : std::uint8_t { kNoFilter = 0, kDelta = 1, kShuffle = 2 };

struct OutSection {
  std::string tag;
  std::uint32_t elem = 1;
  std::uint8_t filter = kNoFilter;
  std::uint16_t version = 1;
  std::uint64_t count = 0;
  /// Writes elements [lo, hi) to dst. Called from several threads at once.
  std::function<void(std::size_t lo, std::size_t hi, std::uint8_t* dst)> fill;
};

/// One value per index.
template <class T, class Get>
OutSection out_col(std::string tag, std::size_t n, std::uint8_t filter, Get get) {
  OutSection s;
  s.tag = std::move(tag);
  s.elem = sizeof(T);
  s.filter = filter;
  s.count = n;
  s.fill = [get](std::size_t lo, std::size_t hi, std::uint8_t* dst) {
    for (std::size_t i = lo; i < hi; ++i) {
      const T v = get(i);
      std::memcpy(dst + (i - lo) * sizeof(T), &v, sizeof(T));
    }
  };
  return s;
}

/// The cell.flags column.
inline std::uint8_t cell_flags(const Cell& c) {
  return static_cast<std::uint8_t>((static_cast<unsigned>(c.orient) & 7) | (c.is_macro << 3) |
                                   (c.fixed << 4) | (c.removed << 5) | (c.placed << 6));
}

/// Object counts stored in the metadata.
struct DesignCounts {
  std::uint64_t cells = 0, nets = 0, pins = 0;
};

std::vector<std::uint8_t> meta_section(const Design& d, const SaveOptions& o, const DesignCounts& n);
/// All sections of a design. They read `d`, which must outlive them.
std::vector<OutSection> design_sections(const Design& d, const SaveOptions& o);
/// Writes the file (path.tmp, then rename). Needs little memory besides what
/// the sections hold.
SaveReport write_sections(const std::vector<OutSection>& secs, const std::string& path, const SaveOptions& o);

}  // namespace hermes::io::detail
