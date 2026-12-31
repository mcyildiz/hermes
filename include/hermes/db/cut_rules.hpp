#pragma once

// Design rules of the cut layers, as the LEF gives them: which cuts there
// are, how far apart they must be and how much metal must reach over them.
//
// Kept apart from the via types (hermes/db/via_types.hpp): a type is a shape,
// the rules say which shapes are allowed. Making vias and checking them
// (hermes/route/via_generator.hpp) use the same rules. Lengths in DBU.

#include <cstdint>
#include <string>
#include <vector>

#include "hermes/core/types.hpp"

namespace hermes {

/// LEF58_CUTCLASS: one of the cut sizes a layer allows.
struct CutClass {
  enum class Turn : std::uint8_t { Any, Horizontal, Vertical };  ///< ORIENT: which way its long side runs.
  std::string name;
  Dbu width = 0, length = 0;  ///< width <= length.
  std::int32_t cuts = 1;      ///< Ordinary cuts it counts as (CUTS).
  Turn turn = Turn::Any;
  bool operator==(const CutClass&) const = default;
};

/// Which cuts a spacing is about. Of the rules that match, the narrowest
/// group counts: the cuts of one via follow SameVia before AnyNet.
enum class CutsOf : std::uint8_t { AnyNet, SameNet, SameMetal, SameVia };

/// SPACING s [CENTERTOCENTER] [SAMENET] [ADJACENTCUTS n WITHIN w | AREA a].
struct CutSpacing {
  Dbu spacing = 0;
  bool centers = false;             ///< Between centers, not edges.
  CutsOf between = CutsOf::AnyNet;
  std::int32_t adjacent = 0;        ///< Only for a cut with this many others closer than `within`; 0 = always.
  Dbu within = 0;
  double min_area = 0.0;            ///< Only for cuts of at least this area, DBU^2.
  bool operator==(const CutSpacing&) const = default;
};

/// LEF58_SPACINGTABLE ... CUTCLASS: spacing by the classes of both cuts.
struct CutSpacingTable {
  enum class Edge : std::uint8_t { Any, Side, End };  ///< SIDE: the long edge of a cut, END: the short one.
  struct Key {
    std::int32_t cut_class = -1;  ///< Index into CutRules::classes; -1 = ALL.
    Edge edge = Edge::Any;
    bool operator==(const Key&) const = default;
  };
  CutsOf between = CutsOf::AnyNet;
  bool centers = false;
  Dbu prl = 0;                    ///< Cuts whose sides run along each other for more than this take `facing`.
  std::vector<Key> cols, rows;
  std::vector<Dbu> apart, facing;  ///< By rows; -1 = no value and no DEFAULT.
  bool operator==(const CutSpacingTable&) const = default;
};

/// ENCLOSURE and LEF58_ENCLOSURE. Of the rules for a cut and a metal layer,
/// those with the largest min_width that the metal reaches count; a via has
/// to keep one of them.
struct CutEnclosure {
  enum class Kind : std::uint8_t {
    Sides,    ///< `a` on two opposite sides, `b` on the other two, either way round.
    EndSide,  ///< `a` past the short edges of the cut, `b` past the long ones.
    LineEnd,  ///< EOL: metal narrower than eol_width: `a` at its ends, `b` at its sides.
  };
  Kind kind = Kind::Sides;
  std::int32_t cut_class = -1;       ///< -1: cuts of every class without rules of its own.
  bool below = true, above = true;   ///< The metal it is about.
  Dbu a = 0, b = 0;
  Dbu eol_width = 0;
  Dbu min_width = 0, min_length = 0;  ///< Only for metal at least this wide or long.
  bool operator==(const CutEnclosure&) const = default;
};

/// LEF58_EOLENCLOSURE: metal narrower than `width` reaches at least `reach`
/// over the cut at its ends. In addition to the enclosure.
struct CutLineEnd {
  std::int32_t cut_class = -1;
  bool below = true, above = true;
  Dbu width = 0, reach = 0;
  bool operator==(const CutLineEnd&) const = default;
};

struct CutRules {
  Dbu width = 0;  ///< WIDTH: the smallest cut, and the size of ordinary cuts without classes (0 = not given).
  std::vector<CutClass> classes;
  std::vector<CutSpacing> spacings;
  std::vector<CutSpacingTable> tables;
  std::vector<CutEnclosure> enclosures;
  std::vector<CutLineEnd> line_ends;
  /// Rules of the LEF that hermes read but does not apply, by keyword.
  std::vector<std::string> not_applied;
  std::int32_t find_class(std::string_view name) const {
    for (std::size_t i = 0; i < classes.size(); ++i)
      if (classes[i].name == name) return static_cast<std::int32_t>(i);
    return -1;
  }
  /// Class of a cut of this size, either way round; -1: none.
  std::int32_t class_of(Dbu w, Dbu h) const {
    for (std::size_t i = 0; i < classes.size(); ++i)
      if ((w == classes[i].width && h == classes[i].length) || (h == classes[i].width && w == classes[i].length)) return static_cast<std::int32_t>(i);
    return -1;
  }
  bool operator==(const CutRules&) const = default;
};

/// VIARULE ... GENERATE: how the technology suggests to make vias.
struct ViaRule {
  struct Metal {
    std::int32_t layer = -1;           ///< Index into Design::routing_layers(); -1: no routing layer.
    Dbu a = -1, b = -1;                ///< ENCLOSURE, either way round; negative = not given.
    Dbu min_width = 0, max_width = 0;  ///< WIDTH a TO b: wires it is for; max 0 = all.
    bool operator==(const Metal&) const = default;
  };
  std::string name;
  bool is_default = false;
  std::int32_t cut_layer = -1;
  Rect cut;
  Dbu pitch_x = 0, pitch_y = 0;  ///< SPACING x BY y: between the centers of cuts.
  Metal metal[2];                ///< Below and above.
  bool operator==(const ViaRule&) const = default;
};

}  // namespace hermes
