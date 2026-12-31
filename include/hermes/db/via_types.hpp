#pragma once

// The kinds of vias of a design: one table for signal and power/ground vias.
//
// A via type is the cuts on one cut layer plus the metal around them on the
// routing layers below and above. A placed via is a point and the number of
// its type. Types come from the LEF (VIA), the DEF (VIAS) or from hermes.
//
// Input data: a Design holds the table by shared pointer, and copies of the
// design share it. Types are only ever added at the end, into a new table
// (Design::add_via_types), so the number of a type never changes.

#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

#include "hermes/core/types.hpp"
#include "hermes/db/cut_rules.hpp"

namespace hermes {

/// A cut layer (LEF LAYER ... TYPE CUT), bottom to top.
struct CutLayer {
  std::string name;
  /// Index of the routing layer next to it in Design::routing_layers(); -1:
  /// none, e.g. poly or diffusion below the contacts.
  std::int32_t below = -1, above = -1;
  double resistance = -1.0;  ///< Of one cut, ohm (RESISTANCE); negative = not given.
  CutRules rules;
  bool operator==(const CutLayer&) const = default;
};

enum class ViaSource : std::uint8_t {
  Unknown,    ///< From a design file that did not keep it.
  Lef,
  Def,
  Generated,  ///< By hermes.
};
std::string_view via_source_name(ViaSource s);

struct ViaType {
  struct Pad {
    std::int32_t layer = 0;  ///< Index into Design::routing_layers().
    Rect box;
    bool operator==(const Pad&) const = default;
  };
  std::string name;
  ViaSource source = ViaSource::Unknown;
  /// Shapes are around the via's origin, with this orientation applied. A
  /// type that the DEF also places turned has one more entry per orientation.
  Orient orient = Orient::N;
  bool is_default = false;       ///< LEF VIA ... DEFAULT: for ordinary wires.
  std::int32_t cut_layer = -1;   ///< Index into ViaTypes::cut_layers(); -1 = not known.
  std::vector<Rect> cuts;
  std::vector<Pad> pads;         ///< The metal; one or more per layer.
  double resistance = -1.0;      ///< Of the whole via, ohm, if the input gives it.
  std::string rule;              ///< The VIARULE it was made by, if any.

  /// The routing layers it joins; -1: no metal there.
  std::int32_t lower() const { return end_layer(true); }
  std::int32_t upper() const { return end_layer(false); }
  /// Same cuts and metal, whatever the name. The order of the shapes counts.
  /// See ViaTypes::find_shape() for any order.
  bool same_shape(const ViaType& o) const { return cut_layer == o.cut_layer && cuts == o.cuts && pads == o.pads; }
  bool operator==(const ViaType&) const = default;

 private:
  std::int32_t end_layer(bool low) const {
    std::int32_t l = -1;
    for (const Pad& p : pads)
      if (l < 0 || (low ? p.layer < l : p.layer > l)) l = p.layer;
    return l;
  }
};

class ViaTypes {
 public:
  std::span<const CutLayer> cut_layers() const { return cut_layers_; }
  std::int32_t find_cut_layer(std::string_view name) const;
  void set_cut_layers(std::vector<CutLayer> layers) { cut_layers_ = std::move(layers); }
  /// VIARULE ... GENERATE of the LEF.
  std::span<const ViaRule> rules() const { return rules_; }
  void set_rules(std::vector<ViaRule> rules) { rules_ = std::move(rules); }
  /// Shapes have their corners on multiples of this (MANUFACTURINGGRID), DBU; 0 = not given.
  Dbu grid() const { return grid_; }
  void set_grid(Dbu g) { grid_ = g; }

  std::size_t size() const { return types_.size(); }
  bool empty() const { return types_.empty() && cut_layers_.empty(); }
  std::span<const ViaType> all() const { return types_; }
  const ViaType& operator[](std::int32_t i) const { return types_[static_cast<std::size_t>(i)]; }
  /// Number of the type with this name in orientation N; -1: none.
  std::int32_t find(std::string_view name) const;
  /// Number of the first type with the same cuts and metal in any order,
  /// whatever its name; -1: none.
  std::int32_t find_shape(const ViaType& t) const;
  /// Appends a type and returns its number. Of several with one name, find()
  /// gives the first.
  std::int32_t add(ViaType t);
  /// Ohm: what the input gives for the type, else its cut layer's resistance
  /// over the number of cuts; negative if neither is known.
  double resistance(std::int32_t i) const;

  /// Throws std::invalid_argument if a layer or cut layer does not exist.
  void check(std::size_t num_routing_layers) const;
  std::size_t memory_bytes() const;

 private:
  struct Hash {
    using is_transparent = void;
    std::size_t operator()(std::string_view s) const { return std::hash<std::string_view>{}(s); }
  };
  std::vector<CutLayer> cut_layers_;
  std::vector<ViaType> types_;
  std::vector<ViaRule> rules_;
  Dbu grid_ = 0;
  std::unordered_map<std::string, std::int32_t, Hash, std::equal_to<>> by_name_;
};

/// For each type of `there`, the one of `here` with the same name, orientation,
/// cuts and metal; -2: none.
std::vector<std::int32_t> match_via_types(const ViaTypes& here, const ViaTypes& there);

}  // namespace hermes
