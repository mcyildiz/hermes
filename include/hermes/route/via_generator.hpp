#pragma once

// Makes via types from the design rules, and checks via types against them.
//
// For every cut layer between two routing layers it tries each kind of cut
// the rules allow (cut classes, else the layer's WIDTH, and the cuts of
// VIARULE GENERATE), in small arrays, with each enclosure the rules offer and
// the metal running either way on both layers. Metal is at least as wide as
// a default wire. What keeps all rules becomes a type of the design; one that
// has the shape of an existing type is that type. Everything tried is in the
// result with the reason for its fate, so a missing via can be explained.
//
// Without enclosure rules for a layer, the enclosures of the input's own vias
// there are used.
//
// Needs no routes and no placement. Not made: vias for wider wires
// (non-default rules) and large arrays.

#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "hermes/db/design.hpp"

namespace hermes {

/// Option area "via".
struct ViaOptions {
  bool generate_at_load = true;  ///< Make via types when a design is loaded.
  int max_cuts = 2;              ///< Most cuts of a generated via.
};

enum class ViaFault : std::uint8_t {
  None,
  CutSize,     ///< No cut class (or WIDTH) has this size.
  CutSpacing,
  Enclosure,
  LineEnd,     ///< Enclosure at the end of narrow metal (EOLENCLOSURE).
  MetalWidth,  ///< Too narrow, too wide or not in the width table.
  Direction,   ///< Against the direction of a layer that allows none of that.
  MinCuts,     ///< Metal this wide needs more cuts.
  Grid,        ///< Corners off the manufacturing grid.
};
std::string_view via_fault_name(ViaFault f);

struct ViaCheck {
  ViaFault fault = ViaFault::None;
  std::string text;  ///< "0.01 0 over the cut on M1, needs 0.02 0.02"
  bool ok() const { return fault == ViaFault::None; }
};

/// The first rule that a type breaks. `types` has the rules; `t` need not be
/// in it. Only what the via shows by itself: not its distance to others.
/// Metal narrower than a default wire counts as wide as one.
ViaCheck check_via(const ViaType& t, const ViaTypes& types, std::span<const RoutingLayer> layers, double dbu_per_um);

struct ViaCandidate {
  enum class Fate : std::uint8_t {
    Made,
    Exists,     ///< The design had a type of this shape (`number`).
    Rejected,   ///< Breaks a rule (`check`).
    NotNeeded,  ///< Allowed, but type `number` has the same cuts and less metal.
  };
  ViaType type;
  Fate fate = Fate::Made;
  std::int32_t number = -1;  ///< Index of the type in the design.
  ViaCheck check;
};

struct ViaLayerReport {
  std::int32_t cut_layer = 0;
  std::vector<ViaCandidate> tried;
  std::vector<std::string> notes;  ///< Why nothing was tried, where values came from.
  /// The input's own types of this layer that break a rule.
  struct Broken {
    std::int32_t type;
    ViaCheck check;
  };
  std::size_t input_types = 0;
  std::vector<Broken> broken;
};

struct ViaGenerateRequest {
  std::string cut_layer;  ///< Only this one; empty = all.
  std::string cut_class;  ///< Only cuts of this class; empty = all.
  int max_cuts = 2;
};

struct ViaGenerateResult {
  std::vector<ViaLayerReport> layers;
  std::size_t made = 0, existing = 0, rejected = 0, not_needed = 0;
};

/// Adds the types to the design. Throws std::invalid_argument if the design
/// has no such cut layer or class.
ViaGenerateResult generate_vias(Design& d, const ViaGenerateRequest& req);

/// Per cut layer: the types made, and how many shapes each rule rejected.
/// `each`: list every shape tried with its reason.
std::string via_generate_report(const ViaGenerateResult& r, const Design& d, bool each);

}  // namespace hermes
