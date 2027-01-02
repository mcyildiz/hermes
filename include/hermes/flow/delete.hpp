#pragma once

// Deleting objects of a design, and undoing edits (these, and the status of wires).
//
//   UndoStep undo;
//   DeleteResult r = delete_objects(d, eng, DeleteKind::Routes, {.all = true}, &undo);
//   undo_edit(d, eng, undo);                // everything is as before
//
// Engines stay correct after each kind: the router gives the tracks of deleted
// wires free, nets that lost a pin have an outdated route (the next incremental
// global route makes a new one), and timing estimates the wires of both.
//
// A new kind of object: a DeleteKind, a line in delete_types(), and a case in
// delete_objects(). The console command takes it from there.

#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "hermes/db/design.hpp"
#include "hermes/flow/steps.hpp"
#include "hermes/par/job.hpp"

namespace hermes {

enum class DeleteKind {
  Routes,  ///< Wires and vias of nets. The design does not change.
  Insts,   ///< Cells. Their nets stay, without these pins.
  Nets,    ///< Nets with their routes. The cells stay.
};

struct DeleteType {
  DeleteKind kind;
  std::string_view name, one;  ///< "routes", "route"
  bool cells;                  ///< DeleteTarget::ids are cells, else nets.
};
std::span<const DeleteType> delete_types();

/// Which ones: all, else those in `area`, else `ids`. In an area are the nets with
/// a wire that touches it (Routes: they lose their whole route), the cells
/// wholly inside, and the nets with all pins inside. Fixed cells,
/// and nets with wires that are kept (wire_kept()), stay unless `fixed`.
struct DeleteTarget {
  std::vector<Id> ids;
  std::optional<Rect> area;
  bool all = false;
  bool fixed = false;  ///< Also fixed cells and fixed wires.
};

struct DeleteResult {
  std::size_t objects = 0;        ///< Deleted; for Routes, nets that had a route.
  std::size_t macros = 0;         ///< Of the cells.
  std::size_t kept_fixed = 0;     ///< Fixed cells, or nets with fixed wires, of the target that stay.
  std::size_t unrouted = 0;       ///< Nets that lost their route.
  std::size_t outdated = 0;       ///< Nets that lost a pin and still have two or more.
  std::size_t open = 0;           ///< Nets left with fewer than two pins.
  double seconds = 0.0;
};

/// One edit that can be taken back. While it exists it holds a Transaction of
/// the design: steps end newest first, before the design does. Destroying one
/// takes the design's part of the edit back; keep() makes it final.
class UndoStep {
 public:
  UndoStep() = default;
  /// Records what happens to the design from here on.
  void begin(Design& design, const FlowEngines& eng, std::string what);
  void keep();
  const std::string& what() const { return what_; }
  bool quick = false;  ///< One cell moved or so: taking it back needs no job.

 private:
  friend DeleteResult delete_objects(Design&, FlowEngines&, DeleteKind, const DeleteTarget&, UndoStep*, RunControl*);
  friend struct UndoResult undo_edit(Design&, FlowEngines&, UndoStep&);
  friend WireStatusResult wire_status_design(Design&, FlowEngines&, const WireStatusRequest&, UndoStep*);
  std::string what_;
  std::unique_ptr<Transaction> edits_;
  GlobalRouter::RemovedRoutes removed_;
  GlobalRouter::StatusUndo statuses_;
  bool fitted_ = false;          ///< The routes fitted the design before.
  std::uint64_t serial_ = 0;     ///< FlowEngines::route_serial() after the edit.
};

/// Deletes and flushes. Without `undo` it is final. Cancelled through `ctl` it
/// throws Cancelled, with everything as before but not flushed.
DeleteResult delete_objects(Design& design, FlowEngines& eng, DeleteKind kind, const DeleteTarget& target,
                            UndoStep* undo = nullptr, RunControl* ctl = nullptr);
std::string delete_text(DeleteKind kind, const DeleteResult& r);

struct UndoResult {
  std::size_t routes = 0;        ///< Nets that have their old route again.
  std::size_t routes_lost = 0;   ///< Nets that do not: all was routed anew in between.
  GlobalRouter::StatusRestored statuses;  ///< Of wire_status_design().
  bool same_wires = false;       ///< No wire came, went or changed, and no cell.
  double overflow_added = 0.0;   ///< Tracks, where other nets took the place of the old wires.
  double seconds = 0.0;
};
/// Takes the newest edit back and flushes.
UndoResult undo_edit(Design& design, FlowEngines& eng, UndoStep& step);
std::string undo_text(const UndoStep& step, const UndoResult& r);

}  // namespace hermes
