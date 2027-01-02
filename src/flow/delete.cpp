#include "hermes/flow/delete.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <format>

#include "hermes/db/geometry.hpp"

namespace hermes {

namespace {

using Clock = std::chrono::steady_clock;
double since(Clock::time_point t0) { return std::chrono::duration<double>(Clock::now() - t0).count(); }

constexpr std::array<DeleteType, 3> kTypes{{
    {DeleteKind::Routes, "routes", "route", false},
    {DeleteKind::Insts, "insts", "inst", true},
    {DeleteKind::Nets, "nets", "net", false},
}};

bool inside(const Rect& a, const Rect& b) { return b.xlo >= a.xlo && b.ylo >= a.ylo && b.xhi <= a.xhi && b.yhi <= a.yhi; }
bool inside(const Rect& a, const Point& p) { return p.x >= a.xlo && p.y >= a.ylo && p.x <= a.xhi && p.y <= a.yhi; }

/// Every few thousand objects: stop if the job was cancelled.
void check(RunControl* ctl, std::size_t i) {
  if (ctl && i % 4096 == 0) ctl->check_cancelled();
}

/// The target as sorted ids of objects that exist. `kept`: how many of them
/// are fixed cells or nets with fixed wires; those are left out, but for
/// routes, where the other wires of the net go.
std::vector<Id> pick(const Design& d, const FlowEngines& eng, DeleteKind kind, const DeleteTarget& t, std::size_t& kept) {
  std::vector<Id> out;
  if (kind == DeleteKind::Insts) {
    if (!t.all && !t.area) out = t.ids;
    else
      for (std::size_t i = 0; i < d.num_cells(); ++i)
        if (t.all || inside(*t.area, d.cells()[i].bbox())) out.push_back(static_cast<Id>(i));
    std::erase_if(out, [&](Id i) { return d.cell(i).removed; });
  } else {
    if (!t.all && !t.area) {
      out = t.ids;
    } else if (kind == DeleteKind::Routes && !t.all) {
      out = eng.router.nets_through(d, *t.area);
    } else {
      for (std::size_t n = 0; n < d.num_nets(); ++n) {
        const auto pins = d.net_pins(static_cast<Id>(n));
        if (t.all || (!pins.empty() && std::all_of(pins.begin(), pins.end(), [&](Id p) { return inside(*t.area, pin_location(d, p)); })))
          out.push_back(static_cast<Id>(n));
      }
    }
    std::erase_if(out, [&](Id n) { return d.net(n).removed; });
  }
  std::sort(out.begin(), out.end());
  out.erase(std::unique(out.begin(), out.end()), out.end());
  if (!t.fixed) {
    const auto fixed = [&](Id i) { return kind == DeleteKind::Insts ? d.cell(i).fixed : eng.router.has_kept(i); };
    kept = kind == DeleteKind::Routes ? static_cast<std::size_t>(std::count_if(out.begin(), out.end(), fixed)) : std::erase_if(out, fixed);
  }
  return out;
}

/// Removes cells; `cut`: the nets that lost a pin.
void remove_cells(Design& d, const std::vector<Id>& cells, std::vector<Id>& cut, RunControl* ctl) {
  std::vector<bool> gone(d.num_cells(), false);
  for (Id c : cells) {
    gone[static_cast<std::size_t>(c)] = true;
    for (Id p : d.cell_pins(c))
      if (const Id n = d.pin(p).net; n != kInvalidId) cut.push_back(n);
  }
  std::sort(cut.begin(), cut.end());
  cut.erase(std::unique(cut.begin(), cut.end()), cut.end());
  // Net by net from the end of its list: a net that loses many pins would
  // take time with the square of their number otherwise.
  std::vector<Id> pins;
  std::size_t k = 0;
  for (Id n : cut) {
    pins.assign(d.net_pins(n).rbegin(), d.net_pins(n).rend());
    for (Id p : pins) {
      check(ctl, k++);
      if (const Id c = d.pin(p).cell; c != kInvalidId && gone[static_cast<std::size_t>(c)]) d.disconnect_pin(p);
    }
  }
  for (Id c : cells) {
    check(ctl, k++);
    d.remove_cell(c);
  }
}

std::string count(std::size_t n, const char* one, const char* many) { return std::format("{} {}", n, n == 1 ? one : many); }

}  // namespace

std::span<const DeleteType> delete_types() { return kTypes; }

void UndoStep::begin(Design& design, const FlowEngines& eng, std::string what) {
  what_ = std::move(what);
  fitted_ = eng.router.complete() && eng.routed_version == design.version();
  serial_ = eng.route_serial();
  edits_ = std::make_unique<Transaction>(design);
}

void UndoStep::keep() {
  if (edits_ && edits_->active()) edits_->commit();
  edits_.reset();
  removed_ = {};
  statuses_ = {};
}

DeleteResult delete_objects(Design& design, FlowEngines& eng, DeleteKind kind, const DeleteTarget& target, UndoStep* undo, RunControl* ctl) {
  const auto t0 = Clock::now();
  DeleteResult r;
  UndoStep own;
  UndoStep& step = undo ? *undo : own;
  const std::vector<Id> ids = pick(design, eng, kind, target, r.kept_fixed);
  if (ctl) ctl->check_cancelled();
  step.begin(design, eng, std::string("delete ") + std::string(kTypes[static_cast<std::size_t>(kind)].name));
  // The design first: up to its end a cancel takes everything back.
  std::vector<Id> unroute;
  if (kind == DeleteKind::Insts) {
    std::vector<Id> cut;
    for (Id c : ids) r.macros += design.cell(c).is_macro;
    remove_cells(design, ids, cut, ctl);
    for (Id n : cut) {
      if (design.net_pins(n).size() >= 2) {
        ++r.outdated;
      } else {
        ++r.open;
        unroute.push_back(n);
      }
    }
  } else if (kind == DeleteKind::Nets) {
    for (std::size_t i = 0; i < ids.size(); ++i) {
      check(ctl, i);
      design.remove_net(ids[i]);
    }
  }
  if (kind != DeleteKind::Insts && target.all) {
    step.removed_ = eng.router.remove_all_routes(target.fixed);
    eng.routed_version = 0;
  } else {
    step.removed_ = eng.router.remove_routes(design, kind == DeleteKind::Insts ? unroute : ids, target.fixed && kind != DeleteKind::Insts);
  }
  r.unrouted = step.removed_.nets();
  r.objects = kind == DeleteKind::Routes ? r.unrouted : ids.size();
  if (kind != DeleteKind::Routes && !ids.empty()) {
    design.flush();
    // The other nets keep a route that fits.
    if (kind == DeleteKind::Nets && step.fitted_ && !target.all) eng.routed_version = design.version();
  }
  if (r.unrouted > 0) eng.routes_changed();
  step.serial_ = eng.route_serial();
  if (!undo || r.objects == 0) step.keep();
  r.seconds = since(t0);
  return r;
}

std::string delete_text(DeleteKind kind, const DeleteResult& r) {
  std::string t;
  const std::string fixed_wires = std::format("the fixed wires of {} stayed (fixed=yes deletes them too)", count(r.kept_fixed, "net", "nets"));
  const std::string fixed_nets = std::format("{} fixed wires and stayed (fixed=yes deletes them too)", count(r.kept_fixed, "net has", "nets have"));
  switch (kind) {
    case DeleteKind::Routes:
      if (r.objects == 0 && r.kept_fixed == 0) return "delete routes: no wires there, nothing deleted";
      if (r.objects == 0) return "delete routes: nothing deleted, " + fixed_wires;
      t = std::format("deleted the wires of {}; the next global_route makes new ones", count(r.objects, "net", "nets"));
      if (r.kept_fixed > 0) t += "; " + fixed_wires;
      break;
    case DeleteKind::Insts:
      if (r.objects == 0 && r.kept_fixed == 0) return "delete insts: no cells there, nothing deleted";
      if (r.objects == 0) return std::format("delete insts: nothing deleted, {} fixed (fixed=yes deletes fixed cells too)", count(r.kept_fixed, "cell is", "cells are"));
      t = "deleted " + count(r.objects, "cell", "cells");
      if (r.macros > 0) t += std::format(" ({})", count(r.macros, "macro", "macros"));
      if (r.kept_fixed > 0) t += std::format("; {} fixed and stayed (fixed=yes deletes fixed cells too)", count(r.kept_fixed, "cell is", "cells are"));
      if (r.outdated > 0) t += std::format("; {} lost a pin: the next global_route brings the wires up to date", count(r.outdated, "net", "nets"));
      if (r.open > 0) t += std::format("; {} left with fewer than two pins", count(r.open, "net is", "nets are"));
      break;
    case DeleteKind::Nets:
      if (r.objects == 0 && r.kept_fixed == 0) return "delete nets: no nets there, nothing deleted";
      if (r.objects == 0) return "delete nets: nothing deleted, " + fixed_nets;
      t = "deleted " + count(r.objects, "net", "nets");
      if (r.unrouted > 0) t += " with their wires";
      if (r.kept_fixed > 0) t += "; " + fixed_nets;
      break;
  }
  return t + std::format(", {:.3f} s", r.seconds);
}

UndoResult undo_edit(Design& design, FlowEngines& eng, UndoStep& step) {
  const auto t0 = Clock::now();
  UndoResult r;
  bool any = false;
  if (step.edits_) {
    any = step.edits_->size() > 0;
    step.edits_->rollback();
    step.edits_.reset();
    if (any) design.flush();
  }
  const bool same_routes = eng.route_serial() == step.serial_;
  if (const std::size_t n = step.removed_.nets(); n > 0) {
    const bool look = !same_routes && eng.router.routed();
    const double before = look ? eng.router.overflow_in(design.die()) : 0.0;
    r.routes = eng.router.restore_routes(std::move(step.removed_));
    r.routes_lost = n - r.routes;
    if (look && r.routes > 0) r.overflow_added = std::max(0.0, eng.router.overflow_in(design.die()) - before);
    if (r.routes > 0) eng.routes_changed();
  }
  r.same_wires = !any && r.routes == 0;
  if (step.statuses_.nets() > 0) {
    r.statuses = eng.router.restore_statuses(design, std::move(step.statuses_));
    if (r.statuses.wires) eng.routes_changed();
    if (r.statuses.outdated > 0) eng.routed_version = 0;
    r.same_wires = r.same_wires && !r.statuses.wires;
  }
  if (step.fitted_ && same_routes) eng.routed_version = design.version();
  r.seconds = since(t0);
  return r;
}

std::string undo_text(const UndoStep& step, const UndoResult& r) {
  std::string t = "undone: " + step.what();
  if (r.routes > 0) t += std::format(", {} the old wires again", count(r.routes, "net has", "nets have"));
  if (r.overflow_added > 0.01) t += std::format(" (overflow +{:.4g}: other wires took their tracks in between)", r.overflow_added);
  if (r.statuses.nets > 0) t += std::format(", the old status again for the wires of {}", count(r.statuses.nets, "net", "nets"));
  if (r.statuses.outdated > 0) t += std::format("; the next global_route makes the other wires of {}", count(r.statuses.outdated, "of them", "of them"));
  if (r.statuses.lost > 0) t += std::format(", but not those of {}: they were routed again in between", count(r.statuses.lost, "net", "nets"));
  if (r.routes_lost > 0) t += std::format(", but not the old wires of {}: the design was routed again in between", count(r.routes_lost, "net", "nets"));
  return t + std::format(", {:.3f} s", r.seconds);
}

}  // namespace hermes
