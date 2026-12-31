#include "hermes/db/design.hpp"
#include "hermes/par/parallel.hpp"

#include <algorithm>
#include <bit>
#include <stdexcept>
#include <string>

namespace hermes {

void DirtySet::truncate(Id n) {
  std::size_t keep = 0;
  for (Id id : ids_) {
    if (id < n) {
      ids_[keep++] = id;
    } else {
      bits_[static_cast<std::size_t>(id) >> 6] &= ~(std::uint64_t{1} << (id & 63));
    }
  }
  ids_.resize(keep);
}

// ---------------------------------------------------------------------------
// Construction, copy, move
// ---------------------------------------------------------------------------

Design::Design(std::string name) : name_(std::move(name)) {
  pending_.all = true;  // Everything is new.
  update_hooks();
}

Design::~Design() { release_loans(); }

void Design::take_cells() {
  loans_.cells.own(cells_);
  update_hooks();
}

// Snapshots may outlive these arrays: leave them the memory they read.
void Design::release_loans() noexcept {
  loans_.cells.release(cells_);
  loans_.nets.release(nets_);
  loans_.pins.release(pins_);
  loans_.net_pins.release(net_pins_);
  loans_.cell_pins.release(cell_pins_);
  loans_.io_pins.release(io_pins_);
  loans_.cell_names.release(cell_names_);
  loans_.net_names.release(net_names_);
  loans_.pin_names.release(pin_names_);
  loans_.pin_name_ids.release(pin_name_ids_);
  loans_.master_names.release(master_names_);
  loans_.cell_master.release(cell_master_);
}

Design::Design(const Design& o)
    : name_(o.name_),
      die_(o.die_),
      row_height_(o.row_height_),
      cells_(o.cells_),
      nets_(o.nets_),
      pins_(o.pins_),
      net_pins_(o.net_pins_),
      cell_pins_(o.cell_pins_),
      io_pins_(o.io_pins_),
      cell_names_(o.cell_names_),
      net_names_(o.net_names_),
      pin_names_(o.pin_names_),
      pin_name_ids_(o.pin_name_ids_),
      dbu_per_micron_(o.dbu_per_micron_),
      rows_(o.rows_),
      site_names_(o.site_names_),
      route_grid_(o.route_grid_),
      routing_layers_(o.routing_layers_),
      tracks_(o.tracks_),
      soft_blockages_(o.soft_blockages_),
      hard_blockages_(o.hard_blockages_),
      routing_blockages_(o.routing_blockages_),
      route_rules_(o.route_rules_),
      cell_edge_rules_(o.cell_edge_rules_),
      via_types_(o.via_types_),
      pg_(o.pg_),
      master_shapes_(o.master_shapes_),
      pin_shapes_(o.pin_shapes_),
      library_(o.library_),
      master_names_(o.master_names_),
      cell_master_(o.cell_master_),
      tracking_(o.tracking_),
      version_(o.version_) {
  pending_.all = true;
  pending_.structure = pending_.floorplan = true;
  update_hooks();
}

Design& Design::operator=(const Design& o) {
  if (this != &o) {
    Design tmp(o);
    *this = std::move(tmp);
  }
  return *this;
}

Design::Design(Design&& o) noexcept
    : name_(std::move(o.name_)),
      die_(o.die_),
      row_height_(o.row_height_),
      cells_(std::move(o.cells_)),
      nets_(std::move(o.nets_)),
      pins_(std::move(o.pins_)),
      net_pins_(std::move(o.net_pins_)),
      cell_pins_(std::move(o.cell_pins_)),
      io_pins_(std::move(o.io_pins_)),
      cell_names_(std::move(o.cell_names_)),
      net_names_(std::move(o.net_names_)),
      pin_names_(std::move(o.pin_names_)),
      pin_name_ids_(std::move(o.pin_name_ids_)),
      dbu_per_micron_(o.dbu_per_micron_),
      rows_(std::move(o.rows_)),
      site_names_(std::move(o.site_names_)),
      route_grid_(std::move(o.route_grid_)),
      routing_layers_(std::move(o.routing_layers_)),
      tracks_(std::move(o.tracks_)),
      soft_blockages_(std::move(o.soft_blockages_)),
      hard_blockages_(std::move(o.hard_blockages_)),
      routing_blockages_(std::move(o.routing_blockages_)),
      route_rules_(std::move(o.route_rules_)),
      cell_edge_rules_(std::move(o.cell_edge_rules_)),
      via_types_(std::move(o.via_types_)),
      pg_(std::move(o.pg_)),
      master_shapes_(std::move(o.master_shapes_)),
      pin_shapes_(std::move(o.pin_shapes_)),
      library_(std::move(o.library_)),
      master_names_(std::move(o.master_names_)),
      cell_master_(std::move(o.cell_master_)),
      tracking_(o.tracking_),
      version_(o.version_) {
  loans_ = std::move(o.loans_);
  pending_.all = true;
  pending_.structure = pending_.floorplan = true;
  update_hooks();
}

Design& Design::operator=(Design&& o) noexcept {
  if (this == &o) return *this;
  // Listeners subscribed to *this keep listening: they see `all` next flush.
  release_loans();
  loans_ = std::move(o.loans_);
  name_ = std::move(o.name_);
  die_ = o.die_;
  row_height_ = o.row_height_;
  cells_ = std::move(o.cells_);
  nets_ = std::move(o.nets_);
  pins_ = std::move(o.pins_);
  net_pins_ = std::move(o.net_pins_);
  cell_pins_ = std::move(o.cell_pins_);
  io_pins_ = std::move(o.io_pins_);
  cell_names_ = std::move(o.cell_names_);
  net_names_ = std::move(o.net_names_);
  pin_names_ = std::move(o.pin_names_);
  pin_name_ids_ = std::move(o.pin_name_ids_);
  dbu_per_micron_ = o.dbu_per_micron_;
  rows_ = std::move(o.rows_);
  site_names_ = std::move(o.site_names_);
  route_grid_ = std::move(o.route_grid_);
  routing_layers_ = std::move(o.routing_layers_);
  tracks_ = std::move(o.tracks_);
  soft_blockages_ = std::move(o.soft_blockages_);
  hard_blockages_ = std::move(o.hard_blockages_);
  routing_blockages_ = std::move(o.routing_blockages_);
  route_rules_ = std::move(o.route_rules_);
  cell_edge_rules_ = std::move(o.cell_edge_rules_);
  via_types_ = std::move(o.via_types_);
  pg_ = std::move(o.pg_);
  master_shapes_ = std::move(o.master_shapes_);
  pin_shapes_ = std::move(o.pin_shapes_);
  library_ = std::move(o.library_);
  master_names_ = std::move(o.master_names_);
  cell_master_ = std::move(o.cell_master_);
  tracking_ = o.tracking_;
  undo_.clear();
  undo_marks_.clear();
  undo_rects_.clear();
  pending_.clear();
  pending_.all = true;
  pending_.structure = pending_.floorplan = true;
  update_hooks();
  return *this;
}

void Design::bad_id(const char* what, Id id) {
  throw std::out_of_range(std::string("Design: bad ") + what + " id " + std::to_string(id));
}

// ---------------------------------------------------------------------------
// Floorplan
// ---------------------------------------------------------------------------

void Design::set_die(const Rect& die) {
  if (in_transaction()) {
    undo_rects_.push_back(die_);
    record(kDie, kInvalidId, kInvalidId, static_cast<Dbu>(undo_rects_.size() - 1));
  }
  die_ = die;
  pending_.floorplan = true;
}

void Design::set_row_height(Dbu h) {
  record(kRowHeight, kInvalidId, kInvalidId, row_height_);
  row_height_ = h;
  pending_.floorplan = true;
}

void Design::set_dbu_per_micron(double v) {
  dbu_per_micron_ = v;
  pending_.floorplan = true;
}

void Design::set_rows(std::vector<Row> rows) {
  rows_ = std::move(rows);
  if (!rows_.empty()) {
    // Most common row height (ties: the smaller one).
    std::vector<Dbu> h;
    h.reserve(rows_.size());
    for (const Row& r : rows_) h.push_back(r.site_height);
    std::sort(h.begin(), h.end());
    Dbu best = h[0];
    std::size_t best_n = 0;
    for (std::size_t i = 0; i < h.size();) {
      std::size_t j = i;
      while (j < h.size() && h[j] == h[i]) ++j;
      if (j - i > best_n) {
        best_n = j - i;
        best = h[i];
      }
      i = j;
    }
    set_row_height(best);
  }
  pending_.floorplan = true;
}

void Design::set_route_grid(RouteGrid g) {
  check_layer_count(g.num_layers);
  route_grid_ = std::move(g);
  pending_.floorplan = true;
}

void Design::set_routing_layers(std::vector<RoutingLayer> layers) {
  check_layer_count(static_cast<long long>(layers.size()));
  routing_layers_ = std::move(layers);
  pending_.floorplan = true;
}

void Design::set_tracks(std::vector<TrackGrid> tracks) {
  tracks_ = std::move(tracks);
  pending_.floorplan = true;
}

void Design::set_soft_blockages(std::vector<Rect> rects) {
  soft_blockages_ = std::move(rects);
  pending_.floorplan = true;
}

void Design::set_routing_blockages(std::vector<RoutingBlockage> blockages) {
  routing_blockages_ = std::move(blockages);
  pending_.floorplan = true;
}

void Design::set_hard_blockages(std::vector<Rect> rects) {
  hard_blockages_ = std::move(rects);
  pending_.floorplan = true;
}

void Design::set_route_rules(std::vector<RouteRule> rules) {
  route_rules_ = std::move(rules);
  pending_.floorplan = true;
}

void Design::set_cell_edge_rules(CellEdgeRules rules) {
  const std::size_t n = static_cast<std::size_t>(std::max(0, rules.num_classes));
  bool ok = rules.gaps.size() == n * n;
  for (const auto* v : {&rules.left, &rules.right})
    for (std::int32_t c : *v) ok = ok && c >= 0 && static_cast<std::size_t>(c) < std::max<std::size_t>(n, 1);
  if (!ok) throw std::invalid_argument("Design: inconsistent cell edge rules");
  cell_edge_rules_ = std::move(rules);
  pending_.floorplan = true;
}

void Design::set_pin_shapes(std::shared_ptr<const PinShapes> shapes) {
  if (shapes) {
    bool ok = !shapes->begin.empty() && shapes->begin.front() == 0 && shapes->begin.back() == shapes->boxes.size() &&
              std::is_sorted(shapes->begin.begin(), shapes->begin.end());
    for (const PinShapes::Box& b : shapes->boxes)
      ok = ok && b.xlo <= b.xhi && b.ylo <= b.yhi && b.layer >= 0 && static_cast<std::size_t>(b.layer) < routing_layers_.size();
    if (!ok) throw std::invalid_argument("Design: inconsistent pin shapes");
    if (shapes->boxes.empty()) shapes.reset();
  }
  pin_shapes_ = std::move(shapes);
  pending_.floorplan = true;
}

void Design::set_pin_shape(Id pin, std::int32_t shape) {
  const std::size_t n = pin_shapes_ ? pin_shapes_->size() : 0;
  if (pin < 0 || static_cast<std::size_t>(pin) >= pins_.size() || shape < -1 || (shape >= 0 && static_cast<std::size_t>(shape) >= n))
    throw std::out_of_range("Design: set_pin_shape");
  edit_pins()[static_cast<std::size_t>(pin)].shape = shape;
  if (tracking_active()) pending_.pins.mark(pin);
  pending_.floorplan = true;
}

void Design::set_via_types(std::shared_ptr<const ViaTypes> types) {
  if (types && types->empty()) types.reset();
  if (types) types->check(routing_layers_.size());
  if (pg_)
    for (const auto& v : pg_->vias)
      if (!types || static_cast<std::size_t>(v.type) >= types->size()) throw std::invalid_argument("Design: a via type in use is missing");
  via_types_ = std::move(types);
  pending_.floorplan = true;
}

std::int32_t Design::add_via_types(std::vector<ViaType> types) {
  auto t = via_types_ ? std::make_shared<ViaTypes>(*via_types_) : std::make_shared<ViaTypes>();
  const auto first = static_cast<std::int32_t>(t->size());
  for (ViaType& v : types) t->add(std::move(v));
  t->check(routing_layers_.size());
  via_types_ = std::move(t);  // Nothing that is placed changes, so there is nothing to flush.
  return first;
}

void Design::set_pg(std::shared_ptr<const PgNetwork> pg) {
  if (pg && pg->empty()) pg.reset();
  if (pg) {
    const auto in = [](std::int32_t i, std::size_t n) { return i >= 0 && static_cast<std::size_t>(i) < n; };
    const std::size_t nl = routing_layers_.size(), nn = pg->nets.size(), nv = via_types_ ? via_types_->size() : 0;
    bool ok = true;
    for (const auto& w : pg->wires) ok = ok && in(w.layer, nl) && in(w.net, nn);
    for (const auto& v : pg->vias) ok = ok && in(v.type, nv) && in(v.net, nn);
    for (const auto& t : pg->spacing) ok = ok && t.spacing.size() == t.widths.size() * t.lengths.size();
    if (!ok) throw std::invalid_argument("Design: inconsistent power/ground shapes");
  }
  pg_ = std::move(pg);
  pending_.floorplan = true;
}

void Design::set_master_shapes(std::shared_ptr<const MasterShapes> shapes) {
  if (shapes && shapes->empty()) shapes.reset();
  if (shapes) {
    bool ok = true;
    for (const auto& s : shapes->shapes) ok = ok && s.layer >= 0 && static_cast<std::size_t>(s.layer) < routing_layers_.size();
    for (const auto& m : shapes->masters) ok = ok && m.begin <= m.end && m.obs_end <= m.end && m.end <= shapes->shapes.size();
    for (const auto& t : shapes->spacing) ok = ok && t.spacing.size() == t.widths.size() * t.lengths.size();
    if (!ok) throw std::invalid_argument("Design: inconsistent shapes of library cells");
  }
  master_shapes_ = std::move(shapes);
  pending_.floorplan = true;
}

void Design::set_library(std::shared_ptr<const CellLibrary> library) {
  if (library) {
    const auto n = static_cast<std::int32_t>(pin_shapes_ ? pin_shapes_->size() : 0);
    bool ok = library->masters.size() <= master_names_.size();
    for (const auto& m : library->masters) ok = ok && m.begin <= m.end && m.end <= library->pins.size();
    for (const auto& p : library->pins) {
      ok = ok && p.name >= 0 && static_cast<std::size_t>(p.name) < pin_names_.size();
      for (std::int32_t s : p.shape) ok = ok && s >= -1 && s < n;
    }
    if (!ok) throw std::invalid_argument("Design: inconsistent cell library");
  }
  library_ = std::move(library);
}

void Design::set_cell_master(Id cell, std::string_view master) {
  const std::size_t c = check_cell(cell);
  // Look the name up first: `master` may point into this very table.
  Id m = master.empty() ? kInvalidId : master_names_.find(master);
  if (m == kInvalidId && !master.empty()) m = edit_master_names().intern(master);
  std::vector<Id>& of_cell = edit_cell_master();
  if (of_cell.size() <= c) of_cell.resize(cells_.size(), kInvalidId);
  if (of_cell[c] == m) return;
  record(kMaster, cell, kInvalidId, of_cell[c]);
  put_master(cell, m);
}

void Design::put_master(Id cell, Id master) {
  edit_cell_master()[static_cast<std::size_t>(cell)] = master;
  pending_.master_records = true;
  if (tracking_active()) {
    pending_.cells.mark(cell);
    pending_.masters.mark(cell);
  }
}

bool Design::can_swap_master(Id cell, Id master) const {
  const std::size_t c = check_cell(cell);
  if (!library_ || c >= cell_master_.size() || cells_[c].removed) return false;
  const CellLibrary::Master *now = library_->find(cell_master_[c]), *next = library_->find(master);
  if (!now || !next || now->height != next->height || CellLibrary::slot(cells_[c].orient) < 0) return false;
  const auto to = library_->pins_of(*next);
  for (Id p : cell_pins_.list(cell)) {
    const Id name = pin_name_ids_[static_cast<std::size_t>(p)];
    if (std::none_of(to.begin(), to.end(), [&](const CellLibrary::MasterPin& q) { return q.name == name; })) return false;
  }
  return true;
}

void Design::swap_master(Id cell, Id master) {
  if (!can_swap_master(cell, master)) throw std::invalid_argument("swap_master: the library cell does not fit");
  const std::size_t c = check_cell(cell);
  if (cell_master_[c] == master) return;
  const CellLibrary::Master& m = *library_->find(master);
  const auto slot = static_cast<std::size_t>(CellLibrary::slot(cells_[c].orient));
  resize_cell(cell, m.width, m.height);
  record(kMaster, cell, kInvalidId, cell_master_[c]);
  put_master(cell, master);
  for (Id p : cell_pins_.list(cell)) {
    const Id name = pin_name_ids_[static_cast<std::size_t>(p)];
    for (const CellLibrary::MasterPin& q : library_->pins_of(m)) {
      if (q.name != name) continue;
      set_pin_offset(p, q.at[slot]);
      if (pins_[static_cast<std::size_t>(p)].shape != q.shape[slot]) {
        record(kPinShape, p, kInvalidId, pins_[static_cast<std::size_t>(p)].shape);
        edit_pins()[static_cast<std::size_t>(p)].shape = q.shape[slot];
      }
      break;
    }
  }
}

Id Design::add_library_cell(std::string_view name, Id master, Point loc, Orient orient) {
  const CellLibrary::Master* m = library_ ? library_->find(master) : nullptr;
  const int slot = CellLibrary::slot(orient);
  if (!m || slot < 0) throw std::invalid_argument("add_library_cell: no such library cell or orientation");
  const Id id = add_cell(name, m->width, m->height);
  Cell& c = edit_cells()[static_cast<std::size_t>(id)];
  c.loc = loc;
  c.orient = orient;
  c.placed = true;
  std::vector<Id>& of_cell = edit_cell_master();
  of_cell.resize(cells_.size(), kInvalidId);
  of_cell[static_cast<std::size_t>(id)] = master;  // goes with the cell when that is undone
  for (const CellLibrary::MasterPin& q : library_->pins_of(*m)) {
    const Id p = add_pin(id, pin_names_.name(q.name), q.at[static_cast<std::size_t>(slot)], q.dir);
    edit_pins()[static_cast<std::size_t>(p)].shape = q.shape[static_cast<std::size_t>(slot)];
  }
  return id;
}

// ---------------------------------------------------------------------------
// Netlist editing
// ---------------------------------------------------------------------------

void Design::mark_structure() { pending_.structure = true; }

Id Design::add_cell(std::string_view name, Dbu width, Dbu height, bool is_macro) {
  if (cell_names_.contains(name)) {
    throw std::invalid_argument("add_cell: duplicate cell name '" + std::string(name) + "'");
  }
  if (cells_.size() >= static_cast<std::size_t>(INT32_MAX)) throw std::length_error("too many cells");
  const Id id = edit_cell_names().add(name);
  Cell c;
  c.width = width;
  c.height = height;
  c.is_macro = is_macro;
  edit_cells().push_back(c);
  edit_cell_pins().add_list();
  record(kAddCell, id);
  if (tracking_active()) pending_.cells.mark(id);
  mark_structure();
  return id;
}

Id Design::add_net(std::string_view name) {
  if (net_names_.contains(name)) {
    throw std::invalid_argument("add_net: duplicate net name '" + std::string(name) + "'");
  }
  if (nets_.size() >= static_cast<std::size_t>(INT32_MAX)) throw std::length_error("too many nets");
  const Id id = edit_net_names().add(name);
  edit_nets().emplace_back();
  edit_net_pins().add_list();
  record(kAddNet, id);
  if (tracking_active()) pending_.nets.mark(id);
  mark_structure();
  return id;
}

Id Design::add_pin(Id cell, std::string_view pin_name, Point offset, PinDir dir) {
  if (cell != kInvalidId) {
    check_cell(cell);
    if (cells_[cell].removed) throw std::logic_error("add_pin: cell is removed");
  }
  if (pins_.size() >= static_cast<std::size_t>(INT32_MAX)) throw std::length_error("too many pins");
  Pin p;
  p.cell = cell;
  p.offset = offset;
  p.dir = dir;
  // Look the name up first: `pin_name` may point into this very table.
  Id name_id = pin_names_.find(pin_name);
  if (name_id == kInvalidId) name_id = edit_pin_names().intern(pin_name);
  const Id pid = static_cast<Id>(pins_.size());
  edit_pins().push_back(p);
  edit_pin_name_ids().push_back(name_id);
  if (cell != kInvalidId) {
    edit_cell_pins().push_back(cell, pid);
  } else {
    edit_io_pins().push_back(pid);
  }
  record(kAddPin, pid);
  if (tracking_active()) {
    pending_.pins.mark(pid);
    if (cell != kInvalidId) pending_.cells.mark(cell);
  }
  mark_structure();
  return pid;
}

Id Design::connect(Id cell, Id net, std::string_view pin_name, Point offset, PinDir dir) {
  check_net(net);  // Validate before creating anything.
  const Id pid = add_pin(cell, pin_name, offset, dir);
  connect_pin(pid, net);
  return pid;
}

void Design::connect_pin(Id pin, Id net) {
  check_pin(pin);
  check_net(net);
  const Pin& p = pins_[pin];
  if (p.net != kInvalidId) throw std::logic_error("connect_pin: pin is already connected");
  if (nets_[net].removed) throw std::logic_error("connect_pin: net is removed");
  if (p.cell != kInvalidId && cells_[p.cell].removed) {
    throw std::logic_error("connect_pin: pin's cell is removed");
  }
  edit_net_pins().push_back(net, pin);
  edit_pins()[pin].net = net;
  record(kConnect, pin, net);
  if (tracking_active()) {
    pending_.pins.mark(pin);
    pending_.nets.mark(net);
  }
  mark_structure();
}

void Design::detach(Id pin, Id net, std::uint32_t pos) {
  edit_net_pins().erase_at(net, pos);
  edit_pins()[pin].net = kInvalidId;
}

void Design::disconnect_pin(Id pin) {
  check_pin(pin);
  const Id net = pins_[pin].net;
  if (net == kInvalidId) return;
  const std::uint32_t pos = net_pins_.find(net, pin);
  record(kDisconnect, pin, net, pos);
  detach(pin, net, pos);
  if (tracking_active()) {
    pending_.pins.mark(pin);
    pending_.nets.mark(net);
  }
  mark_structure();
}

void Design::remove_cell(Id cell) {
  check_cell(cell);
  if (cells_[cell].removed) throw std::logic_error("remove_cell: already removed");
  // Disconnecting edits net lists only, so the cell's pin list stays valid.
  for (Id p : cell_pins_.list(cell)) disconnect_pin(p);
  edit_cell_names().erase(cell);
  edit_cells()[cell].removed = true;
  record(kRemoveCell, cell);
  if (tracking_active()) pending_.cells.mark(cell);
  mark_structure();
}

void Design::remove_net(Id net) {
  check_net(net);
  if (nets_[net].removed) throw std::logic_error("remove_net: already removed");
  // Last pin first: each disconnect is then an O(1) erase at the list end.
  while (net_pins_.size(net) > 0) disconnect_pin(net_pins_.list(net).back());
  edit_net_names().erase(net);
  edit_nets()[net].removed = true;
  record(kRemoveNet, net);
  if (tracking_active()) pending_.nets.mark(net);
  mark_structure();
}

// ---------------------------------------------------------------------------
// Attribute edits
// ---------------------------------------------------------------------------

void Design::on_cell_edit(Id cell, Op op, Dbu a, Dbu b) {
  own_cells();
  record(op, cell, kInvalidId, a, b);
  if (tracking_active()) pending_.cells.mark(cell);
}

void Design::set_pin_offset(Id pin, Point offset) {
  check_pin(pin);
  Pin& p = edit_pins()[pin];
  record(kPinOffset, pin, kInvalidId, p.offset.x, p.offset.y);
  p.offset = offset;
  pending_.pin_records = true;
  if (tracking_active()) pending_.pins.mark(pin);
}

void Design::set_net_weight(Id net, double weight) {
  check_net(net);
  record(kNetWeight, net, kInvalidId, std::bit_cast<Dbu>(nets_[net].weight));
  edit_nets()[net].weight = weight;
  pending_.net_records = true;
  if (tracking_active()) {
    pending_.nets.mark(net);
    pending_.net_data.mark(net);
  }
}

void Design::set_net_rule(Id net, Id rule) {
  check_net(net);
  if (rule != kInvalidId && static_cast<std::size_t>(static_cast<std::uint32_t>(rule)) >= route_rules_.size())
    bad_id("route rule", rule);
  if (nets_[net].rule == rule) return;
  record(kNetRule, net, kInvalidId, nets_[net].rule);
  edit_nets()[net].rule = rule;
  pending_.net_records = true;
  if (tracking_active()) {
    pending_.nets.mark(net);
    pending_.net_data.mark(net);
  }
}

void Design::set_net_layers(Id net, int min_layer, int max_layer, LayersBy by) {
  check_net(net);
  const int n = static_cast<int>(std::min<std::size_t>(std::max<std::size_t>(routing_layers_.size(), static_cast<std::size_t>(std::max(0, route_grid_.num_layers))), kMaxRoutingLayers));
  if (min_layer < -1 || max_layer < -1 || min_layer >= n || max_layer >= n || (max_layer >= 0 && min_layer > max_layer))
    throw std::invalid_argument("set_net_layers: no such layers");
  const Net& now = nets_[static_cast<std::size_t>(net)];
  const bool any = min_layer >= 0 || max_layer >= 0;
  if (any == (by == LayersBy::GivenUp)) by = any ? LayersBy::Hermes : by;  // given up is without layers
  if (!any && by == LayersBy::Hermes) by = LayersBy::User;
  if (now.min_layer == min_layer && now.max_layer == max_layer && now.layers_by == by) return;
  record(kNetLayers, net, static_cast<Id>(now.layers_by), now.min_layer, now.max_layer);
  Net& e = edit_nets()[static_cast<std::size_t>(net)];
  e.min_layer = min_layer;
  e.max_layer = max_layer;
  e.layers_by = by;
  pending_.net_records = true;
  if (tracking_active()) {
    pending_.nets.mark(net);
    pending_.net_data.mark(net);
  }
}

void Design::reserve(std::size_t num_cells, std::size_t num_nets, std::size_t num_pins) {
  edit_cells().reserve(num_cells);
  edit_cell_names().reserve(num_cells);
  edit_cell_pins().reserve(num_cells, num_pins);
  edit_nets().reserve(num_nets);
  edit_net_names().reserve(num_nets);
  edit_net_pins().reserve(num_nets, num_pins);
  edit_pins().reserve(num_pins);
  edit_pin_name_ids().reserve(num_pins);
}

void Design::compact() {
  if (net_pins_.wasted_slots()) edit_net_pins().compact();
  if (cell_pins_.wasted_slots()) edit_cell_pins().compact();
  mark_structure();
}

// ---------------------------------------------------------------------------
// Queries
// ---------------------------------------------------------------------------

Id Design::find_pin(Id cell_id, std::string_view pin_name) const {
  const Id nid = pin_names_.find(pin_name);
  if (nid == kInvalidId) return kInvalidId;
  const std::span<const Id> candidates =
      cell_id == kInvalidId ? std::span<const Id>(io_pins_) : cell_pins(cell_id);
  for (Id pid : candidates) {
    if (pin_name_ids_[pid] == nid) return pid;
  }
  return kInvalidId;
}

std::size_t Design::name_memory_bytes() const {
  return cell_names_.memory_bytes() + net_names_.memory_bytes() + pin_names_.memory_bytes() +
         pin_name_ids_.capacity() * sizeof(Id);
}

std::size_t Design::memory_bytes() const {
  return cells_.capacity() * sizeof(Cell) + nets_.capacity() * sizeof(Net) +
         pins_.capacity() * sizeof(Pin) + net_pins_.memory_bytes() + cell_pins_.memory_bytes() +
         io_pins_.capacity() * sizeof(Id) + name_memory_bytes() + pending_.cells.memory_bytes() +
         pending_.nets.memory_bytes() + pending_.pins.memory_bytes() +
         undo_.capacity() * sizeof(UndoRecord) + (pg_ ? pg_->memory_bytes() : 0) + (via_types_ ? via_types_->memory_bytes() : 0) +
         (pin_shapes_ ? pin_shapes_->memory_bytes() : 0);
}

// ---------------------------------------------------------------------------
// Change tracking
// ---------------------------------------------------------------------------

void Design::set_tracking(bool on) {
  tracking_ = on;
  if (!on) {
    pending_.cells.clear();
    pending_.nets.clear();
    pending_.pins.clear();
    pending_.net_data.clear();
    pending_.masters.clear();
    pending_.all = true;
  }
  update_hooks();
}

void Design::move_cells(std::span<const Id> ids, std::span<const Point> locs) {
  if (ids.size() != locs.size()) throw std::invalid_argument("move_cells: size mismatch");
  for (Id id : ids) check_cell(id);
  own_cells();
  if (hooks_) {
    for (std::size_t i = 0; i < ids.size(); ++i) move_cell(ids[i], locs[i]);
    return;
  }
  par::parallel_for(0, ids.size(), 16384, [&](std::size_t lo, std::size_t hi) {
    for (std::size_t i = lo; i < hi; ++i) cells_[static_cast<std::size_t>(ids[i])].loc = locs[i];
  });
}

std::uint64_t Design::flush() {
  if (pending_.structure) {
    // An undo may have popped objects that were marked.
    pending_.cells.truncate(static_cast<Id>(cells_.size()));
    pending_.nets.truncate(static_cast<Id>(nets_.size()));
    pending_.net_data.truncate(static_cast<Id>(nets_.size()));
    pending_.masters.truncate(static_cast<Id>(cells_.size()));
    pending_.pins.truncate(static_cast<Id>(pins_.size()));
  }
  if (!pending_.all) {
    // Nets touched through their pins: once per dirty cell/pin, not per move.
    if (pending_.cells.size() * 8 > cells_.size()) {
      // Many dirty cells: one sequential pass over the pins beats chasing
      // each cell's pins through the (randomly ordered) pin array.
      for (const Pin& p : pins_) {
        if (p.net != kInvalidId && p.cell != kInvalidId && pending_.cells.test(p.cell)) {
          pending_.nets.mark(p.net);
        }
      }
    } else {
      for (Id c : pending_.cells.ids()) {
        for (Id p : cell_pins_.list(c)) {
          const Id n = pins_[p].net;
          if (n != kInvalidId) pending_.nets.mark(n);
        }
      }
    }
    for (Id p : pending_.pins.ids()) {
      const Id n = pins_[p].net;
      if (n != kInvalidId) pending_.nets.mark(n);
    }
  }
  pending_.version = ++version_;
  for (DesignListener* l : listeners_) l->on_flush(*this, pending_);
  pending_.clear();
  pending_.all = !tracking_;
  update_hooks();
  return version_;
}

void Design::subscribe(DesignListener* l) {
  if (std::find(listeners_.begin(), listeners_.end(), l) == listeners_.end()) {
    listeners_.push_back(l);
  }
}

void Design::unsubscribe(DesignListener* l) { std::erase(listeners_, l); }

// ---------------------------------------------------------------------------
// Undo
// ---------------------------------------------------------------------------

void Design::undo_to(std::size_t mark) {
  while (undo_.size() > mark) {
    const UndoRecord r = undo_.back();
    undo_.pop_back();
    undo_one(r);
  }
}

void Design::undo_one(const UndoRecord& r) {
  const bool track = tracking_active();
  auto dirty_cell = [&](Id c) {
    if (track && c != kInvalidId) pending_.cells.mark(c);
  };
  auto dirty_pin_net = [&](Id p, Id n) {
    if (!track) return;
    pending_.pins.mark(p);
    pending_.nets.mark(n);
  };
  switch (r.op) {
    case kMove:
      edit_cells()[r.id].loc = {r.a, r.b};
      dirty_cell(r.id);
      break;
    case kResize:
      edit_cells()[r.id].width = r.a;
      edit_cells()[r.id].height = r.b;
      dirty_cell(r.id);
      break;
    case kFixed:
      edit_cells()[r.id].fixed = r.a != 0;
      dirty_cell(r.id);
      break;
    case kOrient:
      edit_cells()[r.id].orient = static_cast<Orient>(r.a);
      dirty_cell(r.id);
      break;
    case kPlaced:
      edit_cells()[r.id].placed = r.a != 0;
      dirty_cell(r.id);
      break;
    case kPinOffset:
      edit_pins()[r.id].offset = {r.a, r.b};
      pending_.pin_records = true;
      if (track) pending_.pins.mark(r.id);
      break;
    case kNetWeight:
      edit_nets()[r.id].weight = std::bit_cast<double>(r.a);
      pending_.net_records = true;
      if (track) {
        pending_.nets.mark(r.id);
        pending_.net_data.mark(r.id);
      }
      break;
    case kNetRule:
      edit_nets()[r.id].rule = static_cast<Id>(r.a);
      pending_.net_records = true;
      if (track) {
        pending_.nets.mark(r.id);
        pending_.net_data.mark(r.id);
      }
      break;
    case kNetLayers:
      edit_nets()[r.id].min_layer = static_cast<int>(r.a);
      edit_nets()[r.id].max_layer = static_cast<int>(r.b);
      edit_nets()[r.id].layers_by = static_cast<LayersBy>(r.aux);
      pending_.net_records = true;
      if (track) {
        pending_.nets.mark(r.id);
        pending_.net_data.mark(r.id);
      }
      break;
    case kMaster:
      put_master(r.id, static_cast<Id>(r.a));
      break;
    case kPinShape:
      edit_pins()[r.id].shape = static_cast<std::int32_t>(r.a);
      pending_.pin_records = true;
      if (track) pending_.pins.mark(r.id);
      break;
    case kAddCell:
      edit_cells().pop_back();
      if (cell_master_.size() > cells_.size()) edit_cell_master().resize(cells_.size());
      edit_cell_pins().pop_list();
      edit_cell_names().pop_back();
      mark_structure();
      break;
    case kAddNet:
      edit_nets().pop_back();
      edit_net_pins().pop_list();
      edit_net_names().pop_back();
      mark_structure();
      break;
    case kAddPin: {
      const Pin p = pins_.back();
      if (p.cell != kInvalidId) {
        edit_cell_pins().erase_at(p.cell, cell_pins_.size(p.cell) - 1);
        dirty_cell(p.cell);
      } else {
        edit_io_pins().pop_back();
      }
      edit_pins().pop_back();
      edit_pin_name_ids().pop_back();
      mark_structure();
      break;
    }
    case kConnect:
      detach(r.id, r.aux, net_pins_.size(r.aux) - 1);
      dirty_pin_net(r.id, r.aux);
      mark_structure();
      break;
    case kDisconnect:
      edit_net_pins().insert(r.aux, static_cast<std::uint32_t>(r.a), r.id);
      edit_pins()[r.id].net = r.aux;
      dirty_pin_net(r.id, r.aux);
      mark_structure();
      break;
    case kRemoveCell:
      edit_cells()[r.id].removed = false;
      edit_cell_names().restore(r.id);
      dirty_cell(r.id);
      mark_structure();
      break;
    case kRemoveNet:
      edit_nets()[r.id].removed = false;
      edit_net_names().restore(r.id);
      if (track) pending_.nets.mark(r.id);
      mark_structure();
      break;
    case kDie:
      die_ = undo_rects_[static_cast<std::size_t>(r.a)];
      undo_rects_.resize(static_cast<std::size_t>(r.a));
      pending_.floorplan = true;
      break;
    case kRowHeight:
      row_height_ = r.a;
      pending_.floorplan = true;
      break;
  }
}

// ---------------------------------------------------------------------------
// Transaction
// ---------------------------------------------------------------------------

Transaction::Transaction(Design& design) : d_(&design), mark_(design.undo_.size()) {
  d_->undo_marks_.push_back(mark_);
  depth_ = d_->undo_marks_.size();
  d_->update_hooks();
}

Transaction::~Transaction() {
  if (!active_) return;
  try {
    rollback();
  } catch (...) {  // Never throw from a destructor.
  }
}

std::size_t Transaction::size() const { return active_ ? d_->undo_.size() - mark_ : 0; }

void Transaction::end() {
  if (!active_) throw std::logic_error("Transaction: already committed or rolled back");
  if (d_->undo_marks_.size() != depth_) {
    throw std::logic_error("Transaction: an inner transaction is still open");
  }
  d_->undo_marks_.pop_back();
  if (d_->undo_marks_.empty()) {
    d_->undo_.clear();
    d_->undo_rects_.clear();
  }
  active_ = false;
  d_->update_hooks();
}

void Transaction::commit() { end(); }

void Transaction::rollback() {
  if (active_ && d_->undo_marks_.size() == depth_) d_->undo_to(mark_);
  end();
}

}  // namespace hermes
