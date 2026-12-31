#pragma once

// What is selected: any number of cells, nets, pins and metal shapes.
//
// One object is a Selection. Several are a SelectionSet, which is immutable
// once built and shared by pointer, so the UI thread, the worker and a step
// can hold it at the same time. Finding objects (names with wildcards, a
// box), adding them up and making the highlight take time that grows with
// the design, so the GUI has a SelectionWorker do it on its own thread;
// without a window the same functions run in place.

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

#include "gui/scene/layers.hpp"
#include "gui/scene/scene.hpp"
#include "hermes/db/snapshot.hpp"
#include "hermes/route/route_shapes.hpp"

namespace hermes::gui {

/// One selected object.
struct Selection {
  PickResult::Kind kind = PickResult::Kind::None;
  Id id = kInvalidId;
  std::int32_t part = -1;   ///< PickResult::part.
  bool empty() const { return kind == PickResult::Kind::None; }
  bool operator==(const Selection&) const = default;
};

/// Any number of objects. Ids are sorted, each once.
struct SelectionSet {
  std::vector<Id> cells, nets, pins;
  std::vector<Selection> metal;   ///< Power/ground shapes and obstructions, in the order they were added.
  std::size_t size() const { return cells.size() + nets.size() + pins.size() + metal.size(); }
  bool empty() const { return size() == 0; }
  bool contains(const Selection& s) const;
  /// Object i < size(): cells, then nets, pins and metal.
  Selection at(std::size_t i) const;
  bool operator==(const SelectionSet&) const = default;
};
SelectionSet make_selection_set(const Selection& s);
/// The set without cells and nets that the design no longer has (and their
/// pins and obstructions). `set` itself if all are there.
std::shared_ptr<const SelectionSet> drop_removed(const DesignSnapshot& snap, const std::shared_ptr<const SelectionSet>& set);

/// A change of the selection.
struct SelectionRequest {
  enum class Op : std::uint8_t { Replace, Add, Remove, Toggle } op = Op::Replace;
  /// Names and `region` select objects of this kind.
  bool nets = false;
  /// Exact names, or patterns with * and ? (a name that exists wins over
  /// its reading as a pattern). A name without a match is an error, and the
  /// selection stays as it was.
  std::vector<std::string> names;
  /// Only cells wholly inside, or nets with all their pins inside. With
  /// `names`: those of them that are.
  std::optional<Rect> region;
  /// These objects (a click).
  std::vector<Selection> objects;
  /// The mouse drew `region`: takes what is shown and can be picked. Cells,
  /// macros and I/O pins wholly inside, and nets with a wire inside.
  struct Box {
    LayerSet layers;
    bool only_ndr = false;
  };
  std::optional<Box> box;
  bool zoom = false;              ///< Then show the selection.
};

bool has_wildcard(std::string_view name);
/// Glob with * and ?; [ and ] stand for themselves (bus bits).
bool wildcard_match(std::string_view name, std::string_view pattern);

/// The selection after `r`. Empty and *why on an error, or if *stop turned
/// true. `routes` may be null.
std::optional<SelectionSet> change_selection(const DesignSnapshot& snap, const RouteShapes* routes, const SelectionSet& before,
                                             const SelectionRequest& r, std::string* why,
                                             const std::atomic<bool>* stop = nullptr);

struct SelectionTotals {
  std::size_t std_cells = 0, macros = 0, fixed = 0;
  double std_area = 0, macro_area = 0;  ///< DBU^2
  std::size_t nets = 0, net_pins = 0, routed_nets = 0;
  double hpwl = 0, wirelength = 0;      ///< DBU
  std::size_t pins = 0, metal = 0;
  std::optional<Rect> box;              ///< Around everything but metal.
};
SelectionTotals selection_totals(const DesignSnapshot& snap, const RouteShapes* routes, const SelectionSet& set,
                                 const std::atomic<bool>* stop = nullptr);

/// "3 cells: u1, u2, u3; area 12.3 um^2" (names of the first few).
std::string selection_summary(const DesignSnapshot& snap, const SelectionSet& set, const SelectionTotals& t);
/// "3 cells, 2 nets".
std::string selection_counts(const SelectionSet& set);

/// Most objects of each kind that a highlight draws one by one.
struct HighlightLimits {
  std::size_t cells = 300000;     ///< More: an image of where they are, and rectangles once zoomed in.
  std::size_t wires = 400000;     ///< About 10 ms of an M4 GPU per frame.
  std::size_t lines = 100000;     ///< Thin lines to pins without a wire.
  std::size_t markers = 200000;
};

/// The highlight of a selection of several objects.
struct SelectionHighlight {
  std::uint64_t version = 0;            ///< Of the scene.
  std::vector<Instance> rects, wires, lines, markers;
  bool cells_in_window = false;         ///< rects has only cells near `window` (or none: too many there, too).
  bool rects_complete = true;           ///< rects has every selected cell near `window`.
  Rect window;
  std::shared_ptr<const ScalarImage> image;  ///< Selected area / bin area, with cells_in_window.
  /// Nets whose wires, or whose lines to pins without a wire, are missing: over the limit.
  std::size_t nets_without_wires = 0, nets_without_lines = 0;
};
SelectionHighlight build_highlight(const Scene& scene, const RouteShapes* routes, const TechInfo* tech, const SelectionSet& set,
                                   const Rect& window, const HighlightLimits& lim = {},
                                   std::shared_ptr<const ScalarImage> image = nullptr,
                                   const std::atomic<bool>* stop = nullptr);

/// Changes the selection and draws it on its own thread. Every call is for
/// the UI thread and returns at once.
class SelectionWorker {
 public:
  using Set = std::shared_ptr<const SelectionSet>;
  struct Reply {
    std::uint64_t ticket = 0;
    bool ok = false;
    std::string text;       ///< What is selected now, or the error.
    bool zoom = false;
    Set set;                ///< The new selection; null if it stays.
    SelectionTotals totals;
    std::uint64_t version = 0;                    ///< Of the snapshot the totals are for,
    std::shared_ptr<const RouteShapes> routes;    ///< and their routes.
  };
  /// Totals and highlight of a set for a scene and routes.
  struct View {
    Set set;                ///< As requested.
    Set alive;              ///< Without objects that the design no longer has.
    std::uint64_t version = 0;
    std::shared_ptr<const RouteShapes> routes;
    SelectionTotals totals;
    SelectionHighlight highlight;
  };

  explicit SelectionWorker(std::function<void()> on_ready = {});
  ~SelectionWorker();
  SelectionWorker(const SelectionWorker&) = delete;
  SelectionWorker& operator=(const SelectionWorker&) = delete;

  /// Requests run in order, each on the outcome of the one before; the first
  /// one starts from `now`. Returns its ticket.
  std::uint64_t change(SelectionRequest r, Set now, std::shared_ptr<const DesignSnapshot> snap,
                       std::shared_ptr<const RouteShapes> routes);
  /// Replies since the last call, oldest first.
  std::vector<Reply> take_replies();
  /// Requests without a taken reply.
  bool busy() const;
  /// Drops all requests (they get no reply); what runs stops soon.
  void cancel();

  /// Asks for totals and highlight; replaces an older request.
  void request_view(Set set, std::shared_ptr<const Scene> scene, std::shared_ptr<const RouteShapes> routes,
                    std::shared_ptr<const TechInfo> tech, const Rect& window);
  std::shared_ptr<const View> take_view();
  bool view_pending() const;

 private:
  struct Change {
    std::uint64_t ticket = 0;
    SelectionRequest r;
    std::shared_ptr<const DesignSnapshot> snap;
    std::shared_ptr<const RouteShapes> routes;
  };
  struct ViewRequest {
    Set set;
    std::shared_ptr<const Scene> scene;
    std::shared_ptr<const RouteShapes> routes;
    std::shared_ptr<const TechInfo> tech;
    Rect window;
  };
  void run();

  std::function<void()> on_ready_;
  mutable std::mutex mu_;
  std::condition_variable cv_;
  bool quit_ = false;
  std::uint64_t tickets_ = 0, epoch_ = 0;
  Set now_;                       ///< What the next request starts from.
  std::deque<Change> changes_;
  bool changing_ = false, viewing_ = false;
  std::atomic<bool> stop_change_{false}, stop_view_{false};
  std::vector<Reply> replies_;
  std::optional<ViewRequest> want_view_;
  Set viewing_set_;               ///< Of the view being made.
  std::shared_ptr<const View> view_;
  std::thread th_;
};

}  // namespace hermes::gui
