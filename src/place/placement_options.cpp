#include "hermes/place/placement_options.hpp"

#include <cmath>
#include <format>

#include "hermes/config/declare.hpp"

namespace hermes {

PlacerOptions PlacementOptions::placer(double dbu_per_micron) const {
  PlacerOptions p = *this;
  p.density_regions.clear();
  const auto dbu = [&](double um) { return static_cast<Dbu>(std::llround(um * dbu_per_micron)); };
  for (const DensityRegionUm& r : regions_um)
    p.density_regions.push_back({{dbu(r.x0), dbu(r.y0), dbu(r.x1), dbu(r.y1)}, r.limit});
  return p;
}

namespace {

void set_regions(PlacementOptions& o, const OptionValue& v) {
  std::vector<double> x;
  for (const std::string& t : v.as_items()) x.push_back(OptionValue::number(t));
  bool good = x.size() % 5 == 0;
  std::vector<DensityRegionUm> out;
  for (std::size_t i = 0; good && i < x.size(); i += 5) {
    good = x[i + 2] > x[i] && x[i + 3] > x[i + 1] && x[i + 4] > 0 && x[i + 4] <= 1;
    out.push_back({x[i], x[i + 1], x[i + 2], x[i + 3], x[i + 4]});
  }
  if (!good) throw ConfigError("expected x0,y0,x1,y1,limit (repeated for more regions) in microns, with 0 < limit <= 1");
  o.regions_um = std::move(out);
}

std::string regions_text(const PlacementOptions& o) {
  std::string s = "[";
  for (const auto& r : o.regions_um)
    s += std::format("{}[{}, {}, {}, {}, {}]", s.size() > 1 ? ", " : "", r.x0, r.y0, r.x1, r.y1, r.limit);
  return s + "]";
}

const OptionArea<PlacementOptions> kPlacementOptions("pl", "Placement", 10, [](auto& o) {
  using P = PlacerOptions;
  o.user("density", &P::target_density, "How full global placement lets each part of the die get", OptionRange{0, 1, true}).shorts({"density"});
  o.custom(OptionLevel::User, "density_regions", "list", set_regions, regions_text,
           "Lower limits for parts of the die: [[x0, y0, x1, y1, limit], ...], microns")
      .shorts({"density_regions"});
  o.user("padding_sites", &P::padding_sites, "Free sites kept between std cells, in placement and legalization", at_least(0)).shorts({"padding"});
  o.user("max_iterations", &P::max_iterations, "Most global placement iterations; it usually stops at stop_overflow", at_least(0)).shorts({"iters"});
  o.user("stop_overflow", &P::stop_overflow, "Global placement stops once the density overflow is below this", at_least(0)).shorts({"overflow"});
  o.user("keep_placed", &P::keep_placed, "Start from the locations in the input; false = place from scratch").shorts({"keep_placed"});
  o.user("seed", &P::seed, "Random seed of the start positions", at_least(0)).shorts({"seed"});
  o.user("timing_interval", &P::timing_interval, "Iterations between timing updates; 0 = not timing driven", at_least(0)).shorts({"timing"});
  o.user("timing_weight", &P::timing_weight, "Extra weight of the most critical nets", at_least(0));
  o.user("routability_interval", &P::routability_interval, "Iterations between congestion updates; 0 = not routability driven", at_least(0)).shorts({"routability"});
  o.user("max_inflation", &P::max_inflation, "Most a cell's area is enlarged in congested places", at_least(1));
  o.user("pin_density", &P::pin_density, "Spread cells where more nets must leave an area than there are tracks").shorts({"pin_density"});
  o.user("screen", &P::screen, "Limit the density where few routing tracks lead out, such as between macros").shorts({"screen"});
  o.user("hard_blockages", &P::hard_blockages, "Keep movable cells off the hard placement blockages of the DEF");
  o.user("legalize", &P::legalize, "place and flow: legalize after global placement").shorts({"legalize"});
  o.user("legalize_macros", &PlacementOptions::legalize_macros, "legalize: move macros to legal places").shorts({"macros"});
  o.user("legalize_cells", &PlacementOptions::legalize_cells, "legalize: move std cells to legal places").shorts({"cells"});
  o.user("detailed_placement", &P::detailed_placement, "Shorten wires after legalization by swapping, moving and reordering cells (place, flow and legalize)").shorts({"dp", "wirelength"});
  o.user("detailed_congestion", &P::detailed_congestion, "Detailed placement weighs shorter wires against routing congestion (one quick routing pass, no rip-up); false = wire length alone").shorts({"dp_congestion"});
  o.user("detailed_timing", &P::detailed_timing, "Detailed placement also shortens the nets with little slack first, if a timing engine is on (sta.user.engine)").shorts({"dp_timing"});
  o.user("fix_dense_spots", &P::fix_dense_spots, "After legalization, take cells out of places that more nets must leave than there are tracks").shorts({"spots"});
  o.debug("log_interval", &P::log_interval, "Iterations between progress messages (log channel place.gp)", at_least(0));
  o.debug("bins_x", &P::bins_x, "Density bins across; 0 = automatic", at_least(0));
  o.debug("bins_y", &P::bins_y, "Density bins up; 0 = automatic", at_least(0));
  o.debug("refine_iterations", &P::refine_iterations, "Most iterations of the pass after macro legalization; 0 = off", at_least(0)).shorts({"refine"});
  o.debug("detailed_passes", &P::detailed_passes, "Most rounds of detailed placement", at_least(0));
  o.debug("detailed_max_growth", &P::detailed_max_growth, "Most cell area detailed placement may add to a small area, as a share of it", at_least(0));
  o.debug("detailed_congestion_rows", &P::detailed_congestion_rows, "GCell height of that quick routing pass, in rows; 0 = as gr.user options say", at_least(0));
  o.debug("dense_spot_rounds", &P::dense_spot_rounds, "Most rounds of fix_dense_spots", at_least(0));
  o.debug("incremental_margin_rows", &P::incremental_margin_rows, "incremental_place: how far from a changed cell others may move, in rows; more where there is no room", at_least(1));
  o.priv("dense_spot_usable", &P::dense_spot_usable, "Share of the tracks fix_dense_spots counts on", above(0));
  o.priv("incremental_insert_share", &P::incremental_insert_share, "incremental_place: with more changed cell area than this share, all cells around are legalized together", at_least(0));
  o.priv("detailed_min_gain", &P::detailed_min_gain, "Detailed placement ends after a round that shortens the wires by less than this share", at_least(0));
  o.priv("detailed_congestion_weight", &P::detailed_congestion_weight, "Extra cost of a wire in a GCell with no track left, as a share of its length", at_least(0));
  o.priv("detailed_congestion_start", &P::detailed_congestion_start, "Share of a GCell's tracks in use where that cost starts", OptionRange{0, 0.99});
  o.priv("detailed_timing_weight", &P::detailed_timing_weight, "Extra cost of a wire on the worst path, as a share of its length", at_least(0));
  o.priv("detailed_timing_exponent", &P::detailed_timing_exponent, "That cost goes with criticality ^ this", at_least(0));
  o.priv("initial_density_penalty", &P::initial_density_penalty, "First density penalty, relative to the wirelength gradient", above(0));
  o.priv("max_backtracks", &P::max_backtracks, "Step size tries per Nesterov step", at_least(0));
  o.priv("timing_exponent", &P::timing_exponent, "Net weight = 1 + timing_weight * criticality ^ this", at_least(0));
  o.priv("inflation_threshold", &P::inflation_threshold, "Track use above which cells are enlarged", at_least(0));
  o.priv("routability_start_overflow", &P::routability_start_overflow, "Cells are enlarged only below this density overflow", at_least(0));
  o.priv("pin_density_start_overflow", &P::pin_density_start_overflow, "Pin density is checked only below this density overflow", at_least(0));
  o.priv("pin_density_interval", &P::pin_density_interval, "Iterations between pin density checks", at_least(1));
  o.priv("pin_density_rounds", &P::pin_density_rounds, "Most pin density checks that enlarge cells", at_least(0));
  o.priv("pin_density_window", &P::pin_density_window, "Largest area checked for pin density, GCells per side", at_least(1));
  o.priv("pin_density_usable", &P::pin_density_usable, "Share of the tracks pin density counts on", above(0));
  o.priv("screen_start_overflow", &P::screen_start_overflow, "The density screen starts below this density overflow", at_least(0));
  o.priv("screen_stop_overflow", &P::screen_stop_overflow, "The density screen no longer changes below this density overflow", at_least(0));
  o.priv("screen_interval", &P::screen_interval, "Iterations between updates of the density screen", at_least(1));
  o.priv("screen_window", &P::screen_window, "Largest area the density screen looks at, GCells per side", at_least(2));
  o.priv("screen_closed", &P::screen_closed, "The density screen acts only where at most this share of the tracks across the border is open; 1 = everywhere", above(0));
  o.priv("screen_usable", &P::screen_usable, "Share of the tracks the density screen counts on", above(0));
  o.priv("refine_min_overlap", &P::refine_min_overlap, "Share of cell area on macros that starts the refinement pass", at_least(0));
  o.priv("refine_lambda_scale", &P::refine_lambda_scale, "First density penalty of the refinement pass, relative to the last one", above(0));
});

}  // namespace

}  // namespace hermes
