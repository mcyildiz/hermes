# HERMES

**H**olistic **E**ngine for **R**outability-driven **M**ixed-size placement with **E**mbedded **S**TA

Hermes is a timing- and congestion-driven placer for mixed-size designs. Routing
feedback is built into placement, and a full routing stage runs afterward.

## Flow

```
            ┌──────────────────────── global placement loop ────────────────────────┐
 netlist →  │ wirelength + density step                                             │
            │   every N iters: Embedded STA ──► net criticality ──► net re-weighting │
            │   every M iters: GlobalRouter.estimate_congestion ──► cell inflation   │
            └───────────────────────────────────────────────────────────────────────┘
                 → macro legalization → std-cell legalization → detailed placement
                 → global routing → detailed routing → post-route STA
```

The `GlobalRouter` acts as the congestion oracle *inside* placement and also does
the real global route afterward. Both stages share one `CongestionMap`, so they
agree on what counts as congested.

## Running hermes

hermes does nothing on its own: it loads the design and waits for commands.
Every engine is a command, and the same commands work in the GUI console, in
a command file, in the headless console and for the AI assistant.

```bash
hermes path/to/design                       # GUI opens with the design loaded; type commands in its console (`) or in the terminal
hermes path/to/design -c "place; global_route; timing"   # ... and run these after it loads
hermes path/to/design -s flow.cmd           # ... or a command file (one command per line, # comments)
hermes path/to/design --no-gui -s flow.cmd  # batch: no window, run the file, exit (code 1 if a step fails)
hermes path/to/design --no-gui              # interactive console without a window
```

The main step commands (`help` lists all, `help <cmd>` explains one):

| Command | What it does |
|---|---|
| `region [set x0,y0,x1,y1 \| clear]` | Work in one part of the design (microns): `place`, `global_place`, `legalize` and `global_route` stay inside it until it is cleared. In the GUI: R, then drag a box. `region=...` on a step counts for that step only, `region=all` is the whole design |
| `place [route=1] [density= padding= density_regions= dp=1 iters= ...]` | Global placement with timing and routability feedback (the global router is the congestion oracle), then legalization. `route=1` also routes the result |
| `global_place [...]` | Global placement only |
| `legalize [macros=0] [cells=0] [padding=1] [wirelength=0] [region=x0,y0,x1,y1]` | Legalize the current placement (macros, then std cells to the nearest legal locations), then shorten the wires (detailed placement; `wirelength=0`: not); with `region` (microns) only cells inside it move |
| `incremental_place [cells=NAME,...\|selected] [wirelength=0] [region=x0,y0,x1,y1]` | Legal places near where they are for the listed cells and for every std cell that is not legal now (moved, resized, new, under a macro); only cells near them move |
| `fix_dense_spots [region=x0,y0,x1,y1]` | Take cells out of places that more nets must leave than there are tracks; `place` and `flow` do this after legalization (`spots=0`: not) |
| `delete routes\|insts\|nets <name>... \| selected \| region=x0,y0,x1,y1 \| all [fixed=yes]` | Delete the wires of nets, cells, or nets with their wires (see [Deleting](#deleting)); `undo` brings them back |
| `wire_status [global\|detailed\|fixed] [<net>... \| selected \| clicked \| region=x0,y0,x1,y1 \| all]` | Set the status of wires, or show it; fixed wires stay as they are (see [Wire status](#wire-status)) |
| `global_route [mode=auto\|full\|incremental] [region=...]` | Route the current placement, any placed design (e.g. straight from DEF). `auto`: incremental when routes exist, so after a small edit only the affected nets are rerouted. `pg_mar_factor=K` (default 2) and `pg_reserve=P[,P...]` set how power/ground metal is counted, `stacked_via_tracks=0` leaves out vias on layers they only pass through (see Congestion) |
| `global_route steiner\|pattern\|ripup_reroute\|layer_assign` | One routing step alone. `pattern` makes new L and Z routes, `ripup_reroute` resolves overflow from the current routes (repeat it for more), `layer_assign` puts them on layers, which the GUI needs to draw them. `steiner` makes Steiner trees for the next `pattern`; it is not part of `global_route`, which uses spanning trees (see [Net trees](#net-trees)) |
| `timing [engine=none\|wire\|graph] [hold=1] [paths=N]` | Static timing on the current placement, on the global routes if they are up to date: worst slack, TNS, failing endpoints and the worst paths (see [Timing](#timing)) |
| `optimize [steps=NAME,...] [place=never\|step\|batch] [route=never\|step\|batch]` | Timing optimization: gate sizing, buffering and layer assignment, each with a step that takes back what is not needed (see [Timing optimization](#timing-optimization)) |
| `layer_adherence [nets=N] [net=NAME] [climb=UM]` | How well the global routes keep nets with a range of layers on them, and the delay that is lost where they do not (see Layers) |
| `qor`, `report [file]` | QoR report (congestion from the global routes when they exist) |
| `flow` | `place` + `global_route` + `timing` + `qor` in one job |
| `save <file.hdb\|.def\|.pl\|.aux>` | Save or write the design |
| `results`, `source <file>`, `open <path>`, `cancel`, `wait` | |

Each step runs as a background job, so the GUI stays usable while it runs. In
a command file each step waits for the previous one to finish, so no `wait`
lines are needed; in the GUI console a step typed while a job runs is queued
behind it (view commands run at once; `cancel` stops the job and drops the
queue). A failing command or job stops a command file.

While the window is open, the terminal hermes was started from takes the same
commands as the GUI console. Both feed one queue, and results appear in both.
`quit` (or `exit`) closes hermes; Ctrl-D only ends the terminal input. Not with
`--exit`, or when stdin is not a terminal. In the background (`hermes d &`)
the terminal stays with the shell until `fg`.

Engine state that lives between steps (the global router's routes, the clock
period) is kept by the session in `FlowEngines` (`hermes/flow/steps.hpp`),
never in `Design`. Steps that move most cells drop the routes; small edits
keep them, and the next `global_route` is incremental.

Without a display (or a hermes built without GLFW), `hermes <design>` falls
back to the headless console.

The command line has only the basics; everything else is an option in a file
(next section). Long options also take one dash (`-script`, `-no-gui`).

| Command line | |
|---|---|
| `<input>` | Design directory, manifest, or a `.def` / `.aux` / `.hdb` file |
| `--config FILE` | Option file; without it, `hermes.cfg` in the current directory if there is one |
| `--set NAME=VALUE` | One option for this run (repeatable) |
| `-c "A; B"`, `-s FILE` / `--script FILE` | Commands, or a command file, to run after loading |
| `--no-gui`, `--exit` | No window; quit the GUI when the commands are done |
| `--threads N`, `-q` | Short for `run.user.threads` and `log.user.quiet` |
| `--help`, `--version` | |

## Options

Options live in `hermes.cfg`, read once at startup:

```toml
# name = value; lines that start with # are comments
pl.user.density = 0.8
pl.user.density_regions = [[0, 0, 100, 100, 0.6]]   # x0, y0, x1, y1, limit (microns)
sta.user.engine = "graph"         # Liberty and SDC; "none" turns timing off
log.user.levels = "warn,place=info"

[gr.user]                 # the names below start with gr.user.
max_iterations = 100
gcell_rows = 10
```

`hermes config hermes.cfg` writes a file with every user option, its default
and what it does, all commented out (`--debug` adds the debug options, `--all`
the private ones too; an existing file is never overwritten).

A name is `<area>.<level>.<option>`. The area is the tool or topic: `pl`
placement, `gr` global router, `dr` detailed router (no options yet),
`db.model` design modeling, `via` via types, `sta`, `flow`, `qor`, `gui`, `log`, `track` run
tracking, `io` readers and writers, `run` threads. The level says who it is for:

| Level | |
|---|---|
| `user` | For running designs |
| `debug` | For looking into a problem; listed only on request |
| `private` | Algorithm constants. Setting one gives a warning: it can change or go away |

An unknown name, a bad value or an option set twice stops hermes at startup
with the file and line, and the closest valid name.

What counts, from weakest to strongest: the defaults; environment variables
(`HERMES_LOG`, `HERMES_THREADS`, ...) and the `option` lines of a design's
`hermes.inputs`; the option file; `--set`, `--threads` and `-q`; `set` in the
running tool. What is given to a step (`place density=0.7`) wins for that step
only. Router, modeling and clock values given to a step stay set, and the
command says so.

While hermes runs (GUI console, headless console, command files):

| Command | What it does |
|---|---|
| `options`, `options all`, `options changed`, `options gr` | List options with value, default and where the value came from |
| `set pl.user.density 0.8`, `set pl.user.density` | Change an option; show it |
| `reset pl.user.density`, `reset all` | Back to the default |
| `read_options FILE`, `write_options FILE` | Read an option file; write the current values to a new one |

A step works with the options it started with, so a change made while one runs
counts from the next step (hermes says so). A few options, such as the window
size and log files, are read at startup only.

`hermes.inputs` says what a design's files are, `hermes.cfg` how to run. The AI
assistant keeps its own `~/.hermes/assistant.conf`; API keys and tokens never go
into an option file.

In the code, each tool has a plain struct with its options (`GlobalRouterOptions`,
`PlacementOptions`, ...) and declares their names, levels and ranges next to it
with `OptionArea<T>` (`hermes/config/declare.hpp`). `Config`
(`hermes/config/config.hpp`) reads the file once and hands the filled structs to
the tools; engines never read a file or look up a name.

## Layout

```
include/hermes/
  core/types.hpp            Point, Rect, DBU, orientations
  config/config.hpp         Options: file, command line, console; typed structs per tool
  config/declare.hpp        How a tool declares its options
  log/log.hpp               Hierarchical logging: channels, levels, message ids/caps, HLOG_* macros
  log/sinks.hpp             Log sinks: console/text file, JSON lines, memory, callback
  db/design.hpp             Core Design: flat cells/nets/pins, editing ops, change tracking, Transaction
  db/changes.hpp            ChangeSet (dirty cells/nets/pins), DesignListener
  db/geometry.hpp           Shared queries: pin_location, net_bbox, HPWL; NetBoxCache (incremental)
  db/bin_grid.hpp           BinGrid shared by congestion/density/region code
  db/snapshot.hpp           Immutable versioned snapshots for concurrent readers (GUI)
  db/id_list_pool.hpp       Flat pool of per-net/per-cell pin lists
  db/name_table.hpp         Compact id <-> name tables (names kept out of hot structs)
  db/floorplan.hpp          Rows and the Bookshelf .route grid (floorplan data in the Design)
  db/cut_rules.hpp          Design rules of cut layers, VIARULE GENERATE
  db/via_types.hpp          Cut layers and via types: one table for signal and power/ground vias
  db/design_access.hpp      Bulk-load access for readers (not for algorithms)
  db/synthetic.hpp          Synthetic mixed-size designs (benchmarks, demos, GUI tests)
  io/big_design.hpp         Synthetic LEF/DEF of up to 500M instances, streamed to disk
  io/common.hpp             Reader options (k=v), mmap input, parallel text splitting, ParseError
  io/registry.hpp           Reader/writer plugins, directory detection, hermes.inputs manifest
  io/lefdef.hpp             LEF/DEF reader (parallel) and DEF writer
  io/bookshelf.hpp          Bookshelf reader (.aux .nodes .nets .pl .scl .wts .route) and writers
  io/ispd_gr.hpp            ISPD 2007/2008 routing contest files (.gr) and the contest's route format
  io/design_file.hpp        Native .hdb design file: versioned, chunk-compressed, parallel save/load
  par/parallel.hpp          Thread pool, deterministic parallel_for / parallel_reduce, ThreadLimit
  par/row_bands.hpp         Deterministic parallel scatter into grids (density, RUDY)
  par/job.hpp               Background jobs: RunControl (progress, cancel, publish cadence), JobHandle
  compute/backend.hpp       Compute backends (CPU now; GPU behind the same kernel interface)
  region/region.hpp         Region partitioning, RegionProblem/Solution, serialization, executors
  timing/sta.hpp            StaEngine: all the flow knows about timing; engine registry, options, placeholder engine
  timing/graph_sta.hpp      GraphSta: static timing with Liberty and SDC, incremental
  timing/liberty.hpp        Liberty reader (.lib, .lib.gz) and cell tables
  timing/sdc.hpp            SDC reader
  place/congestion.hpp      CongestionMap, RUDY estimate, macro blockages
  place/placer.hpp          MixedSizePlacer (timing + routability feedback)
  place/timing_price.hpp    Slack as the price of a net in detailed placement
  place/region_placer.hpp   place_region(): the same engine inside one region
  route/global_router.hpp   GlobalRouter (congestion oracle + router)
  route/detailed_router.hpp DetailedRouter
  route/route_usage.hpp     Layer stack + 3-D routing usage (per-layer demand/capacity in tracks, vias)
  route/route_shapes.hpp    RouteShapes: a copy of the router's wires and vias, by layer, for viewers
  qor/qor.hpp               End-of-run QoR report: density, evenness, 3-D congestion, 3-D wirelength, maps
  track/run_tracker.hpp     Run tracking: runs, progress, stages, metrics, results -> SQLite / run server
  core/json.hpp             Minimal JSON writer
  flow/flow.hpp             run_flow(): place → route → STA
src/                        Implementations
python/bindings.cpp         pybind11 module `hermes._hermes`
python/hermes/              Python package
apps/hermes_main.cpp        `hermes` CLI
tests/                      C++ (ctest) and Python (pytest) tests
bench/log_bench.cpp         Logging overhead micro-benchmark (`hermes_log_bench`)
bench/db_bench.cpp          Design database benchmark, 1M cells (`hermes_db_bench`)
bench/par_bench.cpp         Speedup vs threads of every parallel kernel (`hermes_par_bench`)
bench/io_bench.cpp          Read/write/save/load timings on a 1M-cell design (`hermes_io_bench`)
bench/qor_bench.cpp         QoR report and run-tracking cost on a 1M-cell design (`hermes_qor_bench`)
bench/mem_bench.cpp         Memory of a loaded design by what uses it (`hermes_mem_bench <input> [--gui]`)
bench/sta_bench.cpp         Timing engine: threads, memory, incremental updates checked against full ones (`hermes_sta_bench`)
bench/gui_bench.cpp         GUI scene build / detail / pick timings on a 1M-cell design (`hermes_gui_bench`)
tools/dashboard/            Run dashboard (Python standard library only): live/past runs, compare
tools/contest/              Runs the ISPD contest cases, scores them, compares with published results
gui/scene/                  GUI model, no graphics: scene + LOD tiles, detail, picking, session (jobs), commands
gui/app/                    hermes_gui: GLFW + Dear ImGui app, OpenGL 3.3 renderer, panels
assist/                     Optional AI assistant: tools, MCP server, model providers, chat loop, config
apps/assist_cli.cpp         `hermes shell`, `hermes mcp`, `hermes ai ...`
third_party/                Dear ImGui 1.91.9b (+ Roboto/Cousine fonts), stb_image_write (vendored)
```

## Build

Requirements: CMake ≥ 3.20, a C++20 compiler, Python ≥ 3.9. pybind11 is used
if it's installed, and downloaded automatically otherwise. SQLite (built into
macOS; `libsqlite3-dev` on Linux) gives the local run database; without it
runs can still be pushed to a dashboard server. libcurl (built into macOS;
`libcurl4-openssl-dev` on Linux) lets the optional chat assistant reach model
APIs; without it the MCP server and the offline mock assistant still work.
zlib (built into macOS; `zlib1g-dev` on Linux) reads `.lib.gz` files
(`HERMES_WITH_ZLIB`).

```bash
cmake -S . -B build
cmake --build build -j
ctest --test-dir build --output-on-failure
./build/hermes --no-gui -c "synth 20000; flow; results"
```

### Python

```bash
# In-tree development (the extension is built into python/hermes/)
PYTHONPATH=python python -m pytest

# Or install as a package
pip install .
```

```python
import hermes

d = hermes.Design("top")
d.die = hermes.Rect(0, 0, 100000, 100000)
ram = d.add_cell("ram0", 20000, 20000, is_macro=True)
u0  = d.add_cell("u0", 2000, 1000)
n   = d.add_net("n0")
d.connect(u0, n, "Z", dir=hermes.PinDir.Output)
d.connect(ram, n, "D")
d.move_cell(u0, hermes.Point(1000, 1000))   # edits go through the design

with d.transaction() as tx:                 # undo scope
    d.move_cell(u0, hermes.Point(5000, 5000))
    if d.total_hpwl() > 1e6:
        tx.rollback()

opts = hermes.FlowOptions()
opts.placer.timing_interval = 25
opts.placer.routability_interval = 25
report = hermes.run_flow(d, opts)
print(report.placement.hpwl, report.global_route.total_overflow)
```

## Whitespace control

* **Target density** (`density=`, default 0.85): how full global placement
  lets each part of the die get. Only area on placement rows counts, less
  fixed cells; the rest of the die stays empty. If the cells fill more of the
  rows than the target, global placement warns (PLC-0006) and uses what they
  need plus 2 points.
* **Density regions** (`density_regions=x0,y0,x1,y1,limit`, microns; repeat the
  five numbers for more regions; off by default): lower limits for parts of the die.
* **Hard placement blockages** (DEF `BLOCKAGES`, `- PLACEMENT ... RECT`): no
  placement step puts a movable cell or macro there, and the legality check
  reports cells on one. `pl.user.hard_blockages = false` ignores them.
* **Soft placement blockages** (DEF `BLOCKAGES`, `- PLACEMENT + SOFT ... RECT`):
  global placement of the whole design keeps them free; legalization and region
  placement may use them. If the cells do not fit beside them they are ignored
  (PLC-0009), and one that belongs to a component counts only while that
  component is fixed. `.hdb` keeps them, the DEF writer does not write them.
  `PARTIAL` placement blockages and other kinds hermes does not use are listed in a warning (DEF-0017).
* **Density screen** (`screen=`, on by default; needs `routability` above 0):
  areas that are hard to leave, mostly between macros, get a lower density
  limit from early in global placement: those where macros, obstructions and
  power leave at most half of the tracks across the border
  (`pl.private.screen_closed`). Other areas get none, however dense they are.
  The limit is the
  number of cells whose nets need 85% of the tracks across the border, for
  areas up to 32x32 GCells, by Rent's rule fitted to the design's own cells.
  It is updated until the density overflow is below 0.3.
* **Pin density** (`pin_density=`, on by default; needs `routability` above 0):
  a second look near the end: where more nets must still leave an area than
  85% of the tracks across its border, its cells take more space, at most four
  times. What is left in the result, counting all tracks, overflows whatever
  the routing: `place` lists it in warning PLC-0008.
* **Cell padding** (`padding=`, default 1 site): free sites between
  neighboring std cells, not next to macros. Global placement counts it as
  cell area; legalization keeps it. When there is no room for all of it, only
  as many row segments as needed are packed without it, and the log and the
  `legalize` result say how many cells that affects. Rows without a site grid
  have no padding.
* **Cell edge spacing** (LEF 5.8 `LEF58_CELLEDGESPACINGTABLE` and
  `LEF58_EDGETYPE`): read from LEF, always kept by legalization and checked by
  `check_legal`. LEFT/RIGHT edges only; `OPTIONAL`, `SOFT` and
  `EXCEPTNONFILLERINBETWEEN` entries are treated as plain rules.

Legalization moves cells the shortest distance and ignores wirelength. Detailed
placement (`detailed_placement()`) then shortens the wires and keeps the result
legal: cells trade places or move into free space near the middle of their
nets, groups of three neighbors get their best order, and cells slide in their
gaps. It keeps padding, cell edge spacing and hard blockages, and does not fill
areas that global placement kept emptier (`pl.debug.detailed_max_growth`).
`pl.user.detailed_placement = false` takes it out of the flow, as do `dp=0`
(`place`) and `wirelength=0` (`legalize`). adaptec2: HPWL -1.05%, routed wire
-1.3%, routed overflow 10820 -> 9614, 1.3 s on 5 threads.

Detailed placement of the whole design also looks at routing congestion. Before
it starts, one quick pass routes all nets with L and Z shapes on GCells of 12
rows (`GlobalRouter::pattern_demand()`: no rip-up and reroute, no detours, no
layers, no timing; 0.16 s for 260k nets). A move then has to lower a cost, the
length of the nets plus a surcharge for wire in GCells with more than 80% of
their tracks in use, so a large gain in length still wins in a full GCell, a
small one does not, and cells also move out of full GCells where that costs
little length. The map follows the cells that move. Where no GCell is that
full, the result is the same as without it.
Routed overflow of the whole flow: adaptec2 9403 -> 8773, newblue2 79 -> 78, at
the same wire length; 0.5 s more on adaptec2 and 0.8 s on newblue2 (10 threads).
`pl.user.detailed_congestion = false` (`dp_congestion=0`) turns it off;
`pl.debug.detailed_congestion_rows` is the GCell size of the quick pass,
`pl.private.detailed_congestion_weight` the surcharge. Regions and incremental
placement go by length alone.

With a timing engine on (`sta.user.engine`), it looks at slack too: before each
round the engine updates the slack, and wire of a net costs up to 9 times as
much, by criticality squared (`net_timing_price()`). So critical nets get
shorter at the cost of others; numbers are under [Timing](#timing). Without an
engine, or once no endpoint fails, it makes no difference.
`pl.user.detailed_timing = false` (`dp_timing=0`) turns it off,
`pl.private.detailed_timing_weight` and `_exponent` set the price. Regions and
incremental placement do not use it.

Places that more nets must leave than there are tracks, mostly small pockets
between macros, cannot be routed whatever the router does. `fix_dense_spots()`
takes the cells out of them that take the most nets with them and puts each in
a legal place outside, near the rest of its nets, until 95% of the tracks are
enough. adaptec2: 146 cells of one pocket, HPWL +0.02%, 0.5 s.
`pl.user.fix_dense_spots = false` (`spots=0`) takes it out of the flow.

### Incremental placement

`IncrementalPlacer` makes a placement legal and good again after a change, from
one cell to half the design:

* `place(design, cells, options)` finds places for the given cells: moved,
  resized or new ones. One without a location starts in the middle of its nets.
  For a macro or fixed cell, the std cells under it move.
* `update(design, options)` does that for every std cell that is not legal. After
  `attach(design)`, with `Design::set_tracking(true)`, it looks only at what
  changed since the last call, and of two cells in conflict the changed one moves.

Only cells within `pl.debug.incremental_margin_rows` (6) rows of a changed cell
may move, twice as far and so on where there is no room, and never one outside
`IncrementalPlaceOptions::fence`. Changed cells go into the rows one by one,
pushing up to four neighbors aside, and detailed placement shortens the wires
around them. Where they are more than a quarter of the cell area, all cells
there are legalized together, and if that much is new, global placement of the
cells there comes first. The console command is `incremental_place`; no step of
the flow uses it.

On placements that were legal and finished before (5 threads or fewer):

| Change | adaptec2 (254k cells) | ispd19_test7 (360k cells) |
|---|---|---|
| 1 cell moved 20 rows | 0.2 ms, 12 other cells moved | 3 ms, 8 other cells |
| 100 cells moved 20 rows | 0.05 s, HPWL +0.03% | 0.6 s, +0.00% |
| 1% of the cells moved 5 rows | 0.8 s, -0.06% | 1.2 s, +0.00% |
| Half of the cells moved 5 rows | 2.0 s, +0.8% | 4.6 s, +3.6% |

## Design database

The `Design` is small on purpose: flat arrays of plain `Cell`/`Net`/`Pin`
structs (ids are indices), name tables, and only operations that keep them
consistent (`add_cell`, `connect`, `reconnect_pin`, `remove_cell`,
`move_cell`, `resize_cell`, `set_fixed`, ...). Engines read it through const
accessors and change it only through those operations. Algorithm state
(timing-driven net weights, inflation, routes, ...) lives in the algorithm's
own module, in arrays indexed by the same ids (`PlacerState`), never in the
Design. Shared queries (`pin_location`, `net_bbox`, `total_hpwl`, `BinGrid`)
are free functions in `db/geometry.hpp` / `db/bin_grid.hpp`.

```cpp
design.set_tracking(true);             // opt in (default off: flushes then report `all`)
design.move_cell(c, {x, y});           // records c as dirty (a bit + a list entry)
design.flush();                        // ends a batch: nets of dirty cells are derived,
                                       // listeners get the ChangeSet, version()++
struct Congestion : DesignListener {   // e.g. a congestion map or STA
  void on_flush(const Design& d, const ChangeSet& ch) override {
    if (ch.all) rebuild(d); else for (Id n : ch.nets.ids()) update(d, n);
  }
};

{
  Transaction tx(design);              // undo scope (nestable)
  try_local_improvement(design);
  if (worse) tx.rollback(); else tx.commit();   // leaving the scope uncommitted rolls back
}

SnapshotPublisher pub(design);         // GUI thread: auto s = pub.latest();
                                       // immutable, consistent at one version
```

* Removal leaves a tombstone (`Cell::removed`), so ids never shift and
  per-algorithm arrays stay aligned.
* Snapshots share unchanged 4096-object chunks between versions, so a publish
  after a local edit copies only the touched chunks.
* The first snapshot copies nothing: it reads the design's own arrays, and the
  design copies an array only when it first edits it (`db/lending.hpp`). A
  design that is loaded and viewed is held once; placing it adds one copy of
  the cell records (40 bytes per cell). An engine that keeps a `cells()` span
  across its own moves calls `Design::own_cells()` first.
* `./build/hermes_db_bench` measures all of this on a 1M-cell design.

## Parallel runtime

Everything heavy runs on one shared thread pool (`hermes/par/parallel.hpp`):

```cpp
hermes::par::set_num_threads(8);           // 0 = all cores; env HERMES_THREADS=8
par::parallel_for(0, n, [&](std::size_t lo, std::size_t hi) { ... });
double s = par::parallel_sum(0, n, [&](std::size_t lo, std::size_t hi) { ...; return part; });
{ par::ThreadLimit lim(2); run_something(); }   // cap the loops this thread starts
```

* **Deterministic.** Ranges are cut into blocks that depend on the range and
  grain only, and reductions combine blocks in order. Grid scatters (density
  charge, RUDY demand) use `par::RowBands`: each task owns a band of rows and
  adds items in item order. The placer therefore gives bit-identical
  results with 1, 4 or 64 threads (tested).
* **Nested and concurrent loops** work: any thread (workers, background jobs,
  the GUI) can start loops, and the caller always works on its own loop, so
  there is no deadlock. No external dependency (oneTBB can be swapped in
  behind the same functions later).
* **Background jobs** (`hermes/par/job.hpp`): an engine runs on its own thread
  with a `RunControl` (progress, cancel, publish cadence). The placer and
  `run_flow` take an optional `RunControl*`; they stop at the next iteration
  when cancelled (design flushed and consistent) and write back + flush at
  the job's publish interval, so `SnapshotPublisher` readers follow progress.

```cpp
SnapshotPublisher pub(design);                       // GUI: auto s = pub.latest();
FlowReport rep;
JobHandle job = start_flow_job(design, opts, &rep);  // returns at once
job.progress();  job.cancel();  job.wait();          // from any thread
```

```python
job = hermes.run_flow_async(d, opts, publish_interval_s=0.25)
while not job.wait(timeout=0.1):
    print(job.progress())        # <JobProgress placement 42%: global placement: iteration 310 ...>
report = job.result()
```

* **Compute backends** (`hermes/compute/backend.hpp`): the placer's per-
  iteration work (WA wirelength gradient, HPWL, density deposit, Poisson
  solve, density gradient, Nesterov vector updates) are kernels on flat
  arrays (CSR netlist, SoA footprints). `cpu` runs them on the pool; a CUDA
  or Metal backend implements the same interface (`HERMES_BACKEND=name`).
* **Working in a region** (`region::make_scope()`, `place_region()`): a
  `Scope` lists the cells that move, the obstacles among them and their nets;
  the placer, the legalizer and the legality check read nothing else, so their
  cost follows the region.
  - Std cells wholly inside move. Cells across the border and macros (movable
    ones too) stay and are obstacles. Nets that leave the region pull on their
    cells from where their other pins are.
  - Room is the area on whole rows inside the region, less the obstacles. If
    the cells need more of it than the target density, the region gets what
    they need plus 2 points. If they do not fit, or the job is cancelled, every cell
    goes back where it was.
  - `place` looks at the timing and congestion of the whole design once, at
    the start (`timing=0 routability=0`: not at all).
  - An incremental engine passes its own cells (`ScopeOptions::cells`), its
    spatial index's answer (`candidates`) and its own net weights and
    inflation (`RegionPlaceOptions`); then nothing depends on the design's size.
* **Regions** (`hermes/region/region.hpp`): `Partition` tiles the die;
  `extract()` cuts a self-contained `RegionProblem` (region cells, their
  nets, outside pins frozen as terminals); a solver returns a
  `RegionSolution`; `apply()` refuses any move outside the region. Problems
  serialize to bytes, so `RemoteExecutor` can send them to other machines
  over a `Transport` (today: `LoopbackTransport`, the full wire path in
  process). `run_regions()` extracts, solves in parallel and applies; run
  colors one at a time (`regions_of_color`) for Gauss-Seidel style passes.
* **Region-ordered snapshots:** `pub.set_cell_order(part.spatial_order())`
  stores cells by region, so a region-local edit copies one or two chunks
  instead of chunks across the whole id range.

### Runtime report

Placement, legalization and routing steps end with a table (log channel
`flow.runtime`; `log.user.levels = "flow.runtime=off"` hides it): wall and CPU time per
stage, in seconds and in seconds per 1 million instances (placement: movable
cells and macros) or nets (routing: nets routed), scaled from this run's size.
It also gives the CPU threads used, and CPU time / wall time, the average number
of cores kept busy. A GPU backend gets its own line and column.

`par::StageClock` (`hermes/par/stage_clock.hpp`) measures it. CPU time covers
the calling thread and the pool workers while they run this step's blocks, not
workers waiting for work or other jobs in the process. CPU time / wall time is
not the speedup over one thread: cores that wait on memory, or slower
efficiency cores, count as busy too. Python: `print(report.runtime[0])`.

### What can run on a GPU

| Algorithm | GPU fit | Why |
|---|---|---|
| WA / LSE wirelength + gradient | Excellent | One thread per net (or pin), pin gradients gathered per cell: no atomics. DREAMPlace gets 30-40x here. |
| Density deposit (charge map) | Excellent | One thread per cell; row-band or sorted segmented reduction keeps it deterministic. |
| Poisson solve (DCT/DST) | Excellent | Batched 1-D FFTs (cuFFT / MPSGraph / vDSP). Grid sizes are powers of two already. |
| Density gradient, Nesterov updates, HPWL | Excellent | Embarrassingly parallel per cell / per net; memory-bound vector ops. |
| RUDY / pin-density congestion maps | Excellent | Per-net rectangles into a grid (same scatter as density). |
| Global routing (pattern routes, maze with negotiated costs) | Good | On the CPU: chunks of nets are rerouted in parallel against frozen congestion, then committed in a fixed order; conflicting nets retry. |
| STA (graph propagation) | Good | Level-by-level arrival/required propagation over large designs (GPU OpenTimer/INSTA style); small designs are latency-bound, keep CPU. |
| Detailed placement (ISM, global swap) | Partial | Independent sets of cells are matched in parallel (ABCDPlace); sequential parts stay on CPU. |
| Legalization (std-cell rows, macro LG) | Poor | Sequential clustering per row; parallelize by regions/rows on the CPU instead. |
| Detailed routing, DRC | Poor | Irregular, branchy, memory-heavy; CPU threads per region. |

On Mehmet's Mac mini (Apple Silicon) the GPU path is Metal: CPU and GPU share
memory, so a Metal backend can wrap the placer's host arrays without copies.
CUDA needs device copies (positions per iteration, the netlist once).

Test races with `cmake -DHERMES_SANITIZE=thread` (GCC: libtsan) and run
`hermes_par_tests`. `./build/hermes_par_bench` prints the speedup table.

## Input and output

Readers only fill the Design; algorithms only see the Design. Every reader
and writer is a plugin in `io::Registry` (`hermes formats` lists them), so a
new format, or a newer Bookshelf variant, is one class added to the registry.

### Running on a directory

    hermes path/to/design_dir                 # detect inputs and load them (GUI)
    hermes detect path/to/design_dir          # only show what would be read
    hermes load --lef tech.lef --lef cells.lef --def top.def   # explicit LEF/DEF (also: convert)

What gets read:

1. If the directory has a `hermes.inputs` manifest, it decides, and wins over detection:

       # role  path (relative to this file; globs allowed)
       lef     tech.lef
       lef     lib/*.lef
       def     top.def
       option  def.allow_unknown_macros=1

   Roles: `lef`, `def` (LEF/DEF); `aux` or `nodes nets pl scl wts route`
   (Bookshelf); `hdb`. `format NAME` names the reader when roles do not.
   `lib`, `sdc` and `rc` go with any format: files for [timing](#timing).
2. Otherwise hermes detects: LEF+DEF (technology LEFs, those with `LAYER`
   before `MACRO`, are read first), Bookshelf (`.aux`, or the loose files), or a
   saved `.hdb`.
3. If that is ambiguous (two DEFs, two `.aux`, LEF/DEF next to Bookshelf) or
   nothing fits, hermes stops and lists the candidates and the files it saw,
   with a hint to add a manifest.

A single `.def`, `.aux` or `.hdb` file (or a manifest path) works as input too,
and so does a `.gr` routing file of the ISPD 2007/2008 contests (nets, pins and
the routing grid, no cells; `save_routes <file>` writes the routes for the
contest's script).

Nothing is written unless a command says so: `save out/design.hdb`,
`save out/design.def`, `report out/design.qor.txt`.
`hermes convert <input> out.hdb out.def out.pl` converts without running.

Kept from the input: DEF `PLACED`/`FIXED` locations and orientations are
the initial placement (`pl.user.keep_placed = true` is the default; unplaced cells
start from the usual initial placement), rows with their sites, LEF master
names (written back into DEF), net weights (DEF `+ WEIGHT`, Bookshelf `.wts`),
DBU per micron, and the Bookshelf `.route` grid.

Reader options go in the option file, or in the manifest without the `io.user.`
in front (the option file wins):

| Option | Meaning |
|---|---|
| `io.user.bookshelf.scale` | Bookshelf units to DBU (default 1); the writers divide by it again |
| `io.user.bookshelf.pl_placed` | Treat .pl locations of movable cells as placed (auto: a .pl written by hermes says so) |
| `io.user.gr.max_net_pins` | ISPD routing file: nets with more pins are not routed (default 1000, the contest's rule; 0 = no limit) |
| `io.user.def.allow_unknown_macros` | Warn instead of failing on a COMPONENT without a LEF macro |

`hermes config --all` lists them all.

Malformed input throws `ParseError` with `file:line: message`.

### Wires of nets in files

The wiring of DEF `NETS` is read with its status (`FIXED` and `COVER`: fixed, `ROUTED`:
detailed) and written again, also to `.hdb`. Kept: wires with their extensions,
`TAPER` / `TAPERRULE` and rule widths, vias with their type and orientation, `RECT`
patches, wires of `SUBNET`s. Not kept, with a warning that counts them: diagonal wires,
`VIRTUAL`, `STYLE`, `MASK`. Reading a file that hermes wrote gives the same wires.

| Option | Default | |
|---|---|---|
| `io.user.def.wires`, `io.user.hdb.wires` | true | read and write the wires of nets |
| `io.user.def.global_wires`, `io.user.hdb.global_wires` | false | write also the wires of the global router, which are else left out for every net, even one with other wires (in a DEF they are `ROUTED`, so detailed when read) |
| `gr.user.keep_detailed` | true | `global_route` leaves nets whose detailed wires connect all pins |

The wires belong to the router, not to `Design`: `DefReadOptions::wires` and
`LoadOptions::wires` give a `StoredWires`, `GlobalRouter::set_wires` takes it.

10M cells with 33.9M wires and 75.4M vias (Apple M4, 16 GB): the `.hdb` is 1.15 GB and loads
in 1.5 s, 0.7 s without the wires; the wires take 1.7 GB of memory. The DEF is 6.7 GB,
written in 13 s and read in 24 s (10 s without the wires), about as fast as the disk
gives it. A session that also shows and routes this design needs up to 12 GB.

### The .hdb design file

The native save/restore format (`hermes info x.hdb` shows its sections):

- A 64-byte header with magic, major/minor version, then a section table.
  Each section is one column of the DB (cell x, cell width, pin offsets,
  name chars, rows, ...) with its own version, element size, codec and checksum.
- Columns are split into ~1 MiB chunks, byte-shuffled (plus delta coding for
  sorted columns) and LZ4-compressed; chunks that do not shrink stay raw.
  Chunks save and load in parallel and the file is memory-mapped on load.
- A newer minor version adds sections; older readers skip unknown ones.
  A different major version is refused with a clear message.
- `x.<tag>` sections carry engine state (`SaveOptions::extra`), so a flow can
  checkpoint mid-run and continue later. `io::start_save_job` saves a copy
  in the background while the engine keeps going.
- Saves are atomic (written to `.tmp`, then renamed).

Bookshelf and DEF are the interchange formats; `.hdb` is the fast,
lossless one (names, masters, removed objects, weights, rows and route grid
included).

### Via types

A design has one table of via types (`Design::via_types()`, `db/via_types.hpp`),
for signal and power/ground vias alike. A type is the cuts on one cut layer and the
metal on the layers below and above, with its name, resistance and source.

* **From the LEF:** `LAYER ... TYPE CUT` and `VIA`. **From the DEF:** `VIAS`; a DEF
  via replaces a LEF via of the same name. A special net's via that is placed turned
  gets a type of its own. Vias made from parameters (`CUTSIZE`, `ROWCOL`, ...) get all
  cuts of their array; a `PATTERN` that leaves some out is not applied (warning).
* **A placed via** is a point and the number of its type. New types are added at
  the end, so numbers stay. Types that nothing uses are kept.
* **The global router** makes stacks: a point, the lowest and the highest layer, and 18
  bits for a type (`ViaStack::type()`, up to 262,143 types with 7 layer bits). Every via
  has a type, but most need not store it (`route/via_choice.hpp`): each cut layer has an
  **ordinary** type, and a stack without a type is that one on every cut layer
  (`RouteShapes::via_type()`). It is the type with one cut and its metal along both
  layers' directions; among several, the LEF's `DEFAULT` one, then one that keeps the
  rules, then the one with the least metal. Where a stack starts on a pin that the
  ordinary type's metal would stick out of, and another one-cut type fits inside, that
  type is stored with the via. Types do not change wires, overflow or the via count, and
  timing takes via resistance per cut layer as before. The GUI and the DEF writer use the
  same types. Vias of wide (non-default rule) wires get the same types as others.
* **In a design file** the table is the section `via.types`. Older files load: their
  power/ground via types come without cuts and with the source "unknown". Older
  versions of hermes can read new files.

`via_types` lists them, `via_types Via3` those of a cut layer, `via_types VIA34` the
shapes of one.

### Vias from the design rules

`generate_vias` makes via types from the rules of the LEF. It needs no routes and no
placement. It also runs when a design is loaded; `via.user.generate_at_load = false`
turns that off. `db/cut_rules.hpp` has the rules, kept with the cut layers and apart
from the types; `route/via_generator.hpp` makes types (`generate_vias()`) and checks one
against the rules (`check_via()`). The detailed router is meant to call the same code.

* **Rules used.** Cut layers: `WIDTH`, `SPACING` (also `CENTERTOCENTER`, `SAMENET`,
  `ADJACENTCUTS`, `AREA`), `ENCLOSURE`, `LEF58_CUTCLASS`, `LEF58_SPACINGTABLE` by cut
  class, `LEF58_ENCLOSURE`, `LEF58_EOLENCLOSURE`. Routing layers: `MINWIDTH`, `MAXWIDTH`,
  `LEF58_WIDTHTABLE`, `MINIMUMCUT`, layers that allow only one direction. Also
  `VIARULE ... GENERATE` and `MANUFACTURINGGRID`. A rule that is read but not applied,
  such as `ARRAYSPACING`, is named in the report.
* **What is tried.** Each cut size, in arrays of up to `via.user.max_cuts` cuts (2), with
  each enclosure and the metal along x or y on both layers. Metal is at least as wide as
  a default wire. Where the LEF has no enclosure rule (ISPD 2019), the enclosures of its
  own vias are used, and their cut size if none has the layer's `WIDTH`.
* **What is kept.** Shapes that keep all rules, unless another one has the same cuts and
  less metal. A shape that the design already has is not made again.
* **Report.** Per cut layer: the types made, how many shapes each rule rejected, with an
  example, and which vias of the input break a rule. `generate_vias Via3` or
  `generate_vias class=Vx` takes one layer or cut class and lists every shape tried with
  its reason.
* **Not made:** vias for wires wider than the default, and large arrays. Distances to
  other vias and wires are not checked here.
* **In a design file:** the section `via.rules`. A file without it has no rules, so
  nothing is made from it; read the LEF/DEF again for that.

### Speed

Large test designs: `./build/hermes_gen_design 50M data/synthetic/big50m`
writes a LEF/DEF pair of any size from 1000 to 500M instances (50M: 13 s, 6.1
GB, 1.6 GB of memory). The netlist is legal (one driver per input, no
combinational loops, buffered clocks, macros, ports) and the same for the same
`--seed`. The DEF is placed; `place keep_placed=0` places it from scratch.
`--hdb` also writes `design.hdb`, the same design without going through the DEF
reader (50M: 2.4 GB file, 2.1 GB of memory to write); `--hdb-only` leaves an existing DEF
alone. Open that file for the big sizes: it takes about 325 bytes per instance
at its peak (30M: 10 GB, 40M: 13 GB), the DEF 570.

`hermes_io_bench` on a synthetic design with 1M cells, 1M nets and 4M pins,
on a 4-core cloud machine (times in seconds):

| | 1 thread | 2 threads | 4 threads | File size |
|---|---|---|---|---|
| Read LEF + DEF | 1.69 | 0.94 | 0.70 | 117 MB |
| Read Bookshelf | 1.44 | 1.01 | 0.71 | 147 MB |
| Load .hdb (compressed) | 0.76 | 0.42 | 0.23 | 51 MB |
| Save .hdb (compressed) | 0.41 | 0.31 | 0.19 | 51 MB |

Uncompressed `.hdb` (232 MB) loads in 0.22 s. Writing DEF takes 0.27 s,
the full Bookshelf set 0.52 s and a `.pl` alone 0.08 s. Use
`--set log.user.levels=io=debug` to see the time of each reader phase.

From Python:

```python
from hermes import io
d, info = io.load_input("path/to/design_dir")       # or a manifest / .def / .aux / .hdb
io.write_design(d, "copy.hdb", wires=info["wires"])  # with the wires of the nets (.hdb, .def)
io.save_design(d, "run.hdb", note="after GP", extra={"state": b"..."})
d2, extra = io.load_design("run.hdb")
io.write_design(d, "out.def")                       # or .pl, .aux, .hdb
```

## Contest benchmarks

`tools/contest/contest.py` runs hermes on the ISPD 2005 and 2006 placement
cases and the ISPD 2008 routing cases, scores the result with the contest's own
Perl scripts and prints it next to the published results. It needs Python and
Perl, no packages:

```
tools/contest/contest.py list                               # cases and what is fetched
tools/contest/contest.py run ispd05/adaptec2 ispd08/adaptec1 --threads 4
tools/contest/contest.py run ispd05/adaptec2 --profile default   # hermes' own settings
tools/contest/contest.py report                             # all stored results
tools/contest/contest.py score ispd05/adaptec2 my.pl        # score any solution
```

Cases, scripts (checked by sha256), runs and `results.json` go to `--dir`, else
`$HERMES_CONTEST_DIR`, else `~/.hermes/contest`. Nothing is written to the
repository; `--archives DIR` uses archives you already have. Runs never open a window.

| Suite | Score | Lower is better |
|---|---|---|
| ISPD 2005 | HPWL of a legal placement | yes |
| ISPD 2006 | HPWL x (1 + density penalty), at the density target of the case | yes |
| ISPD 2008 | total overflow, then highest overflow, then wirelength with vias | yes |

* `--profile contest` (default) places under the contest's rules: its density
  target, no padding, no timing or routability feedback. `--profile default`
  uses hermes' own settings, so its wirelength is longer by design.
* The 2006 contest also had a runtime factor of at most 10%. It is left out, as
  in the published table used here. Published runtimes are from the computers
  of that time and are shown only for reference.
* The contest's legality script can miss overlaps, so the tool also does its own
  exact check. "legal" means that check found nothing.
* "vs best" is against the best published result listed, from the contests to
  RePlAce (2018). Published numbers and their sources are in `tools/contest/published.json`.

## Net trees

A net is split into two-pin connections by a rectilinear minimum spanning tree
(MST) over the GCells of its pins. Every connection then ends at pins, never at
a made-up point that could sit on a blockage.

**Shared wire.** The pattern step picks the L shapes of all connections of a
net together (dynamic programming over the tree), so that connections leaving a
pin on the same side run on one wire as far as they can. Congestion only
decides between choices of equal length; rip-up and reroute resolves overflow
later. Connections that share nothing take the cheapest L or Z, where wire the
net already has costs nothing. `gr.debug.pattern_overlap = false` goes back to
choosing connection by connection; `gr.private.pattern_congestion` gives
congestion a weight in the shared choice.

**Overflow.** Rip-up and reroute takes up only the connections that overflow,
that is the wire of a net between two pins or branches, and joins the parts of
the net again with A* from any point of one part to any point of another. It
searches a window around the connection that grows each time the net is tried,
so that a net can leave a large full area while most find a way nearby. Nets
tried often are tried less often, because one net that leaves an edge can be
enough. The cost of an edge rises smoothly as it fills and grows with every
iteration in which it overflows. Routing stops at zero overflow, after
`gr.user.max_iterations` (100), or when `gr.user.stall_iterations` iterations
gain less than `gr.user.stall_min_gain`.

**Layer groups.** Nets with a layer range (`Net::min_layer`, for example from
`assign_layers`) come first on their layers (`gr.user.layer_group_priority`):

- `together` (default): all nets are routed at once. A net of a group sees the
  tracks of its own layers, taken only by nets with a claim to the same layers.
  All other nets see the whole edge and have to leave when it overflows. A net
  of a group also moves aside, on its own layers, where that makes it at most 5%
  longer (`gr.private.layer_group_detour`). It gives way by any detour only
  for timing: where a net that fails its timing stays on an overflowed edge for
  `gr.debug.layer_group_patience` iterations, nets of groups with more than
  `gr.debug.layer_group_spare_slack` ps of slack leave it. The slack comes from the
  timing engine through `GlobalRouter::set_timing()`, and only when it is needed; without
  an engine this does not happen.
- `first`: the groups are routed in a pass of their own, and never move for others.
- `off`: no priority; the groups only choose their layers first.

The same holds for incremental routes and layer assignment. A design without
layer ranges gets the same routes with each of the three.

**Timing-aware routing** (`gr.user.timing`, off by default; short name
`timing_routes`). With a timing engine on, the nets that fail their timing, worst
slack first and at most `gr.debug.timing_share` (15%) of all nets, come first
like a layer group with all layers: they see little of the congestion of other nets, so
they keep to short ways, and they choose their layers before others do. The slack
comes through `GlobalRouter::set_timing()`, from the routes there were before or else
from estimated wires. Without an engine, or with no net that fails, the routes
are the same as with the option off.

**Timing per connection** (`gr.user.pin_timing`, on by default; short name
`timing_pins`). It does nothing without a timing engine that has a `TimingModel`, such as
`sta.user.engine = "graph"`. With one, every sink gets a
criticality from 0 to 1: 0.8 (`gr.debug.timing_at_zero`) at slack 0, up to 1 for the
worst one, and falling to 0 for a sink that can take a detour of
`gr.debug.timing_reach` (20) GCells before it fails. How many ps a um costs comes
from the driver's strength, the load and the wire's resistance and capacitance.

- *Net shape.* Critical sinks are connected first, from the driver. A longer way
  from the driver counts as much as the wire's resistance is worth there, so a
  strong driver on a short net still gets the shortest tree. The other sinks
  join where it takes least wire.
- *Cost.* A GCell costs `1 + (1 - timing_balance * criticality) * congestion`:
  critical connections go straight, the others make way. It is the same for
  nets with and without a layer range. `gr.user.timing_balance` (0.7) is the balance:
  0 gives the routes without timing, 1 lets the worst connection ignore congestion.
- *Slack again.* All nets of a path share its slack. After 2, 5, 11, 23 ... rounds of
  rip-up and reroute (at most `gr.debug.timing_updates`) the engine looks at the routes
  as they are, with average layers, and nets that are critical now and make a
  detour are routed again.
- *Layers.* Nets with failing sinks choose their layers before others
  (`gr.debug.timing_layers`). Where the layers of a critical net with a layer range are
  full, it takes a detour on them or the straight way on other layers,
  whichever is faster (`gr.user.timing_layer_choice`).

It works alone or together with `gr.user.timing`. The result does not depend on the
number of threads. The router learns all of this through
`GlobalRouter::set_pin_timing()`.

**Shorter wires.** After that, one round (`gr.user.shorten_passes`) takes out each
connection of the nets that are longer than the half-perimeter of their pins
and joins the two parts again by the shortest way over free tracks, from any
point to any point. It removes detours that are no longer needed and never adds
overflow. In both searches a bend costs as much as one GCell of wire
(`gr.private.maze_bend_cost`), because it needs a via.

**Layers.** The layers of all wires of a net are chosen together, by dynamic
programming over its tree, so that its vias are counted where wires and pins
meet. Nets with many pins for little wire choose first, because they gain most
from the low layers. A nearly full track costs up to `gr.private.layer_fill`
vias, and a long run one layer too low `gr.private.layer_length`, so long wires
still tend to go up. `gr.user.layer_passes = 1` lets every net choose again: a
little fewer vias for about twice the time of this step.

**Nets inside one GCell** have no edge in the GCell graph. They get a Steiner
tree on their real pin positions, with L shapes that share wire, on the lowest
routing layer of each direction. By default they take no tracks from the graph.
With `gr.user.local_net_tracks = true` (or `global_route local_net_tracks=1`)
they do: the wire of all such nets in a GCell, divided by the GCell's side, is
the number of tracks that other nets lose at its borders. An incremental route
updates these capacities, but its repair only fixes overflow that comes from the
nets it rerouted.

**GCell size.** The automatic grid makes square GCells of `gr.user.gcell_rows`
row heights (default 6). `gr.user.gcell_tracks = 15:M2` (console:
`global_route gcell_tracks=15:M2`) sizes them by tracks instead: 15 pitches of M2
wide and high, or a little more so that they fill the die. Use it where rows of
different heights are mixed. The layer is a name from the design, `M2` for its
`metal2` or `Metal2`, or a number from 1 at the bottom. If both are set, the
tracks win, with a warning; `grid_x`/`grid_y` and the grid of a route file win
over both. The placer's congestion map uses the same GCells.

**Pin connections.** For longer nets the graph's route only says which GCells a
wire runs through. The real wires follow from it: each straight wire goes where
it makes the net shortest inside its row or column of GCells, and each pin joins
the nearest wire of its net, whether that is a passing wire or one that joins
another pin. A pin from LEF/DEF is joined inside its shape: on the highest layer
it has room on, at a crossing of tracks if there is one, and at least half a
wire width from the shape's edges so that no wire sticks out (a via's metal can,
where it is wider than the wire). A shape narrower than a wire is joined at its
middle. A pin above the bottom routing layer is joined on its own layer; if no
track passes through it, vias go down to the bottom routing layer for the short
piece to a track. Bookshelf pins, and `.hdb` files saved before pin shapes were
kept, are points on the lowest layer. This changes neither the route nor the
overflow. Wirelength, vias,
the QoR report and the GUI all use the real wires; `gcell_wirelength` is the old
length from GCell center to GCell center. When a cell moves inside its GCells,
`update()` redoes only these wires. Route files for the ISPD 2008 script keep
the center-to-center routes and leave out nets inside one GCell: that format has
only tile-to-tile routes, for every router.

**Steiner trees** for longer nets are made on request only, for a pattern step run by hand:

```
global_route steiner         # trees, with their length against the MST
global_route pattern         # L and Z routes on them
global_route ripup_reroute   # repeat for more iterations
global_route layer_assign
```

Up to 9 pin GCells: iterated 1-Steiner on the Hanan grid (optimal up to 4).
Above: edge substitution (Borah, Owens, Irwin) from the MST. FLUTE is not used.
A Steiner point needs a free track on as many sides as it has connections (at
most 4). If it does not have them, because of a blockage or of nets routed
before, it moves to the GCell within 6 that keeps the net shortest. If none is
shorter than doing without the point, the point is removed and its neighbours
are joined directly, as in an MST. Rip-up and reroute connects pins and does
not hold on to Steiner points.

A plain `global_route` drops the Steiner trees and uses the MST.

## Timing

The flow knows timing only as `StaEngine` (`hermes/timing/sta.hpp`): bring the
results up to date, worst slack, total negative slack, how critical a net is.
The placer, the flow steps, the console, Python and the assistant use nothing
else, so the engine can be changed or left out with one option:

| `sta.user.engine` | |
|---|---|
| `none` (default) | No timing. The placer gives no net a timing weight, the timing step is skipped |
| `wire` | Placeholder: delay = wire length, every net against one clock period. Needs no files. It does weight long nets in placement |
| `graph` | Static timing with Liberty and SDC (`GraphSta`) |

Another engine is a class with four functions and one call at startup; then
`sta.user.engine = mine` uses it everywhere:

```cpp
class MySta : public hermes::StaEngine { /* update, wns, tns, net_criticality */ };
hermes::register_sta_engine("mine", "what it is",
    [](const hermes::TimingOptions& o) { return std::make_unique<MySta>(o); });
```

### Files

In the option file, or in the design's `hermes.inputs` (the option file wins):

```
sta.user.liberty = ["lib/*.lib.gz", "ram.lib"]     lib lib/*.lib.gz
sta.user.sdc = "design.sdc"                        sdc design.sdc
sta.user.wire_rc = "setRC.tcl"                     rc  setRC.tcl
sta.user.extraction_rules = "rcx_patterns.rules"   rcx rcx_patterns.rules
```

`wire_rc` has `set_layer_rc` and `set_wire_rc` lines as in OpenROAD's platform
files. Without it the resistance and capacitance of the LEF layers count;
`sta.user.wire_res_kohm_per_um` and `wire_cap_ff_per_um` give one value for all
wires that are not routed yet. In the manifest these files do not turn timing
on; that is `sta.user.engine`.

### Capacitance by congestion

A layer has one capacitance per um in `wire_rc` and in the LEF, but most of it
is coupling to the wires next to it. With `sta.user.extraction_rules`, a rules
file of OpenROAD's extractor (OpenRCX), the capacitance of a wire follows how
full the tracks around it are:

* The file has the capacitance per layer by the distance to the next wire, with
  metal on the layers below and above.
* The congestion map of the routes says which share u of the tracks is taken in
  each GCell. The nearest wire on a side is k tracks away with probability
  u (1 - u)^(k - 1); a layer below or above is there with probability u.
* Nets without a route yet get the mean of the layers, more or less of it by
  where they are, so an optimizer does not plan with too little.

`sta.user.coupling = false` turns it off. Without a rules file, before a route,
and for layers the file does not have, everything is as before: one capacitance
per um. Resistance does not change. Widths of non-default rules get the
capacitance of the default width. The map stays as it is until the routes
change, so an incremental update still gives what a full one gives.

### Model

* Cells: NLDM delay and slew tables, rising and falling edges apart. Tables
  for different `when` conditions: the worst one for setup, the best one for hold.
* Wires: along the global routes when they are up to date, layer by layer with
  vias; else along a Steiner tree on the pins. The driver sees a pi model and
  an effective capacitance, sinks get Elmore time constants.
* Constraints: clocks (also generated or inverted; between two clocks the
  closest edges count), latency, uncertainty, input and output delays, false
  and multicycle paths, max and min delays, clock groups, case analysis,
  loads. Constants from tie cells and case analysis go through the logic. SDC
  commands without effect are listed in a warning.
* Updates: an attached engine follows the changes that the design reports and
  computes only what depends on them. The result is the same as that of a full
  update, bit for bit, with any number of threads.
* All state is in the engine, nothing in `Design`.

Not there yet: propagated clocks (clocks are ideal), clock gating checks, time
borrowing of latches, `-through`, signal integrity.

### Compared with OpenROAD

ASAP7 designs, the same OpenROAD placement, libraries, SDC and wire RC, before
routing. ps; hold is register to register:

| | ibex (21k cells) | OpenROAD | swerv_wrapper (114k cells) | OpenROAD |
|---|---|---|---|---|
| Worst setup slack | -111.4 | -112.2 | -46.9 | -45.0 |
| Total negative slack | -45430 | -45352 | -1634 | -2225 |
| Failing endpoints | 934 of 3690 | 933 | 114 of 29511 | 135 |
| Worst hold slack | 38.4 | 38.3 | 31.1 | 31.1 |
| Slack of a pin, median difference | 1.9 | | 2.6 | |

With wires of no resistance and capacitance, swerv_wrapper agrees to 0.01 ps;
ibex differs by 5 ps, because `when` tables are not picked by constant inputs.

### Speed

Apple M4, estimated wires. The 1.1M cells are ten copies of swerv_wrapper:

| | ibex | swerv_wrapper | 1.1M cells |
|---|---|---|---|
| Full update, setup, 1 / 4 / 10 threads | 65 / 19 / 14 ms | 427 / 121 / 75 ms | 4.5 / 1.3 / 0.8 s |
| with hold, 10 threads | 26 ms | 151 ms | |
| 1 cell moved | 0.3 ms | 0.2 ms | 0.3 ms |
| 100 cells moved | 6 ms | 11 ms | 16 ms |
| 1000 cells moved | 14 ms | 30 ms | 113 ms |
| Memory (with hold) | 9 MB (14) | 39 MB (55) | 356 MB |

Reading the 205 cells of the libraries takes 0.05 s.

### In placement

Every `pl.user.timing_interval` iterations the placer asks the engine for the
critical nets and gives them more weight. Placed by hermes from the start and
routed; slack by `graph` on the global routes:

| | Engine in placement | Worst slack | TNS | Failing endpoints | Routed wirelength | Timing feedback |
|---|---|---|---|---|---|---|
| ibex | `none` | -120 ps | -51.2 ns | 961 | 73322 um | |
| | `wire` | -120 ps | -51.2 ns | 942 | 73190 um | 0.01 s |
| | `graph` | -95 ps | -37.5 ns | 864 | 73616 um | 0.5 s of 3.1 s |
| swerv_wrapper | `none` | -194 ps | -90.8 ns | 793 | 738170 um | |
| | `wire` | -174 ps | -84.7 ns | 800 | 737062 um | 0.02 s |
| | `graph` | -37 ps | -2.8 ns | 208 | 739335 um | 2.5 s of 20.9 s |

3 threads, detailed placement without slack in its cost. With it
(`pl.user.detailed_timing`, on by default), `graph` in placement, average of 3 seeds:

| | Detailed placement | Worst slack | TNS | Failing endpoints | Routed wirelength |
|---|---|---|---|---|---|
| ibex | without slack | -94.9 ps | -38.0 ns | 884 | 73735 um |
| | with slack | -93.1 ps | -37.1 ns | 888 | 73936 um |
| swerv_wrapper | without slack | -42.4 ps | -4.0 ns | 267 | 739333 um |
| | with slack | -34.0 ps | -2.2 ns | 156 | 739429 um |

It takes 0.2 to 0.3 s more on swerv_wrapper (114k cells, 10 threads).
`hermes_sta_bench` measures the engine alone.

## Timing optimization

`optimize` changes a placed design that has a LEF library until its timing is
met, or nothing helps any more. It needs `sta.user.engine = graph`. In `flow` it
runs after placement with `flow.user.optimize = true` (off by default).

| Step | What it does | Its counterpart |
|---|---|---|
| `size_up` | Stronger gates of the same function | `size_down`: smaller ones where the timing allows it |
| `buffer` | Trees of buffers in slow nets; a buffer in front of the sinks that can wait | `remove_buffers`, also those of the input netlist |
| `assign_layers` | A range of fast routing layers for a net, if the congestion map has room | `release_layers` |
| `fix_hold` | Delays (weak buffers, delay cells) where signals come too early, out of spare setup slack | `release_hold`: those that hold does not need any more |
| `place` | Legal places for changed cells (`incremental_place`) | |
| `route` | New routes for changed nets (incremental global route) | |
| `timing` | A line in the log | |

`steps=size_down,place,route,size_up` runs just these, in this order; every
step works on the design as it finds it, and any can be left out or come more
than once. `place=batch` and `route=batch` do that after every batch of
changes, `step` after every step. Timing uses the routes of nets that did not
change since they were routed, and estimates the others.

### How a step works

1. For every target (a gate or a net) it tries many changes against the same
   frozen timing, targets in parallel: all sizes; the best buffer trees by van
   Ginneken's dynamic programming; ranges of layers. Each is computed with the
   Liberty tables, down to the slacks behind the net. The best one counts, by
   the negative slack it removes less a price for its area and its added wire
   (removing a buffer has to be worth the wire it adds, too).
2. The best changes of all targets that have no net in common are made
   together, in the order of their scores.
3. Timing is updated. If the design did not get better, the batch is undone and
   its two halves are tried one after the other, and so on, so that one bad
   change does not take the good ones with it (up to 16 tries).
4. This repeats until a batch brings less than 0.2% of the TNS.

The result does not depend on the number of threads. Everything can be undone
with a `Transaction` around it.

### Hold

`fix_hold` needs hold checks: `sta.user.hold = true`, or `optimize hold=1`. It is in
the default steps before each of the last two `place`, and does nothing without them.

- It works on nets with a hold slack below `opt.user.hold_slack` (3 ps). For each one it
  tries rows of up to `opt.debug.max_delays` delay cells in front of all, half or one of the
  sinks that are too early. The cells are the buffers of the library with the most delay
  for their area, and the quickest one for small gaps (`opt.user.dont_use` counts).
- Early times say what a delay brings, late times what it costs. Each delay leaves
  `opt.user.target_slack` for setup, and takes nothing where there is less already. Where
  that leaves no room the endpoint stays, and the log says so. Several delays on one path
  can take a little more; a batch that leaves less than half of the target is undone.
- A delay counts once for each failing endpoint behind it (`TimingModel::endpoints_behind`),
  so one that helps many goes before one for each. Two delays on the same failing path are
  never in one batch.
- The cells are named `opt_hold_<n>`. `release_hold` takes out those, and only those, that
  hold can do without, e.g. after another change.

With hold checks on, `size_down`, `remove_buffers`, `release_layers` and `release_hold` must not
harm hold. `size_up`, `buffer` and `assign_layers` may: setup goes first, and `fix_hold` comes after
them. Without hold checks `remove_buffers` leaves the `opt_hold_` cells alone.

Clocks are ideal, so **the skew between registers is not in the hold slack**. Until the
engine has propagated clocks, `set_clock_uncertainty -hold` in the SDC has to stand for it.

### Layers

For each pair of neighboring layers the delay per micron of a line with the
best buffers at the best distance is computed; the fastest pair is the group
that nets get (`opt.user.layer_group` names another one, `opt.debug.layer_groups`
allows more than one). A net gets it if at least 95% of the GCells on its way
have room there: `opt.user.layer_room`, 80% of the tracks. Otherwise it is left for `buffer`.
The range is `Net::min_layer` and `max_layer`. The router puts such nets on
layers first, moves others out of their way, and leaves the range only for the
way to the pins or where it would be more than one track over.

There are two congestion maps (`RouteUsage3D`), in tracks per layer and GCell.
`demand` is the wire of all nets. `first` is only that of clocks and of nets that
have layers; the room for one more is measured against it, because the router
makes all other nets give way. Power and ground are off the capacity of
both. So without clocks and layers only power and ground take room.
`first` holds a net on its layers as soon as it has them, routed there or not.

Layers can also come from the user (`Design::set_net_layers`, or in Python
`design.set_net_layers(net, min_layer, max_layer)`). They count from the start,
and no step changes them: `release_layers` takes back only what
`assign_layers` gave (`Net::layers_by`, saved in .hdb), and the nets behind new
buffers get the same layers with the same mark. Layers in an .hdb file
without that mark count as the user's.

**Layer adherence.** `layer_adherence` shows how well the routes keep nets on their
layers, per group of layers (the user's and those of hermes apart) and for the nets that
lose the most delay; `net=NAME` shows every sink of a net:

- *kept*: share of the net's wire that is on its layers.
- *from driver*: share that the signal reaches before the first loss, and *1st loss*, how far
  from the driver that is. A loss near the driver costs more, because all that is behind it
  has to be charged through it.
- per sink: the same for the way from the driver to that sink, its slack, and the *delay lost*:
  the Elmore delay, with the driver, less that of the same route with the lost wire on the
  layers. This is the best single number: it knows where the loss is. It needs an engine
  with a `TimingModel`; without one the lengths are there, not the ps.
- *access*: wire within two GCells of a pin along the route (`climb=`), and wire in a direction
  that the range has no layer for. It cannot be avoided and is not a loss.

In C++ it is `LayerAdherence::measure()` and `layer_adherence()` (`hermes/timing/layer_adherence.hpp`),
in Python `hermes.layer_adherence(design, timing, router, net="", count=20)`.

`release_layers` uses it after a route: a net that fails its timing, keeps less than
`opt.user.keep_adherence` (90%) of its wire on the layers and would do as well
without them loses them, so that `buffer` can work on it. `assign_layers` does not give it
layers again until it was buffered. Nets with layers from the user are only reported.

### Your own step

```cpp
class MyStep : public hermes::OptOperation { /* targets, evaluate, apply */ };
hermes::register_opt_operation("my_step", "what it does", [] { return std::make_unique<MyStep>(); });
```

It can then be named in `opt.user.steps`. What it needs to know about timing
comes from `TimingModel` (`hermes/timing/timing_model.hpp`); every timing engine
that returns one from `StaEngine::model()` works.

### Measured

ASAP7, after placement and global routing; Apple M4, 10 threads, default steps:

| | ibex, 900 ps | | swerv_wrapper, 1300 ps | |
|---|---|---|---|---|
| | before | after | before | after |
| Worst slack, routed | -94.7 | 3.5 | -35.0 | 3.3 |
| TNS, routed | -37440 | 0 | -2441 | 0 |
| Std cell area | 2405 um^2 | -9.1% | 14068 um^2 | -6.7% |
| Buffers added, removed | | 205, 640 | | 0, 1977 |
| Routed wires | 73.8 mm | -1.2% | 739.5 mm | -1.3% |
| Seconds, 10 threads (1 thread) | | 1.8 (5.1) | | 5.6 (23.0) |

The times are from a machine that was busy with other work.

OpenROAD reads the optimized ibex with a worst slack of 5.3 ps before routing
and legal placement. Its own `repair_design` and `repair_timing` on a slightly
older placement: -2.3 ps, area +0.3%, 6 s. With a clock that cannot be met
(750 ps): TNS -127564 against -147459, but worst slack -158.7 against -151.1.

Not there yet: sizing and buffering in one step, moving pins or gates of a
path, inverter pairs, sizing for slew limits. `max_growth` (10%)
limits the area.

## QoR report

Every run ends with a quality report, printed and written to
`<out>/<design>.qor.txt` and `.qor.json` (`--no-qor` skips it;
`FlowReport::qor`, `hermes.compute_qor(design)` in Python):

* **Placement density**: bins of 10 row heights. Utilization = movable cell
  area / free area (free = bin minus fixed cells). Average, peak bin, and the
  ISPD-style density overflow `sum max(0, movable - target * free) / movable area`.
* **Evenness**: coefficient of variation (std / mean) of bin utilization over
  bins with at least 20% free area, and the share of those bins above the
  target density and above 100%.
* **Congestion (3-D)**: one model for everything, the GCell *track* model of
  `route/route_usage.hpp`. Per metal layer and GCell, capacity is the number
  of tracks crossing it (extent / pitch, less those that macros, cell
  obstructions and power/ground metal block, see below) and demand
  is the wire length on that layer inside it divided by the GCell length,
  plus the vias that pass through the layer.
  Per layer: capacity, demand, overflow, average and max utilization,
  overflowed GCells; totals per direction, ACE(0.5/1/2/5%) and RC (DAC 2012
  style, on GCells), the 10 worst GCells, and the RUDY estimate the placer
  uses on the same GCells and capacities, so the two can be compared.
* **Power/ground metal** (DEF SPECIALNETS: rails, straps, rectangles, vias with
  the enclosures of the LEF/DEF via types) takes tracks from the capacity. Each
  track is tested by itself: metal closer to it than half a wire plus the
  spacing blocks it, plus the end-of-line (EOL) spacing at both ends.
  Overlapping metal counts once. No wire passes a blocked spot, but one can
  end before it, so a track is lost for each half of a GCell in which it is
  blocked. A gap left along a track is closed when it is
  below `2 x EOL + pg_mar_factor x (minimum area / width)`; the factor
  (default 2) is there because a gap that just fits the shortest legal wire is
  hard to hit. Without EOL or AREA in the LEF, the default spacing and one wire
  width are used, with a warning. The shapes stay as read (GUI layer `PG`, off
  by default; `.hdb` keeps them, the DEF writer does not write them). Designs without PG shapes (Bookshelf) can keep a
  share of the tracks free: `db.model.user.pg_reserve = 20`, or one percentage per
  layer from the bottom, `[0, 0, 10, 10, 20, 20]`. The factor is
  `db.model.user.pg_mar_factor`; `global_route` takes both by their short names.
* **Routing blockages** (DEF `BLOCKAGES`, `- LAYER ...`, rectangles and
  polygons) take tracks like obstructions, with the layer's minimum spacing or
  their own `SPACING` or `DESIGNRULEWIDTH`. Over the whole die they close the
  layer. One that belongs to a component counts only while that is fixed; those
  for `FILLS` and `SLOTS` are not for wires. `.hdb` keeps them, the DEF writer
  does not write them, and the GUI does not draw them.
  `db.model.user.routing_blockages = false` ignores those over a part of the die.
* **Obstructions** (LEF MACRO OBS, and the power/ground pins of the cells) take
  tracks in the same way, shape by shape and layer by layer, each with its
  spacing: the layer's minimum spacing for OBS (`USEMINSPACING OBS OFF`,
  `SPACING` and `DESIGNRULEWIDTH` are honored). Metal of PG shapes and cells
  on the same track counts once. The edge between two GCells has the tracks
  that are open from one center to the other. The pins of a macro that blocks
  every layer stay reachable: one track from the nearest side for each. Macros
  without OBS in the library, and all macros of Bookshelf designs, block the
  lowest `db.model.user.macro_blocked_layers` layers (4) completely, or the
  layers that the route file lists.
* **Stacked vias**: a via that passes through a layer on which its net has no
  wire takes part of a track there: the shortest metal the layer allows
  (minimum area / width) plus the end-of-line spacing, over the GCell's
  length. It counts as one track wide, also where it is off track because the
  layers have different pitches; the vias are not moved. Vias to a pin start at
  the pin's own layer (the lowest if the input has no pin shapes). Rip-up and reroute has
  no layers yet and works with an estimate from the pattern routes; after layer
  assignment the real vias count, and new overflow is repaired.
  `db.model.user.stacked_via_tracks = false` turns this off.
* **Routing layers**: wires use the layers from `gr.user.bottom_routing_layer`
  to `gr.user.top_routing_layer`, each a name (`M1`, `Metal1`) or a number from 1. By
  default (`auto`) that is the second wiring layer up to the highest one (all, if
  there are fewer than three). Layers the LEF/DEF reserves are left out: a
  `LEF58_TYPE` (such as `PADMETAL`, `MIMCAP`, `HIGHR`) or `LEF58_BACKSIDE` in the
  LEF, or a DEF routing blockage (`- LAYER m [+ EXCEPTPGNET] RECT ...`) over the
  whole die; naming such a layer as bottom or top uses it anyway. A layer with
  only power shapes, or without `TRACKS`, is not left out on its own. DEF routing
  blockages over a part of the die are not counted yet (there is a warning).
* **Direct pin connections**: two pins of a net closer than
  `gr.user.direct_pin_connection_length` are joined right on the layer of the
  lower one if that is below the bottom routing layer, so they need no via up.
  By default these are pins on the lowest layer; two pins that are both higher
  are not joined there. The limit is a multiple of the GCell side (`1x`, the
  default) or a length (`1.5um`, `300dbu`); `0` turns it off. The wires lie on
  that layer's tracks and run in its direction. If the pins are not on one line,
  the part across is on the next layer up, and only if it stays in one GCell;
  else the net is routed as usual. A pin may get to a wire of its net on the
  next layer the same way. Wires below the routing layers take no capacity: a
  detailed router finds the way for wires this short. In LEF designs both pins must be in
  the same row, because of the power rails between rows. A GCell whose pins all join pins in other GCells
  needs no route. Not used with a contest's `.route` grid.
* **Pin density**: where more nets must leave a window of 1x1 to 4x4 GCells
  than tracks cross its border, the excess overflows whatever the routes are;
  only moving cells helps. Rip-up and reroute does not work on that part once
  no track of the border is free: a net with a pin inside keeps its way out,
  while nets passing through still move away, and long connections are still
  rerouted for overflow elsewhere. The result says how much of the overflow it
  is and where the worst spot is (`gr.private.dense_spot_size = 0` turns it off).
  Before routing (in placement), a single GCell also pays for its vias: nets
  fill the lower layers first, and each one that climbs takes part of a track on
  every layer it passes. GCells without room for the vias themselves, such as
  cells under a macro, are listed apart (`DenseSpots::no_via_room`).
* **Wirelength (3-D)**: HPWL (and weighted), routed length per layer, vias
  per cut layer.
* **Maps** for heatmaps (GUI, dashboard): `density.util`,
  `density.overflow`, `congestion.<layer>.util`, `congestion.h.util`,
  `congestion.v.util`, `congestion.overflow`, `rudy.util`, `vias.total`.
  In Python `numpy.asarray(report.map("congestion.h.util"))` is a (ny, nx) view.

What is real and what is estimated (the report says so in its notes):

| | Source |
|---|---|
| Density, evenness, HPWL | Exact |
| Total routed length, 2-D (per direction) congestion | The global router's real routes (star + L-shapes; the router is still a stub) |
| Per-layer length and congestion, vias | Estimated: a greedy length-based layer assignment of those routes (short runs low, long runs high), until the router assigns layers |
| Layer stack | Technology LEF (`LAYER ... TYPE ROUTING`, now stored in the Design and the `.hdb`), else a Bookshelf `.route` file, else an assumed 6-layer stack (noted in the report) |

Known disagreement: the log lines "placement ... routing overflow" (RUDY) and
"global route ... overflow" use the old 2-D map and are not comparable (RUDY
spreads HPWL over the net box; the router counts whole GCells crossed and
nothing inside a GCell). The report states this and uses the 3-D track model
for both; the placer and router move to that model with the real router.

Cost (`hermes_qor_bench`, 1M cells / 4M pins, 4-core cloud machine, 4 threads):

| GCell grid | 3-D route usage | Report (density, congestion, RUDY, wirelength, maps) |
|---|---|---|
| 64 x 64 | 0.25 s | 0.06 s |
| 256 x 256 | 0.14 s | 0.07 s |
| 1024 x 1024 | 0.23 s | 0.26 s |

With long (random-placement) nets: 0.3-0.45 s for the usage and 0.08-0.4 s
for the report. Everything is parallel and deterministic (integer
accumulation; same report for any thread count, tested).

## Run tracking and dashboard

Every batch run (`hermes <design> --no-gui -c ...` or `-s file`) is registered in a local SQLite
database, `~/.hermes/runs.db` (`track.user.db`, env `HERMES_RUNS_DB`;
`track.user.enabled = false` to skip): settings, options that differ from the defaults, input, command line, source version (`git
describe`, or a hash of the sources), host, OS, CPU, cores, memory, threads,
live progress and stage, stage timings, metrics (global placement HPWL and
overflow per iteration), log messages (info and up), the QoR report and its
maps, peak memory, exit status and error. A run that dies without finishing
shows as "lost" once its heartbeat stops. Ctrl-C cancels at the next safe
point and records the run as cancelled.

```bash
hermes design_dir --no-gui -c flow --set track.user.run_name="td 0.65" --set track.user.tags=sweep,adaptec2
python3 tools/dashboard/hermes_dashboard.py           # http://localhost:8765
```

The dashboard lists live and past runs (filter by design, name, host, tag),
shows a run's progress, stage timeline, metric charts, QoR tables,
heatmaps, log and settings, and compares runs (results with deltas,
stage times, settings that differ, overlaid charts). It needs only Python's
standard library.

Watching remotely:

* **One machine** (e.g. the Mac mini): start the dashboard there with
  `--host 0.0.0.0 --token SECRET` and open `http://mac-mini:8765/?token=SECRET`
  from another device on the network, or over a VPN such as Tailscale, or
  through an SSH tunnel (`ssh -L 8765:localhost:8765 mac-mini`, then
  `http://localhost:8765`).
* **Several machines**: run one dashboard as the central server and start
  engines with `track.user.server = "http://server:8765"` (or env
  `HERMES_TRACK_SERVER`) and the token in env `HERMES_TRACK_TOKEN` or in a file
  named by `track.user.token_file`. Each engine keeps its local
  database and also pushes the run live; an unreachable server only costs a
  warning and retries.

Speed: the engine never waits for I/O. Tracking calls append to an
in-memory queue (50-130 ns per call) and a writer thread commits to SQLite
every 0.5 s and pushes to the server. With no active run, `track::metric()`
costs one load and branch (2 ns). If the queue overflows (more than 200k
events between flushes), events are dropped and counted, never blocked on.

```cpp
track::metric("route.ripup.overflow", iteration, overflow);   // from any engine
```

```python
with hermes.track.Run(name="sweep", design=d.name, tags=["py"], settings_json=opts.to_json()) as run:
    report = hermes.run_flow(d, opts, tracker=run)    # progress, stages, metrics, QoR
    run.metric("my.metric", 1, 0.5)
print(report.qor)
```

## GUI (hermes_gui)

A viewer and front end that opens in well under a second and stays usable
while engines run. C++ with Dear ImGui on OpenGL 3.3 (GPU instancing). The
engine builds without it (`-DHERMES_BUILD_GUI=OFF`).

```bash
# macOS: GLFW from Homebrew (else CMake downloads GLFW 3.4)
brew install glfw
cmake -S . -B build && cmake --build build -j --target hermes_gui

./build/hermes_gui                                  # empty window: open or generate a design
./build/hermes_gui path/to/design_dir               # anything `hermes <path>` reads (.hdb is fastest)
./build/hermes_gui -c "synth 1000000"               # synthetic 1M-cell design
./build/hermes_gui d.hdb -c "flow; heatmap density" # console commands after start (same as `hermes d.hdb -c ...`)
./build/hermes_gui --bench                          # frame-time benchmark on 1M cells (writes hermes_gui_bench.json)
./build/hermes_gui d.hdb --screenshot view.png      # render once, save a PNG, quit (--set gui.debug.hidden=true: no window)
```

The keyboard follows the mouse, no click needed: over the canvas the keys below
work, over a panel the arrows and Page keys step through it, and over the console
or the assistant you can type at once. The letter, `+` and `-` keys work over
panels too. Unfinished text in a field keeps the keyboard until Enter, Esc or a
click elsewhere. A console opened with `` ` `` keeps it as well, until the mouse moves
onto the canvas from a panel.

Zoom and pan (EDA-style; the mouse actions need the mouse on the canvas):

| Action | Mouse / trackpad | Keys |
|---|---|---|
| Zoom in / out | wheel (about the cursor); Mac: pinch, or Cmd + two-finger scroll | `=`/`+`, `-`, PageUp/PageDown (about the center) |
| Zoom to a box | right-drag, or Shift + left-drag | |
| Select an object / add it or take it out | click / Shift + click | `select cell NAME`, `select add ...`, `select remove ...` |
| Select what is in a box / add it | Option (Alt) + left-drag / with Shift, too | `select region=x0,y0,x1,y1` |
| Set the region to work in | R, then left-drag (Esc: never mind) | `region set x0,y0,x1,y1` |
| Pan | left-drag on the canvas, middle-drag; Mac: two-finger scroll; Shift + wheel sideways | arrows (15% of the window), Shift + arrows (50%) |
| Fit the whole design | | `F`, Home, Ctrl/Cmd + 0 |
| Zoom to the selection | double-click | `Z` |
| Previous view | | `B`, Backspace |

Key zooms, fit and box zooms ease over 160 ms; the wheel and pinch act at
once. "Previous view" steps back through fits, box zooms and each burst of
wheel / key / drag moves. Console: `zoom fit | in|out [factor] | back | x0 y0 x1 y1`.

Mouse: click selects, Ctrl/Cmd-drag moves the selected cell (Ctrl/Cmd-Z
undoes). Keys: Esc closes the console, then clears the selection; `` ` `` console, L layers panel, I inspector, W wires,
A assistant. Dropping a directory or file on the window opens it.

Panels float over the full-window canvas: a top bar (open, run flow, place,
QoR, cancel, progress), **Layers** (show / pick per layer, colors, counts,
heatmap overlay with opacity, range and legend), **Inspector** (find by name;
of several selected objects, their number, area, wire length and a list;
cell, net and pin details with clickable pins and nets; last run and QoR
summary with map buttons), an optional **Console**, an optional
**Assistant** chat (see [AI assistant](#ai-assistant-optional)), and a status bar
(coordinates in um, zoom, level of detail, timings).

### How it stays fast

* **The window comes first.** It opens before anything is read (first frame
  in ~70 ms); loading runs as a background job with a progress bar.
* **Level of detail.** The scene worker turns each design snapshot into
  (1) a std-cell density image of the whole die, drawn while more than
  100k cells are in view and cells are under ~2.5 px (a 1M-cell chip shows up as soon as it is loaded), (2) one
  20-byte instance per std cell, sorted into tiles so a frame draws only the
  tile rows in view with one instanced draw each, plus macros and I/O pins,
  and (3) a **detail** window around the view: pins on zoom-in, and wires and
  vias of the visible layers, built in the background and replaced as you pan.
  Vias are drawn with their cuts and metal once a cut is 2 pixels wide, else as dots.
* **Frames don't depend on design size.** Geometry goes to the GPU once per
  scene; a frame sets the view and issues a few dozen instanced draws. When
  nothing changes the app sleeps (no busy loop).

### Non-blocking

The GUI never reads the Design while an engine runs. `gui::Session` owns the
Design and runs every engine (load, flow, placement, QoR, save) as a
`JobHandle` job on all but one hardware thread. The UI thread reads only the
latest `DesignSnapshot`; the scene worker rebuilds the scene whenever a newer
snapshot is published (the placer publishes every 0.2 s), so placement plays
out live. While a job runs: view, zoom, pan, layers, select, inspect,
heatmaps and read-only console commands all work; edits (move, undo, open,
run) are refused with a message. Cancel stops the job at its next safe point.

### Layer rules, tracks and overflow

`via_types [cut layer|type]` lists the via types of the design (see [Via types](#via-types)).
`generate_vias [cut layer] [class=C] [max_cuts=N]` makes more of them (see
[Vias from the design rules](#vias-from-the-design-rules)).
`layer_info [layer]` lists each routing layer's default width, spacing, pitch
(when it is more than width + spacing), sheet resistance, area and edge
capacitance, and tracks. They come from the technology LEF (or a Bookshelf
`.route` file) and the DEF `TRACKS`; `*` marks a value hermes derived and `-` one
the design does not give.

**Wires** (key W, `layer wires off`) hides the wires of all layers but
leaves the layers on, to see only the overflow or the tracks. A selected net stays
highlighted.

**Vias** (`layer vias on`) draws the vias of the layers that are on, or of all layers if
none is: the cuts in white and the metal below and above in the layers' colors, at the
real size of the via's type. It does not depend on the Wires switch. With PG on, it adds
the cuts of power/ground vias. Zoomed out, and in designs without via types (Bookshelf), a
via is a dot. A click on a via selects its net; the inspector lists the net's via types.

**Tracks** (`layer tracks on`) draws the preferred-direction tracks of the
visible routing layers once they are a few pixels apart. A design without
`TRACKS` gets them from the pitch and the LEF `OFFSET`, and the panel says so.

The **Overflow (visible layers)** heatmap (`heatmap overflow`) follows the
visible routing layers after a global route: tracks used minus tracks available
per GCell, blue where free, yellow to red where over. Layers of one direction are
added up. With both directions on, a GCell has the color of its worse one; hover
it for the exact numbers per direction and layer. They are the QoR report's.

### Wires

The GUI draws the global router's own routes, each wire on the layer the router
chose. Before `global_route` (or `flow`) there are no wires; the Layers panel
says so. Routing layers, vias, rows and the GCell grid start hidden: turn on the
ones to see (**All layers** / **No layers**; console: `layer M3 on`,
`layer metals on`). Wires show at any zoom. The number next to a layer counts its
wires in the whole design.

When a routing job ends, `GlobalRouter::shapes` makes an immutable copy of all
routes (`RouteShapes`, 16 bytes per wire), so drawing never touches the router.
After an edit the old wires stay, with a note to route again; a new placement
drops them. Every wire lies on a track of its layer (DEF `TRACKS`; without
them one per pitch, rounded to whole units if the pitch is fractional). Wires of
different nets may lie on each other: sorting that out is the detailed router's
job. A pin is joined where a track runs through its shapes if there is such a
place. Else it gets a short piece, at most about half a pitch, to the nearest
track on its own layer. No wire runs against its layer's direction, whether or
not the LEF allows it. Where the LEF wants wires on tracks
(`LEF58_RIGHTWAYONGRIDONLY`, `LEF58_RECTONLY`), such a pin cannot be reached by
the rules; those are counted in a warning (GRT-0031). Via stacks may miss the track crossings of layers in between.
Selecting a
net whose cells moved since the route adds a thin line from each such pin to the
nearest wire.

Every wire has a width (`WireSegment::width`, database units) and is drawn at
that width, but never thinner than a visible line. The width comes from the
net's routing rule on that layer, else the layer's LEF `WIDTH`, else half the
pitch. Routing rules are the LEF `NONDEFAULTRULE` and DEF `NONDEFAULTRULES`
entries (`Design::route_rules`, `Net::rule`); LEF/DEF and .hdb round trips keep
them. Wires wider than their layer's default are NDR wires: they keep a thicker
minimum line, and **Only NDR nets** in the Layers panel (console: `ndr on`)
hides all other wires and dims the cells (and turns on all layers if none is
on). The global router does not yet charge
extra tracks for wide wires.

Clicking a wire selects its net: the whole net is highlighted, across the whole
die and on all layers, with the clicked wire in amber and dashed white lines from the
route to pins it does not reach (their cells moved since), and the inspector lists the net's rule and
wire widths per layer. `App::click_target` is the one place that decides what a
click on a wire selects. Console: `click x y` (um).

A selected net that is not routed shows **fly lines**: dashed white lines from
the pin that drives it (without one: from an inout pin, else the first pin)
straight to each other pin. They go away once the net has wires. At most 50,000
are drawn for one net; the inspector gives their number and says when some are
left out. Unselected nets have none.

### Deleting

`delete routes|insts|nets` takes names, `selected`, `region=x0,y0,x1,y1` (microns) or
`all`. Without a target it is an error. `undo` brings everything back, wires too.

| | deletes | stays | in a region |
|---|---|---|---|
| `routes` | wires and vias of the nets; with `fixed=yes` also fixed ones | nets, cells, power and ground | the whole route of every net with a wire that touches it |
| `insts` | cells and macros that are not fixed; with `fixed=yes` also the fixed ones | their nets, without these pins | cells wholly inside |
| `nets` | nets with their wires; with `fixed=yes` also those with fixed wires | cells | nets with all pins inside |

The tracks of deleted wires are free at once. A net that lost a pin to `delete insts`
keeps its old wires until the next `global_route`, which reroutes only such nets; with
fewer than two pins left it loses them (fixed wires stay). Timing estimates the wires of all these nets
until then. Deleting a macro makes the next `global_route` a full one.

Delete (or Cmd/Ctrl-Backspace) deletes the selected cells (not the fixed
ones) and the wires of the selected nets. `set gui.user.undo_button true` adds an Undo
button to the toolbar; the same option in `hermes.cfg` keeps it there.
The undo history ends at steps that place cells or optimize. After a full
`global_route`, `undo` still brings back cells and nets, but not the old wires.
New kinds of objects: `hermes/flow/delete.hpp`.

### Wire status

Every wire and every via has its own status. The net inspector counts them, a stack of
vias as one per cut layer like `global_route` and DEF do, and shows that of the wire that was clicked with a button to fix or free it.

| Status | |
|---|---|
| `global` | made by the global router, which may change them (every new route) |
| `detailed` | read from a routed DEF, or set with `wire_status`. `global_route` leaves them while they connect all pins of their net (`gr.user.keep_detailed`), else it replaces them; `place` drops them. Both say so |
| `fixed` | stay as they are |

`wire_status fixed clk` fixes all wires of a net, `wire_status fixed clicked` the one that
was clicked, `wire_status fixed region=10,10,20,20` those that touch the area and the vias
inside. `wire_status global ...` frees them, and `wire_status` alone counts them. Fixed wires:

* stay through `place`, a full `global_route` and `delete` (without `fixed=yes`), which take
  the other wires of the net. Other nets see their tracks as used. The congestion
  estimate inside `place` does not.
* are part of the net's route: the router makes the rest, joined to them. If cells
  move, they stay, and `global_route` joins the pins to them with new wires.
* keep their net as it is in `optimize`: no buffers in it, no other layers.

A pin is connected to a wire that stays if the metal of the wire, or a via, touches one of the
pin's shapes on its layer; a pin without shapes is a point
on the lowest metal. Wires are joined where they touch on a layer, and through vias. This is checked only for
nets with such wires, after reading them and when pins or wires changed. `wire_status` says how many nets are open.

`undo` does not take back `wire_status`. DEF and `.hdb` files store it, see
[Wires of nets in files](#wires-of-nets-in-files). Designs with only `global`
wires need no memory for it. Else it is one byte per net, and for each net with other wires
24 bytes and 13 per wire and via (about 130 per net).
New statuses: one value in `hermes/route/wire_status.hpp`, one line in `wire_status.cpp`.

hermes takes up to 127 routing layers; a design with more is an error. `kLayerBits` in
`hermes/db/layer_limits.hpp` sets the limit for all of hermes. A wire takes 12 bytes in the
copy of the routes for the GUI, one longer than 8,388,607 DBU another 12 for each such length.

### Selecting several objects

* `select cell u1 u2 u3`, `select net clk*` (wildcards `*` and `?`; `[` and `]`
  are plain characters), `select region=x0,y0,x1,y1` (cells wholly inside),
  `select net region=...` (nets with all pins inside), names and a region together.
  `select add ...` and `select remove ...` change the selection, `selection`
  prints it. If a name or a pattern matches nothing, that is an error and the
  selection stays as it was.
* Option/Alt-drag takes what is shown and can be picked: cells, macros and I/O
  pins wholly inside the box, and nets with a visible wire inside it. It leaves
  out cell pins, power metal and obstructions; Shift-click adds those.
* Steps: `incremental_place cells=selected`, `layer_adherence net=selected`.

`SelectionWorker` (`gui/scene/selection.hpp`) finds the objects, adds them up and
builds the highlight on its own thread, so a box over millions of cells does not
stop the view. A selection takes 4 bytes per object. Over 300,000 selected cells
are drawn as an image, and one by one once zoomed in. The highlight has at most
400,000 wires and 100,000 fly lines; the inspector says how many nets are left out.
Commands get the ids from `ViewApi::selected()`.

### Power and obstructions

Two switches, both off at first, show metal that is not a signal wire, on the
routing layers that are on and in their colors. Signal wires are solid; these
have a fill pattern at any zoom, shown next to the switch:

* **PG** (`layer PG on`): rails, straps and via metal of DEF `SPECIALNETS`, in
  wide diagonal stripes.
* **Obstructions** (`layer obstructions on`): the LEF `OBS` shapes of macros and
  cells at their real size, in thin crossed lines. Those of standard cells show
  once you zoom in as far as for pins. Power pins inside cells are not drawn,
  and neither are designs without `OBS` (Bookshelf), DEF routing blockages, or
  the spacing that the router keeps around the shapes.

A click on one says what it is, its layer and its size, and for an obstruction
the cell it belongs to. The top layer wins; turn **pick** off to click through.

### Heatmaps

*Cell density (live)* and *Pin density (live)* are computed from each
snapshot, so they follow a running engine. The QoR maps of step 5
(density.util, congestion per layer and direction, overflow, RUDY, vias)
appear after **QoR** or a flow; the panel warns when the design has changed
since that report.

### Console and scripting

One command registry serves the console, `-c`/`--script`, `hermes shell`,
Python (`hermes.Console`) and the AI assistant's tools. `help` lists commands: the steps
(`place global_place legalize global_route timing qor flow`), `open synth
cancel wait settle report results save write source select selection find clear zoom
zoomfrac click select_box ndr layer layers layer_info via_types generate_vias heatmap heatmaps move delete undo info threads screenshot panel
frames sleep bench_frames bench_report echo quit`. One `ScriptRunner`
(`gui/scene/commands.hpp`) runs startup commands, command files, queued
console input and the headless modes the same way: a step waits for the
running job first. There is no embedded Python interpreter yet; the
Python API (`import hermes`) remains the scripting route for engines.

### Rendering backends

`gui/app/renderer.hpp` is the backend interface (instanced rectangles,
segments, markers, colormapped images). OpenGL 3.3 core is the only
implementation (deprecated on macOS but supported, 4.1 core). A Metal backend
implements the same interface; Dear ImGui already has a Metal backend.

### Measured (1M cells, 4-core Linux cloud box, software OpenGL)

The cloud box has no GPU (Mesa llvmpipe renders on the same 4 CPU cores
the engine uses), so GPU-side numbers here are worst cases. Run
`hermes_gui --bench` on a real GPU for the true frame times.

| | |
|---|---|
| First frame (window + UI, before loading) | 65-73 ms |
| 1M-cell .hdb to full-chip view | 0.61 s (load + snapshot 0.47 s, scene 44 ms) |
| Scene build, 1M cells (`hermes_gui_bench`) | 27 ms at 4 threads, 70 ms at 1 |
| Detail (pins + wires) for 1% / 5% / 20% of the die | 18 / 34 / 106 ms, background |
| Pick (click) with wires selectable | 0.3 ms |
| Live update after a placer publish (all cells moved) | 31 ms (publish 3.5 + scene 27), background |
| Full-chip view, 1M cells: frame CPU p50 / p95 wall | 0.43 ms / 7 ms |
| Close-up with wires and pins: frame CPU p50 | 7.7 ms (llvmpipe) |
| During 1M-cell placement (3 threads busy): frame wall p95 | 18 ms |

## AI assistant (optional)

An engineer can ask an AI model about the open design, have it run analyses
and reports, and (only if allowed) have it run commands. It is **off by
default**, **model-agnostic**, and **read-only by default**. There are two
ways in, and both use the same hermes tool layer (`assist/tools.hpp`), which
acts through the same session and console commands as the GUI, so a model
can do nothing an engineer at the console could not:

1. **MCP server** (`hermes mcp`). Any MCP client drives hermes: Claude Code,
   Claude desktop, or any other agent or model that speaks the Model Context
   Protocol. The model, its account and its permission prompts live in the
   client.
2. **Built-in chat** in `hermes_gui` (Assistant panel, key A) and in
   `hermes shell` (`ai <question>` or `? <question>`). hermes calls the model
   itself through a provider interface: Anthropic (Claude), any
   OpenAI-compatible endpoint (OpenAI, gateways like OpenRouter/vLLM, and local
   models on Ollama, llama.cpp `llama-server`, LM Studio), or a mock provider
   (offline demo and tests). Adding a provider is one class
   (`assist/provider.hpp`).

### Tools

| Read (always available) | Change (hidden unless edits are allowed) |
|---|---|
| `design_summary` counts, die, layers, job, last flow, QoR headline | `load_design` path + reader options (waits) |
| `job_status`, `wait_for_job` | `run_flow` place (+route) with flow options, optional wait |
| `compute_qor` (background job, does not change the design), `qor_report` | `cancel_job` |
| `congestion_report` per-layer demand/capacity/overflow, hot spots in um, ACE/RC, RUDY | `move_cell`, `undo` |
| `timing_report` engine, slack, TNS and worst paths of the last timing step, longest nets | `save_design` (.hdb) |
| `query_cell`, `query_net`, `find_objects` (glob), `cells_in_region` | `run_command` lines that edit or write files |
| `read_log` (level / text filters), `run_history` (run DB, one run's details) | |
| `list_commands`, `run_command` (view/report commands), `get_selection`, `show_in_view` | |

Tool results are JSON or report text, in microns. Long waits (loads, flows,
QoR) run as session jobs; tools return as soon as they finish or time out,
and the engine never blocks on the model.

### MCP: Claude Code, Claude desktop, other clients

```bash
# Read-only (default): the model inspects and analyzes, cannot change anything.
claude mcp add hermes -- /path/to/build/hermes mcp /path/to/design_dir
# Allow changes (load, run_flow, move, save, ...). Claude Code asks you before each such call
# unless you pre-approve the tool; tools are annotated readOnlyHint / destructiveHint.
claude mcp add hermes-rw -- /path/to/build/hermes mcp /path/to/design_dir --allow-edits

./build/hermes ai mcp-config design_dir      # prints both snippets with this binary's absolute path
```

Claude desktop (`~/Library/Application Support/Claude/claude_desktop_config.json`
on macOS), or any MCP client that launches stdio servers:

```json
{ "mcpServers": { "hermes": { "command": "/path/to/build/hermes",
                              "args": ["mcp", "/path/to/design_dir"] } } }
```

The server speaks MCP over stdio (protocol 2025-06-18; also accepts
2025-03-26 and 2024-11-05). stdout carries protocol messages only; hermes logs
go to stderr. It reads the option file like the rest of hermes (`--config`,
`--set`, `--threads`; clients start it in their own directory, so name the file
with `--config`). Without a design argument, the model can load one with
`load_design` (needs `--allow-edits`). What the client's model sees is
whatever the tools return; nothing else leaves the machine.

### Built-in chat

```bash
./build/hermes ai init        # writes ~/.hermes/assistant.conf (commented template, enabled = false)
# edit it: enabled = true, provider/model; then put the key in the environment:
export ANTHROPIC_API_KEY=...  # or OPENAI_API_KEY, or HERMES_AI_API_KEY; never stored in the config
./build/hermes ai status      # provider, model, policy, ready or why not
./build/hermes ai privacy     # exactly what each message sends, and where
./build/hermes_gui design_dir # Assistant button / key A
./build/hermes shell design_dir
hermes> ? which layers overflow and where are the hot spots
```

`~/.hermes/assistant.conf` (or `$HERMES_AI_CONFIG`), `key = value`:

| Key | Default | |
|---|---|---|
| `enabled` | `false` | Nothing is contacted unless true (and a key or a local endpoint is set) |
| `provider` | `anthropic` | `anthropic`, `openai` (any OpenAI-compatible endpoint), `ollama`, `llamacpp`, `mock` |
| `model` | `claude-opus-5-5` / `gpt-5` | Any model the endpoint serves (e.g. `qwen3:32b` on Ollama) |
| `base_url` | provider's public API | `ollama` → `http://localhost:11434/v1`, `llamacpp` → `http://localhost:8080/v1` |
| `api_key_env`, `api_key_file` | `ANTHROPIC_API_KEY` / `OPENAI_API_KEY` | Where the key comes from; `HERMES_AI_API_KEY` wins. Local endpoints need none |
| `edits` | `read-only` | `read-only`: change tools are not offered and are refused. `ask`: every change shows Allow / Deny (GUI) or y/N (shell). `allow`: no confirmation |
| `send_design_summary`, `send_qor`, `send_selection` | `true` | Context attached to each message |
| `send_log_lines` | `0` | Recent log lines attached to each message |
| `effort`, `fallbacks` | model default, `auto` | Anthropic: `output_config.effort`; server-side refusal fallbacks on the models that support them |
| `max_tool_calls`, `max_tokens`, `timeout_s` | 25, 8192, 180 | Per question / answer / request |

Environment overrides: `HERMES_AI_ENABLED`, `HERMES_AI_PROVIDER`,
`HERMES_AI_MODEL`, `HERMES_AI_BASE_URL`, `HERMES_AI_EDITS`,
`HERMES_AI_EFFORT`. In a session: `ai on|off`, `ai set <key> <value>`,
`ai status`, `ai privacy`, `ai tools`, `ai stop`, `ai reset`, `ai yes|no`.
Quick look without any model: `ai set provider mock` then `ai on` (the mock
picks one read tool by keyword and shows its output).

**What is sent.** Nothing, until the assistant is enabled and you send a
message. Then each request carries your text and the conversation so far, the
tool list (names and descriptions, no design data), the context you allowed
(design name, input path, counts, die size, layer names, job state, last flow
and QoR headline numbers; the selected object's name; log lines if enabled),
and the output of the tools the model calls (reports and the names and
coordinates of the cells and nets it asks about). Never the whole design and
never files. `ai privacy` (and the panel's "What is sent") prints this for the
current settings. With a local endpoint (Ollama, llama.cpp) nothing leaves the
machine.

**Non-blocking.** The model request runs on the assistant's thread. Its tool
calls are handed to the GUI thread and run there once per frame (the Design
has one owner), so the GUI keeps drawing while the model thinks or a flow runs.
Stop interrupts the request at once; a hermes job the model started keeps
running until you cancel it. Measured in the tests: with a 300 ms model reply
the owner loop kept turning (59 frames) and the longest `pump()` took ~1 µs.

**Anthropic notes.** Messages API with `anthropic-version: 2026-10-21`,
automatic prompt caching (`cache_control`), assistant turns replayed unchanged
(thinking blocks included), `stop_reason: refusal` shown as a decline, and
`fallbacks: "default"` (beta `server-side-fallback-2026-07-01`) on
`claude-opus-5-5`, `claude-opus-5`, `claude-sonnet-5-5`, `claude-fable-5-1/5-2`
(`fallbacks = off` turns it off).

### Python

```python
c = hermes.Console("design_dir")              # headless session; edits="read-only" to forbid changes
print(c.run("qor"))                           # any console command; waits for the job it starts
print(c.call_tool("congestion_report", hot_spots=5))
c.mcp('{"jsonrpc":"2.0","id":1,"method":"tools/list"}')   # embed the MCP server in a Python host
```

## Logging

Every message goes to a **channel**: a dot-separated name such as `place.gp`,
`route.global` or `io.def`. A channel without its own level follows its
parent, so `route=debug` turns on `route.tree` too unless `route.tree` has its
own level. The root (`*`) defaults to `info`.
Levels: `off error warn info verbose debug trace`.

```cpp
#include "hermes/log/log.hpp"
namespace { HERMES_LOG_CHANNEL(log_tree, "route.tree"); }

HLOG_DEBUG(log_tree, "net {} -> {} segments", net, segs.size());   // std::format syntax
HLOG_WARN_ID(log_tree, "GRT-0001", "net {} is unroutable", net);    // id: can be switched off/capped
if (HLOG_ENABLED(log_tree, Debug)) { /* work done only for the log */ }
```

* **Off costs nothing measurable.** A disabled call is one load, one compare and
  one predicted branch; arguments are not evaluated. `trace` is compiled out of
  Release builds (set `-DHERMES_LOG_MAX_LEVEL=0..6` to change that). Run
  `./build/hermes_log_bench` to measure. One caveat: any call in a loop the compiler
  would otherwise vectorize stops vectorization, so keep logs out of the
  innermost vectorizable loops (or branch on `HLOG_ENABLED` outside the loop).
* **Thread-safe.** No locks on the disabled path. Enabled messages are formatted
  per thread and written as whole lines, so lines never interleave. Levels and
  caps can change at runtime while other threads log.
* **Message ids** (`DEF-0003`, `PLC-0001`, ...) can be switched off or limited to N
  prints; the last allowed print says that further ones are suppressed.
* **Sinks:** console (stdout), text file, JSON lines (one object per message, for
  run tracking), memory, callback. Add your own by subclassing `log::Sink`.

Control it from the CLI, the environment, C++ or Python:

```bash
./build/hermes design --no-gui -c flow --set log.user.levels="warn,place.gp=verbose,route=debug"
HERMES_LOG="info,io.def=off,msg:*=20" ./build/hermes design --no-gui -c flow   # msg:*=N caps every id
./build/hermes log-channels                                  # list channels
```

In the option file: `log.user.levels`, `log.user.messages = ["DEF-0002=5"]`,
`log.user.file`, `log.user.json_file`, `log.user.timestamps`, `log.user.quiet`.
Both files are updated after every message, so `tail -F` works during a run.
Every run writes its own files, so nothing is overwritten: `log.user.file =
"log/a.log"` writes `log/a.2026-12-25_23-24-05_p4182.log` (start time and process
id), and `log/a.log` is a link to the newest one. hermes never deletes old logs.
`set log.user.levels ...` changes the levels while hermes runs.

```python
import hermes.log as hl
hl.configure("warn,place.gp=debug")
hl.set_message_cap("DEF-0002", 5)
with hl.capture(console=False) as recs:   # list of Record(level, channel, id, text, ...)
    hermes.run_flow(d)
hl.to_python_logging()                    # forward to Python's logging module
```

## Status

What exists today: a compiling, tested skeleton with the full flow running from
start to finish. The real algorithms go into these stubs (marked `TODO(hermes)`):

| Area | Current placeholder | Planned |
|---|---|---|
| Global placement | Jacobi centroid pull | Nesterov analytic (WA wirelength + electrostatic density) |
| Initial placement | Die center | Quadratic / B2B |
| Timing | Liberty + SDC static timing, setup and hold, incremental; ideal clocks | Propagated clocks, clock gating checks, timing optimization steps |
| Congestion estimate | RUDY + macro blockage | Pattern-route / probabilistic |
| Macro legalization | Clamp + fix | Overlap removal, grid snapping, orientation |
| Cell legalization | Nearest legal location with padding and cell edge spacing | TOP/BOTTOM cell edge rules |
| Detailed placement | Swaps, moves into free space, reordering, shifts | Independent-set matching |
| Global routing | Star + L-shape | RSMT + maze, rip-up-and-reroute, layer assignment |
| Detailed routing | – | Track assignment, pin access, DRC repair |
| I/O | LEF/DEF (incl. routing layers), Bookshelf, Liberty, SDC, native .hdb (directory input, manifest) | Verilog reader |
| Layer assignment (QoR) | Greedy by run length, congestion-unaware | From the 3-D global router |
| Run tracking / QoR | SQLite run DB, dashboard, push to a server; end-of-run report | – |
| GUI | Viewer, live jobs, layers, inspector, heatmaps, console (OpenGL) | Look and feel per Mehmet's spec, Metal backend, routed wires from the router, embedded Python |
| AI assistant | MCP server (read-only / --allow-edits), built-in chat (Anthropic, OpenAI-compatible, local, mock), confirmations | Streaming answers, MCP resources (QoR maps as images), heatmap snapshots for vision models |
