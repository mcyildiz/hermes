## Quick start {#start k="begin first run launch open tutorial"}

Hermes loads a design and then waits: nothing runs until you give a command. The same commands work in the GUI console, in the terminal, in a command file and in batch.

```
cd ~/Tools/hermes
./build/hermes data/lefdef/asap7/ibex
```

The GUI opens with the design loaded. Press `` ` `` for the console (or type in the terminal you started from) and run the steps:

```
place
global_route
qor
report
```

To see wires, turn on routing layers in the Layers panel (**All layers**) or with `layer metals on`. Layers are hidden at first.

The same thing in batch, without a window:

```
./build/hermes data/lefdef/asap7/ibex --no-gui -c "place; global_route; qor; report ibex.qor.txt; save ibex.hdb"
```

`help` lists every command and `help place` explains one. The buttons in the top bar (Open, Place, Route, Timing, Flow, QoR, Cancel) run the same commands.

### Command line {#cli k="arguments flags switches terminal shell no-gui headless ssh"}

| Argument | What it does |
|---|---|
| `<input>` | A design directory, a `hermes.inputs` file, or a `.def`, `.aux`, `.hdb` or `.gr` file |
| `-c "A; B"` | Run these commands after loading. Repeatable |
| `-s FILE` | Run a command file, one command per line, `#` for comments. Repeatable |
| `--no-gui` | No window. With commands: run them and exit. Without: an interactive console |
| `--exit` | With a window: quit when the commands are done |
| `--config FILE` | Option file. Without it, `hermes.cfg` in the current directory is used if there is one |
| `--set NAME=VALUE` | One option for this run. Repeatable |
| `--threads N` | Worker threads (default: all) |
| `-q` | Only warnings and errors on the console |

Other entry points: `hermes config FILE` (write an option file), `hermes detect DIR` (show which files would be read), `hermes load INPUT` (summary only), `hermes convert IN OUT...`, `hermes info X.hdb`, `hermes formats`, `hermes log-channels`.

## Recipes {#recipes k="how to examples tasks workflow"}

### Run ibex or swerv_wrapper with timing {#asap7 k="asap7 ibex swerv_wrapper sta liberty sdc graph M7 slack wns tns top layer"}

The `hermes.inputs` of both designs already names the Liberty, SDC, wire RC and extraction files. They are used only once you turn the timing engine on. Routing should stop at M7: the LEF also has M8, M9 and a layer `Pad`, which the ASAP7 flow does not use for signals.

Put this in a file, for example `asap7.cfg`:

```
sta.user.engine = "graph"
gr.user.top_routing_layer = "M7"
```

Then run:

```
./build/hermes data/lefdef/asap7/ibex --config asap7.cfg -c "place; global_route; timing; optimize; timing hold=1; results"
```

For the larger design use `data/lefdef/asap7/swerv_wrapper`. Without a file, give both options on the command line:

```
./build/hermes data/lefdef/asap7/ibex --set sta.user.engine=graph --set gr.user.top_routing_layer=M7
```

What to expect on ibex (900 ps clock): worst slack about -100 ps and 970 failing endpoints after routing, then 3 ps and none after `optimize`. That was measured with the version this guide describes; your numbers can differ a little.

### Route a placement that already exists {#route-only k="openroad def placed keep placement only route"}

Any placed design can be routed straight away. Load it and run `global_route`, with no `place` before it:

```
./build/hermes placed.def -c "global_route; qor"
```

A bare `.def` needs its LEFs. Put the LEF and DEF in one directory (with a `hermes.inputs` file if there are several DEFs), see [Loading a design](#loading).

### Place again from scratch {#from-scratch k="restart unplaced keep_placed initial fresh rerun place twice"}

By default `place` starts from the locations the cells have now, so a second `place` continues from the first. To ignore them:

```
place keep_placed=0
```

### Fix one part of the design {#local-fix k="region local small area hot spot congestion partial eco"}

```
region set 10,10,30,30
place
global_route
region clear
```

Coordinates are microns: x0,y0,x1,y1. In the GUI press R and drag a box instead of typing the first line. Steps stay inside the region until `region clear`.

### Move a cell and update everything {#eco k="eco incremental change move resize reroute legal"}

```
move place5772 20 20
incremental_place
global_route
timing
```

`incremental_place` finds legal places for all cells that are not legal now. `global_route` then reroutes only nets whose pins changed GCell.

### Delete the wires of some nets and route them again {#delete-wires k="delete remove wires routes rip up unroute nets"}

```
select net net57*
delete routes selected
global_route
```

`delete routes all` removes all wires, `delete routes region=10,10,20,20` those of every net with a wire touching the box. `undo` brings them back. See [Deleting](#delete).

### Find out where nets leave their layers {#adherence-recipe k="layer adherence layers kept report which command layer group"}

```
layer_adherence
layer_adherence net=net5772
layer_adherence net=selected
```

The first form reports each layer group and the 20 nets that lose the most delay. The others show every sink of the named nets. Only nets with a layer range count, so run `optimize` (or give nets layers yourself) and `global_route` first. See [Layer adherence](#adherence).

### Save, and continue later with timing {#resume k="checkpoint restore hdb reload save session liberty missing"}

`save ibex.hdb` keeps the whole design: placement, names, layer ranges, power shapes. It keeps detailed and fixed wires, but not those of the global router (see [Wires in files](#wire-files)). It does not name the Liberty and SDC files. So after opening only an `.hdb`, a timing step stops with "no Liberty files, set sta.user.liberty".

Put the `.hdb` in a directory with its own `hermes.inputs`, and open that directory:

```
hdb  ibex.hdb
lib  ../lib/asap7*.lib.gz
lib  ../lib/asap7*.lib
sdc  ibex.sdc
rc   ../lib/setRC.tcl
rcx  ../lib/rcx_patterns.rules
```

Paths are relative to the `hermes.inputs` file.

### Compare settings {#sweep k="sweep density experiment batch runs compare dashboard"}

Values given to a step count for that step only (with [a few exceptions](#options-how)), which makes sweeps short:

```
for d in 0.7 0.8 0.9; do
  ./build/hermes data/lefdef/asap7/ibex --config asap7.cfg --no-gui \
    --set track.user.run_name="density $d" \
    -c "place density=$d; global_route; timing; qor"
done
python3 tools/dashboard/hermes_dashboard.py
```

The last line starts the [run dashboard](#tracking) at `http://localhost:8765`, which compares the runs.

## Loading a design {#loading k="input read lef def bookshelf aux directory import open"}

Give Hermes a directory. If it has a `hermes.inputs` file, that decides what is read. Otherwise Hermes looks for LEF and DEF, Bookshelf, or a saved `.hdb`, and stops with a list when the choice is not clear, for example with two DEFs.

`hermes detect DIR` shows what would be read without loading it. In a running session use `open <path>`, or drop a directory on the window.

### The hermes.inputs file {#inputs-file k="manifest hermes.inputs roles lib sdc rc rcx"}

```
# role  path (relative to this file; * is allowed)
lef     tech.lef
lef     cells/*.lef
def     top.def
lib     ../lib/*.lib.gz
sdc     top.sdc
option  def.allow_unknown_macros=1
```

| Role | File |
|---|---|
| `lef`, `def` | LEF/DEF. List the technology LEF first |
| `aux`, or `nodes` `nets` `pl` `scl` `wts` `route` | Bookshelf |
| `hdb` | Saved Hermes design |
| `lib` | Liberty, `.lib` or `.lib.gz` |
| `sdc` | Clocks and constraints |
| `rc` | Wire RC per layer: `set_layer_rc` and `set_wire_rc` lines, as in OpenROAD |
| `rcx` | OpenRCX extraction rules, for coupling that follows congestion |
| `option` | A reader option |

The timing files do not turn timing on. That is `sta.user.engine`.

### Saving and converting {#saving k="write export output def pl bookshelf hdb file formats"}

| Command | Writes |
|---|---|
| `save x.hdb` | The native format. Fast, small, keeps everything except the routes of the global router |
| `save x.def` | DEF with placement, nets, and their detailed and fixed wires. Power shapes, routing blockages and soft placement blockages are not written |
| `save x.pl`, `save x.aux` | Bookshelf placement, or the full set |
| `save_routes x.txt` | Global routes in the ISPD 2007/2008 contest format |
| `report x.txt`, `report x.json` | The last QoR report |

Outside a session: `hermes convert in.def out.hdb out.pl`. Bookshelf `.gz` files must be unzipped first.

An `.hdb` saved by an old version may lack newer data, such as pin shapes. Load the LEF/DEF again and save it anew.

### Wires in files {#wire-files k="def nets routed fixed cover wires vias read write save global_wires routed def signal"}

Hermes reads the wires and vias of `NETS` in a DEF, with their status: `FIXED` and `COVER` become `fixed`, `ROUTED` becomes `detailed`. `save x.def` and `save x.hdb` write both kinds, and reading the file again gives the same wires. Wires of the global router are left out, since `global_route` makes them again. To keep them, too:

```
save x.hdb hdb.global_wires=true
save x.def def.global_wires=true
```

In a DEF they are `ROUTED`, so they come back as `detailed`. An `.hdb` keeps them `global`.

What later steps do with wires that were read:

- `global_route` leaves a net alone when its detailed wires connect all its pins, and routes other nets around them. It replaces the detailed wires of nets with open pins, or of all nets with `gr.user.keep_detailed = false`, and says how many (FLOW-0002).
- `place` drops detailed wires and says so (FLOW-0001). Fixed wires stay.

Diagonal wires, `VIRTUAL` connections, `STYLE` and `MASK` numbers are not kept; a warning counts them. `io.user.def.wires = false` and `io.user.hdb.wires = false` skip all wires, which saves time and memory if you only want the placement.

## Placement {#placement k="place global placement legalization density padding macros"}

`place` runs global placement with routability feedback (and timing feedback if an engine is on), legalizes macros and cells, shortens wires with detailed placement, and takes cells out of pockets that cannot be routed.

| Command | Use it to |
|---|---|
| `place` | Do all of the above. `route=1` also routes the result |
| `global_place` | Only spread the cells, without legalization |
| `legalize` | Legalize the current placement, then shorten wires |
| `incremental_place` | Repair a placement after a small change |
| `fix_dense_spots` | Move cells out of places that more nets must leave than there are tracks. Part of `place` |

### Density and whitespace {#density k="utilization target density whitespace padding density_regions spread"}

| Setting for `place` | Option | Default | Effect |
|---|---|---|---|
| `density=` | `pl.user.density` | 0.85 | How full any part of the die may get. If the cells need more, Hermes warns and uses what they need plus 2 points |
| `density_regions=x0,y0,x1,y1,limit` | `pl.user.density_regions` | none | A lower limit for part of the die. Repeat the five numbers for more parts |
| `padding=` | `pl.user.padding_sites` | 1 | Free sites between standard cells |
| `screen=` | `pl.user.screen` | on | Lower density where few tracks lead out, mostly between macros |
| `pin_density=` | `pl.user.pin_density` | on | Spread cells where more nets must leave than there are tracks |

Hard placement blockages of the DEF are always kept free. Soft ones are kept free by global placement when the cells fit beside them. Partial placement blockages are not used; a warning lists them.

### Turning parts off {#place-switches k="disable plug and play detailed placement congestion timing switches"}

| To leave out | For one step | Always |
|---|---|---|
| Detailed placement | `place dp=0`, `legalize wirelength=0` | `pl.user.detailed_placement = false` |
| Its view of congestion | `dp_congestion=0` | `pl.user.detailed_congestion = false` |
| Its view of slack | `dp_timing=0` | `pl.user.detailed_timing = false` |
| The dense spot repair | `spots=0` | `pl.user.fix_dense_spots = false` |
| Legalization | `legalize=0` | `pl.user.legalize = false` |
| Routability feedback | `routability=0` | `pl.user.routability_interval = 0` |
| Timing feedback | `timing=0` | `pl.user.timing_interval = 0` |

### Incremental placement {#incremental-place k="incremental legal nearby changed cells overlap"}

`incremental_place` places every standard cell that is not legal now: moved, resized, new, or under a macro. Name cells to have them placed again too: `incremental_place cells=u1,u2` or `cells=selected`. Only cells nearby move. With a region, nothing outside it moves. Routes are kept, and the next `global_route` is incremental.

It goes by wirelength only and does not look at congestion or slack.

## Global routing {#routing k="route router global_route overflow congestion wires vias"}

`global_route` routes the current placement: spanning trees, L and Z patterns, rip-up and reroute, layer assignment, then connection of the pins on tracks. If routes exist it is incremental and reroutes only nets that changed. `global_route mode=full` starts over.

```
[INFO cmd] global route (20795 nets, 0 RRR iterations): WL 74090.3 um, overflow 0 on 0 edges, max util 0.56, 131646 vias, 0.088 s
```

*Overflow* is the number of tracks used beyond what is there, summed over GCell edges. *Max util* is the fullest edge; above 1.00 it overflows.

### Layers and GCells {#route-layers k="top bottom routing layer M7 M2 gcell size tracks rows"}

| Option | Default | What it does |
|---|---|---|
| `gr.user.bottom_routing_layer` | auto | Lowest layer for wires, by name (`M2`) or number. auto is the second wiring layer |
| `gr.user.top_routing_layer` | auto | Highest layer. auto is the highest one the LEF/DEF does not reserve |
| `gr.user.gcell_rows` | 6 | GCell side in row heights |
| `gr.user.gcell_tracks` | off | GCell side in tracks of a layer instead, such as `15:M2` |
| `gr.user.direct_pin_connection_length` | 1x | Pins closer than this are joined directly on their own low layer |
| `gr.user.local_net_tracks` | off | Nets inside one GCell use up tracks |

These can also be given to the command without the prefix, for example `global_route top_routing_layer=M7`. They then stay set.

### One routing step at a time {#route-steps k="steiner pattern ripup reroute layer_assign steps debug L Z shapes"}

```
global_route pattern
global_route ripup_reroute
global_route layer_assign
```

`pattern` makes new L and Z routes, `ripup_reroute` resolves overflow (repeat it for more), and `layer_assign` puts the wires on layers. The GUI can draw them only after that. `global_route steiner` before `pattern` uses Steiner trees; the normal flow uses spanning trees.

### What takes tracks {#capacity k="capacity power ground pg rails obstructions obs blockage stacked vias macros supply"}

Capacity is counted track by track from the design's shapes: power and ground metal, LEF obstructions and DEF routing blockages, each with its spacing. Stacked vias take tracks on the layers they pass.

| Option | Default | |
|---|---|---|
| `db.model.user.pg_mar_factor` | 2 | A gap between power shapes counts only if longer than 2 x end-of-line spacing + this x the shortest legal wire |
| `db.model.user.pg_reserve` | none | Percent of tracks to keep free where the input has no power shapes, such as Bookshelf |
| `db.model.user.stacked_via_tracks` | on | Count vias on the layers they pass |
| `db.model.user.routing_blockages` | on | Honor routing blockages over part of the die |
| `db.model.user.macro_blocked_layers` | 4 | Layers closed over macros that have no obstruction shapes |

### When there is overflow {#overflow k="congested overflow unroutable fix reduce hot spots PLC-0008 GRT-0014 dense spots"}

1. Run `qor`, then `heatmap overflow` with the layers on, to see where it is.
2. Look for warnings PLC-0008 and GRT-0014. They count overflow that no routing can remove, because more nets must leave a spot than it has tracks. Only moving cells helps: try `fix_dense_spots`, a lower `density=`, or `density_regions=`.
3. For the rest, `global_route ripup_reroute` continues from the current routes.
4. Check that the top layer is right.

### Timing in the router {#route-timing k="critical nets pin timing balance layer group priority timing driven routing"}

With a timing engine on, critical sinks are connected first and close to the driver (`gr.user.pin_timing`, on). `gr.user.timing_balance` (0.7) says how much wire and overflow that may cost, from 0 to 1. `gr.user.timing` (off) also routes the worst nets first; it can add overflow. Nets with a layer range get the tracks of their layers before other nets (`gr.user.layer_group_priority = together`).

Detailed routing does not exist yet.

### Via types {#vias k="via cut class enclosure viarule generate via types design rules"}

Via types come from the LEF and DEF. When a design is loaded, Hermes adds more from the design rules: for each cut layer the allowed cuts, alone and in pairs, with the metal along either direction. The global router's vias use the ordinary type of each cut layer: one cut, metal along both layers, the LEF's `DEFAULT` type first. Where that type's metal would stick out of a pin and another one-cut type fits inside, the via gets that one. The detailed router will choose among all types.

```
via_types                  # all types: cuts, enclosures, source
generate_vias              # what was made per cut layer, and which rule rejected what
generate_vias Via3         # every shape tried on one cut layer, with its reason
generate_vias class=Vx     # one cut class
```

The report also names vias of the input that break a rule.

| Option | Default | |
|---|---|---|
| `via.user.generate_at_load` | on | Make via types when a design is loaded |
| `via.user.max_cuts` | 2 | Most cuts of a generated via |

## Timing {#timing k="sta slack wns tns setup hold liberty sdc clock engine"}

Timing is off until you choose an engine:

| `sta.user.engine` | |
|---|---|
| `none` | No timing (default) |
| `wire` | Placeholder: delay is wire length, against one clock period (`sta.user.clock_period_ps`). Needs no files |
| `graph` | Static timing with Liberty and SDC |

```
set sta.user.engine graph
timing
timing hold=1 paths=5
```

`timing` prints worst slack, total negative slack, failing endpoints and the worst paths. It uses the global routes when they are up to date, else estimated wires. `hold=1` adds hold checks. Turn the engine on before `place` so that placement can use it.

### Timing files {#timing-files k="liberty sdc setRC rcx_patterns extraction coupling capacitance"}

Name them in [hermes.inputs](#inputs-file) or as options. The option file wins.

| Option | hermes.inputs | |
|---|---|---|
| `sta.user.liberty` | `lib` | Liberty files |
| `sta.user.sdc` | `sdc` | Constraints. The clock period comes from here |
| `sta.user.wire_rc` | `rc` | RC per layer. Without it the LEF values count |
| `sta.user.extraction_rules` | `rcx` | Capacitance by distance between wires. With it, coupling follows how full the tracks are |

### What the timing engine covers {#timing-limits k="propagated clock gating latch openroad accuracy ideal"}

It reads NLDM tables and handles generated clocks, latency, uncertainty, input and output delays, false and multicycle paths, and case analysis. Before routing, worst setup slack was within 2 ps of OpenROAD on ibex and swerv_wrapper.

Missing: propagated clocks (all clocks are ideal), clock gating checks, latch time borrowing, `-through`, and signal integrity. SDC commands that have no effect are listed in a warning.

## Timing optimization {#optimize k="optimize sizing buffering gate size buffer layer assignment repair_timing fix timing area hold fix_hold release_hold delay"}

`optimize` changes a placed design until it meets timing or nothing helps. It needs `sta.user.engine = graph`. Run it after `place`, and best after `global_route`, so that it works on real wires.

| Step | What it does | Takes it back |
|---|---|---|
| `size_up` | Stronger gates | `size_down` |
| `buffer` | Buffers in slow nets | `remove_buffers`, also those of the input netlist |
| `assign_layers` | A range of fast layers for a net, if there is room | `release_layers` |
| `fix_hold` | Delay cells where signals come too early; setup keeps its target slack | `release_hold` |
| `place`, `route` | Legal places for changed cells, new routes for changed nets | |
| `timing` | A line in the log | |

Without arguments the full list of steps in `opt.user.steps` runs. Choose your own, in any order:

```
optimize steps=size_down,size_up,buffer,place,route
optimize route=batch place=batch
optimize hold=1 steps=fix_hold,place,route
```

`place=` and `route=` can be `never` (only where `steps` says so), `step` or `batch`.

| Option | Default | |
|---|---|---|
| `opt.user.target_slack` | 3 | Slack to reach, ps |
| `opt.user.hold_slack` | 3 | Hold slack to reach with `fix_hold`, ps |
| `opt.user.max_growth` | 0.1 | Most that cell area may grow |
| `opt.user.dont_use` | none | Library cells not to pick, `*` allowed |
| `opt.user.layer_group` | fastest pair | Lowest and highest layer for `assign_layers` |
| `opt.user.layer_room` | 0.8 | How full `assign_layers` may make those layers |
| `flow.user.optimize` | false | Run it inside `flow`, after placement |

**Hold.** `fix_hold` is part of the default steps, but works only with hold checks on: `hold=1`, or `sta.user.hold = true`. With them on, steps that save area also leave hold alone. Clocks are ideal, so the skew between registers is not in the hold slack. Use `set_clock_uncertainty -hold` in the SDC to stand for it.

Combined sizing and buffering is not there yet. A `place` or `optimize` step ends the undo history, so save first if you may want to go back.

### Layer adherence {#adherence k="layer_adherence layers kept min_layer max_layer layer group adherence from driver 1st loss"}

`layer_adherence` shows how well the routes keep nets on the layers they were given. Layers from you and layers from Hermes are listed apart.

| Column | Meaning |
|---|---|
| kept | Share of the net's wire that is on its layers |
| from driver | Share the signal reaches before the first loss |
| 1st loss | How far from the driver that is. A loss near the driver costs more |
| delay lost | Delay compared with the same route all on its layers, in ps. The best single number |
| access um | Wire close to a pin. It cannot be avoided and is not a loss |

`nets=N` changes how many nets are listed, `net=NAME` shows every sink of a net. Without a timing engine you get lengths, not ps. You can give nets layers in Python: `design.set_net_layers(net, min_layer, max_layer)`. Hermes never changes those.

## Regions {#regions k="region box area part of die local window partial"}

A region limits `place`, `global_place`, `legalize`, `incremental_place`, `fix_dense_spots` and `global_route` to a box.

| | |
|---|---|
| `region set x0,y0,x1,y1` | Set it, in microns. In the GUI: R, then drag |
| `region` | Show it |
| `region clear` | Back to the whole design |
| `place region=x0,y0,x1,y1` | For this step only |
| `place region=all` | This step on the whole design, though a region is set |

Only cells wholly inside the box move.

## Selecting, editing and undo {#editing k="edit select move undo modify"}

### Selecting several objects {#select k="select multiple multi-select shift click wildcard box selection cells nets"}

| | Mouse | Command |
|---|---|---|
| One object | Click | `select cell u1`, `select net clk` |
| Add or remove one | Shift + click | `select add cell u2`, `select remove cell u2` |
| A box | Option (Alt) + drag, with Shift to add | `select region=x0,y0,x1,y1` |
| By pattern | | `select net clk*`, `select cell u?_reg*` |
| Nets inside a box | | `select net region=x0,y0,x1,y1` |
| What is selected | Inspector (I) | `selection` |
| Nothing | Esc | `clear` |

A box takes what is shown and can be picked. Turn a layer's **pick** box off to leave it out.

Several commands take the selection: `incremental_place cells=selected`, `layer_adherence net=selected`, `delete routes selected`.

A selected net without wires shows dashed fly lines from its driver to each other pin.

### Deleting {#delete k="delete remove routes wires instances cells nets Delete key"}

| Command | Deletes | Keeps |
|---|---|---|
| `delete routes ...` | Wires and vias that are not fixed; with `fixed=yes` also fixed ones | Nets, cells, power and ground |
| `delete insts ...` | Cells and macros that are not fixed; with `fixed=yes` also the fixed ones | Their nets, without these pins |
| `delete nets ...` | Nets with their wires; with `fixed=yes` also those with fixed wires | Cells |

Say which ones with names, `selected`, `region=x0,y0,x1,y1` or `all`. Without that it is an error. In a region: `routes` takes the whole route of every net with a wire that touches the box, `insts` cells wholly inside, `nets` those with all pins inside.

In the GUI, Delete (or Cmd + Backspace) deletes the selected cells that are not fixed, and the wires of the selected nets but not the nets.

### Wire status {#wire-status k="fixed wires fix freeze lock keep routes detailed global wire_status"}

```
wire_status fixed clk
wire_status fixed selected
wire_status fixed clicked
wire_status fixed region=10,10,20,20
wire_status global clk
wire_status
```

Every wire and via has its own status: `global` (from the global router), `detailed` (from a routed DEF, or set by you) or `fixed`. The first two commands fix all wires of nets, the third only the wire you clicked, the fourth the wires that touch the area and the vias inside. The fifth frees wires, and the last counts the wires of each status. The net inspector shows the counts, and the status of the clicked wire with a button (**Fix this wire**) to fix or free it.

Fixed wires stay through `place`, a full `global_route` and `delete` (without `fixed=yes`), and other nets see their tracks as used. The router makes the rest of the net and joins it to them. If cells move, fixed wires stay where they are, and `global_route` joins the pins to them with new wires. `optimize` puts no buffers in nets with fixed wires and does not change their layers.

`undo` does not take back a status. `.def` and `.hdb` files keep detailed and fixed wires, see [Wires in files](#wire-files).

### Moving and undo {#undo k="undo revert move cell drag ctrl-z history"}

Cmd (Ctrl) + drag moves the selected cell, as does `move <cell> x y` (lower-left corner, microns). `undo` or Cmd (Ctrl) + Z takes back moves and deletes, one at a time. Steps that place cells, and `optimize`, end the history. For an Undo button in the toolbar: `set gui.user.undo_button true`, or the same option in `hermes.cfg` to keep it.

After deleting or moving, `global_route` reroutes only what changed. Deleting a macro makes the next one a full route.

## GUI {#gui k="window viewer graphics panel interface"}

The window stays usable while a step runs. You can zoom, select and change layers; edits wait until the step is done. **Cancel** stops the step at its next safe point. Steps you type while one runs are queued.

### Keys and mouse {#keys k="keyboard shortcuts mouse trackpad zoom pan hotkeys fit bindings"}

| Key or mouse | Action |
|---|---|
| `` ` `` | Console |
| L, I, A | Layers, inspector, assistant panel |
| W | Wires on or off |
| R, then drag | Set the region |
| F, Home, Cmd + 0 | Fit the whole design |
| Z, double-click | Zoom to the selection |
| B, Backspace | Previous view |
| `=` and `-`, PageUp and PageDown | Zoom in and out |
| Wheel, pinch, Cmd + two-finger scroll | Zoom at the cursor |
| Right-drag, Shift + drag | Zoom to a box |
| Drag, two-finger scroll, arrows | Pan. Shift + arrows pans further |
| Click, Shift + click | Select, add or remove |
| Option (Alt) + drag | Select a box |
| Cmd (Ctrl) + drag | Move the selected cell |
| Cmd (Ctrl) + Z | Undo |
| Delete, Cmd + Backspace | Delete selected cells and wires of selected nets |
| Esc | Close the console, then clear the selection |

Keys go to the panel under the mouse. If one does nothing, move the mouse over the canvas.

### Layers {#layers k="show hide layers wires tracks power obstructions ndr invisible missing wires"}

Routing layers, vias, rows and the GCell grid start hidden. Use **All layers** and **No layers**, or commands:

| Command | Shows |
|---|---|
| `layer metals on` | All routing layers |
| `layer M3 on` | One layer |
| `layer vias on` | Vias with their real cuts and enclosures, also while wires are off. Dots when zoomed out |
| `layer tracks on` | Tracks of the visible layers, once zoomed in |
| `layer PG on` | Power and ground metal, striped |
| `layer obstructions on` | LEF obstructions, crossed lines |
| `layer M3 noselect` | Still shown, but clicks pass through |
| `ndr on` | Only wires of nets with a non-default rule |
| `layers` | The list of layer names |

`layer_info` prints width, spacing, pitch, RC and tracks per layer. A `*` marks a value Hermes derived. `via_types` lists the via types with their cuts and enclosures.

Clicking a wire selects its whole net on all layers. Dashed white lines lead to pins the route does not reach, because their cells moved since.

### Heatmaps {#heatmaps k="heatmap density congestion overflow map color rudy pin density"}

Pick one in the Layers panel, or use `heatmap <name>` and `heatmap off`. `heatmaps` lists the names. Cell density and pin density are live and follow a running placement. `heatmap overflow` follows the visible layers after a global route: blue is free, yellow to red is over. The other maps come from the last `qor`.

`screenshot view.png` saves the view.

## QoR report {#qor k="quality report hpwl congestion ace density metrics results"}

`qor` computes the report, `report` prints it, and `report x.txt` or `report x.json` also writes it. `results` prints one line per step and is the quickest summary.

| Part | What it has |
|---|---|
| Placement density | Average and peak utilization, density overflow |
| Evenness | How much utilization varies between bins |
| Congestion | Capacity, demand and overflow per layer, the ten worst GCells |
| Wirelength | HPWL, routed length per layer, vias per cut layer |

If routes exist, congestion comes from them. If the design changed since, the report says so; run `global_route` and `qor` again.

## Options {#options-how k="hermes.cfg configuration settings config file set parameters defaults"}

Options live in `hermes.cfg`, read at startup from the directory you start in, or from `--config FILE`. Write a commented file with every option:

```
./build/hermes config hermes.cfg
```

```
pl.user.density = 0.8
sta.user.engine = "graph"

[gr.user]                  # names below start with gr.user.
max_iterations = 100
gcell_rows = 10
```

A name is area, level, option. Areas: `pl` placement, `gr` global router, `db.model` modeling, `sta` timing, `opt` optimization, `flow`, `qor`, `gui`, `log`, `track`, `io`, `run`. Levels: `user` for normal use, `debug` for looking into a problem, `private` for algorithm constants that may change.

In a session:

| Command | |
|---|---|
| `options`, `options changed`, `options gr` | List them, with the value and where it came from |
| `set pl.user.density 0.8` | Change one, from the next step on |
| `reset pl.user.density`, `reset all` | Back to the default |
| `read_options FILE`, `write_options FILE` | Load or save a file. An existing file is never overwritten |

From weakest to strongest: defaults, environment variables and `hermes.inputs`, the option file, `--set`, then `set` in the session. A value given to a step, such as `place density=0.7`, wins for that step only. Router, modeling and timing values given to a step stay set, and Hermes says so.

A misspelled option stops Hermes at startup and names the closest match. All options are in the [option reference](#option-list).

## Scripts and batch {#scripts k="script batch automation command file source exit code"}

A command file has one command per line:

```
# flow.cmd
place
global_route
timing
qor
report out.qor.txt
save out.hdb
```

```
./build/hermes design_dir --no-gui -s flow.cmd
```

Each step waits for the one before it. The first failing command stops the file and the exit code is 1. A name or pattern that matches nothing counts as a failure. `source flow.cmd` runs a file from the console.

`flow` does `place`, `global_route`, `timing` and `qor` in one job.

### Logs {#logs k="log file verbose debug quiet channels messages levels"}

```
log.user.file = "log/run.log"
log.user.levels = "warn,place=info,route=debug"
```

Each run writes its own file, named with the start time and process id, and `log/run.log` links to the newest. `tail -F` works while it runs. Levels are `off error warn info verbose debug trace`; `hermes log-channels` lists the channels. `flow.runtime=off` hides the runtime tables. `log.user.messages = ["DEF-0002=5"]` prints one message at most five times.

### Run history and dashboard {#tracking k="dashboard history runs database compare remote web"}

Batch runs are recorded in `~/.hermes/runs.db`: options, metrics, QoR, log and timings. GUI sessions are not. Watch and compare them in a browser:

```
python3 tools/dashboard/hermes_dashboard.py
```

It opens at `http://localhost:8765`. To view it from another device, start it with `--host 0.0.0.0 --token SECRET` and add `?token=SECRET` to the address. Name and tag runs with `track.user.run_name` and `track.user.tags`. `track.user.enabled = false` turns recording off.

## Python {#python k="python api bindings import numpy scripting"}

```
import hermes
c = hermes.Console("data/lefdef/asap7/ibex")   # same commands as the console
print(c.run("place"))
print(c.run("qor"))

from hermes import io
d, info = io.load_input("data/lefdef/asap7/ibex")
report = hermes.run_flow(d, hermes.FlowOptions())
print(report.placement.hpwl)
io.save_design(d, "run.hdb")
```

From the source tree set `PYTHONPATH=python`, or install it with `pip install .`.

## AI assistant in Hermes {#assistant k="ai chat mcp claude code assistant ollama model"}

Off by default and read-only by default. There are two ways to use it.

From Claude Code or Claude desktop, through MCP:

```
claude mcp add hermes -- ~/Tools/hermes/build/hermes mcp ~/Tools/hermes/data/lefdef/asap7/ibex
```

Add `--allow-edits` at the end to let it run steps and change the design.

Inside Hermes: `hermes ai init` writes `~/.hermes/assistant.conf`. Set `enabled = true` there and put the key in the environment (`ANTHROPIC_API_KEY`). Then press A in the GUI, or type `? your question` in `hermes shell DIR`. `hermes ai status` says what is missing, `hermes ai privacy` what is sent. Local models through Ollama or llama.cpp work too.

## Test designs and benchmarks {#benchmarks k="synthetic contest ispd adaptec2 generator large design memory"}

| To get | Run |
|---|---|
| A quick synthetic design | `synth 20000` in the console. `synth 20000 unplaced` for unplaced cells |
| A large LEF/DEF pair | `./build/hermes_gen_design 10M data/synthetic/big10m`. Add `--hdb` for the big ones, since it loads with less memory |
| ISPD contest runs | `tools/contest/contest.py list`, then `run ispd05/adaptec2 ispd08/adaptec1` |

The contest tool places with the contest's own rules. `--profile default` uses Hermes' normal settings, so wirelength is longer by design.

Loading takes about 570 bytes per instance from DEF and 325 from `.hdb`. 30M instances need about 10 GB from `.hdb`.

## Build and update {#build k="compile cmake install macos update git pull glfw"}

```
cd ~/Tools/hermes
git pull
cmake -S . -B build
cmake --build build -j
ctest --test-dir build --output-on-failure
```

Needs CMake 3.20 or newer and a C++20 compiler; on macOS also `brew install glfw`. `-DHERMES_BUILD_GUI=OFF` builds without the GUI. `git log -1` shows which version you have.

## Messages and problems {#problems k="error warning troubleshooting help fail message trouble"}

| You see | Why, and what to do |
|---|---|
| "no Liberty files, set sta.user.liberty" | The timing engine is on but no libraries are named. Common after opening a bare `.hdb`; see [Save, and continue later](#resume) |
| No wires in the GUI | Layers start hidden: `layer metals on`. Also check W, and that `global_route` ran |
| Hermes stops because the input is ambiguous | Add a [hermes.inputs](#inputs-file) file that names the files |
| A component has no LEF macro | Add the missing LEF, or set `io.user.def.allow_unknown_macros = true` |
| "no cell matches ..." in a command file | It stops the file. Check the name: patterns need a `*`, and names are case sensitive |
| Second `place` gives a different result | It starts from the current locations. Use `place keep_placed=0` |
| "no layers, or no routes that fit" from `layer_adherence` | The net has no layer range, or it is not routed |
| Loading ibex or swerv_wrapper fails on the `rcx` line of `hermes.inputs` | That Hermes build is older than 30 December 2026. Rebuild it |

### Message ids {#messages k="PLC GRT DEF STA OPT warning id code"}

| Id | Meaning |
|---|---|
| PLC-0001 | Some macros could not be placed without overlap |
| PLC-0002 | Some standard cells did not fit in any row |
| PLC-0004, PLC-0005 | Not all cell padding fits at this density |
| PLC-0006 | The cells need more than the target density |
| PLC-0008 | Areas that more nets must leave than there are tracks. Overflow stays whatever the routing |
| PLC-0009 | The cells do not fit beside the soft blockages, so those are ignored |
| GRT-0014 | The same as PLC-0008, found while routing |
| GRT-0031 | Pins on no track that the LEF forbids to reach with a short wire. They are connected anyway |
| DEF-0013, DEF-0014 | The LEF lacks end-of-line spacing or minimum area for a layer, so defaults are used |
| DEF-0017 | Blockages of a kind Hermes does not use |
| DEF-0022 to DEF-0025 | Wires of a DEF that were skipped or changed: unknown layer, via or rule, and forms Hermes does not keep |
| DEF-0026 | Vias left out of a DEF, for the design has no via type for their layers |
| FLOW-0001, FLOW-0002 | A step dropped or replaced detailed wires |
| FLOW-0003 | The file format has no wires |
| STA-0010 | SDC commands without effect |
| STA-0020 | Cells without timing in the Liberty files |
| STA-0022 | Combinational loops that were cut |

## What is missing {#limits k="limitations not implemented future missing coming roadmap"}

- Detailed routing. The `flow` step for it says it is skipped.
- Sizing with buffering in one step.
- Propagated clocks, clock gating checks and latch borrowing.
- A Verilog reader. Netlists come from DEF, Bookshelf or `.hdb`.
- Diagonal wires and mask colors of a routed DEF are not kept.
- Wide (NDR) wires do not take extra tracks in the global router.
- Power shapes are read from DEF but not written to it. `.hdb` keeps them.
