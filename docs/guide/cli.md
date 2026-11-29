# Command line

`gummiband` is the binary the plugin calls; everything the plugin can do, and more, is a flag
here. Build it with `cargo build --release`; it is then at `target/release/gummiband`. The
examples below assume it is on your `PATH`.

```text
gummiband [--threads N] [--plane-layers L1,L2] <command>

Commands (shortened):
  info       Print a summary of a board
  route      Route a board and write the result
  place      Place parts from the netlist
  angles45   Turn the unlocked tracks of a routed board into 45 degree tracks
  move-part  Move a part on a routed board and let the tracks around it follow
  lengths    Measure a routed board as KiCad's DRC does
  areas      What the copper fill of pours and planes reaches
  strip      Remove tracks, vias and outer copper zones (benchmark preparation)
```

`gummiband <command> --help` prints the options of a command.

## Input files

Every command takes a `.kicad_pcb` (KiCad 9 or 10). Two more files are read if they sit next to
it with the same base name:

- `.kicad_pro`: the net classes (track width, clearance, via size, priority) and the net to class
  assignment, plus the board design rules.
- `.kicad_dru`: custom design rules. Supported are clearances between tracks of two nets or net
  classes and minimum track widths with courtyard exemptions, see [concepts](concepts.md#rules).

Without the `.kicad_pro` every net is in the default class with KiCad's defaults.

## Global options

| Option | What it does |
| --- | --- |
| `--threads N` | Worker threads for the whole run. Default: `RAYON_NUM_THREADS` or all cores. |
| `--plane-layers In1.Cu,In2.Cu` | Treat these copper layers as planes: they are not routed and their zones stay. Layers of KiCad type *power* are planes anyway. Useful for boards whose inner layers are plain copper layers that happen to carry only a pour. |

## `gummiband info`

```bash
gummiband info board.kicad_pcb [--keep-all]
```

Prints what the router sees: outline size, copper layers with the plane flag, obstacle counts by
kind, pins, nets, connections, planes, the net classes with their nets, the board rules and the
number of net pairs with custom clearances. By default only locked tracks and vias are counted as
kept copper; `--keep-all` counts every track and via.

Run this first on a new board. If the layer list, the planes or the class widths are not what you
expect, fix the project before routing.

## `gummiband route`

```bash
gummiband route board.kicad_pcb -o routed.kicad_pcb [options]
```

Writes a copy of the board with the routed tracks, arcs and vias. Nothing but tracks and vias
changes in the file but the footprints that `--move-parts` shifts (on by default, see below).
The input stays as it is: an output that is the input file is refused. The `.kicad_pro` and
`.kicad_dru` of the input are copied next to the output where they are missing (a `copied` line
names them), so KiCad opens the result with its net classes and rules.

The options of `route` are those of the route pipeline in `gummiband-app`, and the MCP tool
`route` has every one of them under the same name (there in `snake_case`), with the same default
and meaning; a test fails when the two differ. Options that contradict each other are refused
before any work, with a message that says what to change, in the names of the pipeline
(`move_parts does not work with shove: switch shove off, or leave move_parts out` asks for
`--no-shove`). Nothing is adjusted silently. For example: `--until-stop` or `--open-end-seconds`
with `--pairs band`, `--scope reroute` without `--nets`, `--shove` or `--give` where no single
nets are laid on kept copper (`--scope reroute`, or `--scope finish` with `--nets`),
`--placements` with `--scope finish` or `reroute`, `--nets` or `--pairs band`,
`--clear-corridors` with `--scope finish` or `reroute`, `--pair-all` or `--breakouts` without
`--pairs band`, `--pairs off` with `--pair-pull 1`, `--runs 0`.

An option with a fixed list of words (`--scope`, `--preset`, `--pairs`, `--angles`) has its words and what each means
in `--help`, from the same table as the MCP schema. A spelling of an earlier version still works
and prints one line that says what to write now, for example `note: --pairs is now --pairs
band`; [Old spellings](#old-spellings) lists them.

### What is kept and what is replaced

| Option | Default | Effect |
| --- | --- | --- |
| `--scope SCOPE` | `fresh` | What of the copper on the board stays, and what is laid. One of four words, see the table below. The plugin routes with `keep_locked` by default, the MCP tool with what its board was loaded with. |
| `--nets A,B` | all | Lay only these nets (exact names, comma separated). With `--scope finish` and `reroute` the other nets stay as they are; `reroute` needs them. With `fresh` and `keep_locked` the other nets stay unrouted: their unlocked copper is gone from the output. |
| `--shove` | on with `--scope reroute` and with `--scope finish --nets`, else off | Single nets on kept copper: the unlocked tracks of other nets become part of the topology, so a new connection is threaded between them and they shift aside a little instead of being rerouted. What the new track does not touch stays exactly as it was. Vias that moved lose their teardrop settings, and in very tight spots a short is still possible, so run the DRC. Off by default next to `--move-parts`; the flag insists on it and is refused where no single nets are laid on kept copper. |
| `--no-shove` | off | Where `--shove` is on by default: the tracks of other nets stay where they are, a new connection only goes around them. Needed together with `--move-parts`: parts that move and tracks that shift do not go together, and asking for both is refused. |
| `--give R` | 8 with `--scope reroute` and with `--scope finish --nets`, else 0 | Single nets on kept copper: when a connection finds no way, unlocked tracks of other nets within R mm of its pins give way and are routed again, in growing steps (2, 4, 8 ... mm) up to R. Every step is a try of its own, and the try with the fewest open connections, then the fewest clearance violations is written; on a tie the earlier one, which moves less. So a net that gave way and found no way back costs nothing: that try loses. Locked copper and plane nets such as GND never move. `--give 0` keeps everything in place. With `--until-stop` the tries run without the open end, and the one kept runs again and goes on open ended (if it ends worse, after an early stop, the try stays). |

The four scopes, and what follows from each when nothing else is said:

| `--scope` | What stays | What is laid | `--move-parts` | `--shove`, `--give` | `--air` in an open ended run |
| --- | --- | --- | --- | --- | --- |
| `fresh` | nothing: every track and via goes, locked or not | the whole board | on | off, 0 | 0.03 |
| `keep_locked` | locked tracks and vias, as fixed copper; their ends count as connected | everything else, anew | on | off, 0 | 0.03 |
| `finish` | every track and via, locked or not | what is still open; with `--nets` the open connections of those nets | off | with `--nets`: on, 8; without: off, 0 | with `--nets`: 0; without: 0.03 |
| `reroute` (needs `--nets`) | everything but the unlocked copper of the named nets | the named nets, anew; their locked copper stays | off | on, 8 | 0 |

Which one for what:

- A board on which the copper that must stay is locked (a datasheet layout, a power lane), all
  else to be laid: `--scope keep_locked`.
- "I laid these nets by hand, finish the rest", or a track that was started: `--scope finish`.
  Your copper stays whether it is locked or not, pins that sit on one piece of kept copper count
  as connected, and the search rides along kept copper without drawing a new track there. With
  `--nets` only those nets are finished.
- "Lay net X again" on a routed board: `--scope reroute --nets X`. A net that is already
  connected stays as it is under `finish`; `reroute` takes its unlocked copper out first.
- A benchmark, or a board to start over: `--scope fresh`, the default of the command line.

`finish` and `reroute` are experimental: check the result with the DRC. Zones are never removed
by `route`. Refill them in KiCad afterwards.

### Search effort

| Option | Default | Effect |
| --- | --- | --- |
| `--preset P` | `standard` | How much search the route gets. A preset sets `--runs`, `--generations`, `--geometry-generations` and `--open-end-seconds`, and each of the four wins over it when given, so `--preset draft --runs 8` is the draft with 8 runs. `draft`, `quick`, `standard` or `final`: see the table below. A preset tunes nothing else. |
| `--runs N` | what `--preset` says: 14 | Portfolio size: routing attempts with different connection orders (and via costs) in every phase, spread over the worker threads. A constant by design, so results do not depend on the machine. |
| `--generations N` | what `--preset` says: 3 | Rounds of the evolutionary order search after the portfolio. Each round mutates the best order (failed connections move forward, a few random moves) and tries `--runs` mutants. 0 means portfolio only. The search stops early when everything is routed. |
| `--geometry-generations N` | what `--preset` says: 3 | Rounds that are judged after the tracks were drawn, by the clearance check. Each round draws and checks every candidate, so 3 rounds take about 2 to 3 times as long as 0, and leave far fewer violations (Arty 32 to 1, ULX3S 54 to 4, LED controller 18 to 4). 0 is the quick draft. The plugin and the MCP server use 3 as well. |
| `--seed N` | `GB_EVO_SEED`, then fixed | Seed of the search, named in the line `best: seed N` and as `seed` in the report. The same board, options and seed give the same result; another seed gives another attempt, often with a quite different violation count (Arty 32 or 1, LED controller 18 or 14 at `--geometry-generations 0`). |
| `--negotiate N` | 0 (when needed) | Negotiated routing: connections may overfill channels and cross for a price that rises from round to round, until they have settled who goes where. Finds the last connections on dense boards, where the order alone does not. Without the option the search takes it up on its own: when the plain search leaves a few connections open (at most 15 %), a second one negotiates with 20 rounds and the better result counts, so such a board takes the time of both; `GB_AUTO_NEGOTIATE=0` switches that off. With N a negotiated search runs from the start, next to a plain one, and the better result counts, so a run takes about twice as long. 16 to 20 rounds work well; fewer leave conflicts that cost connections. |
| `--until-stop` | off | Keeps improving the result after the search until a line arrives on stdin or stdin closes, then finishes the best result. A generation takes a few connections around one spot out (a violation, or a connection with vias or a long way) and lays them again, everything else stays; the longer nothing helps, the more it takes out, and side branches try bolder changes that may first make the result worse. It never gives up a connection, and it counts a problem as one spot, however many pieces of track it touches. Results that are as complete and clean but differ in vias and length are written next to the output as `.alt1.kicad_pcb`, `.alt2.kicad_pcb`, each with an `alternative:` line in the summary. The same seed stopped at the same generation gives the same result. With single nets on kept copper (`--scope reroute`, `--scope finish --nets`) the tracks of other nets shift aside and give way as without it (see `--shove` and `--give`), and the open end goes on from the try kept. Other limits: no placement rounds with `--move-parts`, no plain search next to `--negotiate`, and it does not go with `--pairs band`. |
| `--open-end-seconds S` | what `--preset` says: 0 (off) | The open end of `--until-stop` with a time budget: after the normal search the result keeps improving for S seconds, then the best one is finished. The clock starts when the open end starts (the `progress` phase `open end`), so a short budget never cuts the normal search. For scripts and benchmarks; together with `--until-stop` the run ends on the line on stdin or after the budget, whichever comes first. |
| `--air MM` | 0.03 in an open ended run (`--until-stop`, `--open-end-seconds`), but 0 with `--scope reroute` and with `--scope finish --nets`; else 0 | Reserve on top of the clearances that the finished copper gets where there is room. A rubber band lies right at the limit, this pushes it off and evens out the gaps in tight bundles. The result stays only if it brings no new violations. With single nets on kept copper (`--scope reroute`, `--scope finish --nets`) it stays 0 with `--until-stop` too, as it would move the tracks of other nets that the new ones do not touch (on Arty 270 of them); give it explicitly to have it there. |
| `--prefer-width W` | 0 (off) | At the very end tracks of the default net class first push aside what can give way, then grow up to W mm wherever there is room, with all clearances kept; tracks in a bundle share the room. Routing still works with the class width, so this costs no connections. They never get narrower than their class width, a short wider stretch is left out, and every change of width is a taper of 0.025 mm per piece. Other classes keep their width unless a `track_width` rule in the `.kicad_dru` gives them a target with `opt` (that also works without this option, see [Wider tracks where there is room](concepts.md#wider-tracks-where-there-is-room)); differential pairs always keep theirs. `--teardrops` can smooth that further. |
| `--angles A` | `any` | `45` turns the result into conventional 45 degree routing as the very last step: straight pieces in the eight directions of the 45 degree grid, corners of 90 and 135 degrees chamfered, no arcs. Vias and track ends stay where they are. The step never adds a clearance violation: where no 45 degree path fits, mostly in tight bundles, a piece keeps its angle, and the output says how many (`45 degrees: ... pieces off the grid`). Tracks get about 4 % longer. Necks stay where the router had them. With `--pairs band` the wide track of each pair goes onto the grid before the split (`45 degrees on the wide tracks: ...`), so both tracks stay parallel. The JSON report has the numbers under `angles_45`. See [Conventional 45 degree tracks](concepts.md#conventional-45-degree-tracks). |
| `--via-pass F` | 4 | After the search, connections with vias are routed once more with the via cost multiplied by F, and the result is kept only if completion, violations and shorts do not get worse. 0 switches the pass off. |
| `--via-pitch MM` | 0.5 | Grid pitch of the candidate via positions. Finer grids allow more via places and cost memory and time. |
| `--via-cost MM` | 3.0 | Cost of a via in millimetres of track. Lower gives more vias and shorter tracks; the search varies the value around what you give. |
| `--pairs MODE` | `off` | How the two nets of a differential pair are laid. Pairs are recognised by net name as KiCad pairs them (`_P`/`_N`, `DP`/`DN`, `+`/`-`). `off`: each net on its own. `pull` (experimental): the first net of a pair is routed normally and the second gets a cost bonus for staying next to its way on the same layer; afterwards the tracks close up to the pair's gap (width and gap from the class) wherever they run within 1.5 mm of each other and the move keeps all clearances. Works for every recognised pair and is the gentle way on a board that is not dense. The output reports how much of the pair length runs coupled (same layer, at most 1 mm apart). Limits: breakouts to the pins and places with copper between stay apart, there is no impedance control and no length matching, and on small boards the pull can cost many clearance violations. `band` (experimental): each pair is one wide track that is split into two parallel tracks. A pair gets one only if a `diff_pair_gap` rule or a net class of its own (not `Default`) marks it; a `MOTOR_P`/`MOTOR_N` in the default class without such a rule stays two nets (`--pair-all` takes it too). Width and gap come from `diff_pair_gap` and `track_width` rules in the `.kicad_dru` (also per `(layer inner)` or `(layer outer)`), then from the net class. Output and `--report` list every pair. Keeps pairs together, but costs connections on dense boards and can leave clearance errors and shorts next to pads and vias (seen on the LED controller at J1, on Jetson 81 instead of 51 open connections): always check the result with the KiCad DRC. Not with an open end. |
| `--pair-pull W` | 1 with `--pairs pull`, 0 with `--pairs band` | With `--pairs pull`: the weight of the pull. Try 1 on boards with real pairs and compare the DRC; up to about 4. With `--pairs band`: the same pull for the pairs that get no wide track (those without a rule or class of their own). Refused with `--pairs off`. |
| `--pair-all` | off | With `--pairs band`: a wide track for every pair recognised by name, also without a pair rule or net class. |
| `--via-pairs` | off | Experimental, with `--pairs band`: two vias side by side are one via pair, a capsule that turns with the wide track in the relaxation, instead of the circle around both that leaves room for vias in line as well. A 0.2 mm track of another net may pass the middle of its long side at 0.5 instead of 0.95 mm (0.6 mm vias, 0.3 mm via gap, 0.1 mm clearance). On DDR5 over 4 seeds 185 instead of 206 KiCad errors. |
| `--breakouts` | off | Experimental, with `--pairs band`: end the wide track at a point just outside the pads, with two short single tracks into them and the room for them kept free of other nets. Helps at connector rows (`diff_pairs`, `matching`), but on DDR5 it is still worse than without (more pair gap errors and length errors over 6 seeds). Ends between the pads of a part (BGA) stay at their pads. |
| `--pair-skew MM` | 0.1 | With `--pairs band`: length difference left within a pair; the shorter track gets bumps where they fit. A `skew` rule with `(within_diff_pairs)` may ask for less. |
| `--pair-zdiff OHM` | none | With `--pairs band`: target differential impedance, sets the track width per layer from the stackup (estimate after IPC-2141), the gap stays. |
| `--tune` / `--no-tune` | on | `--no-tune` leaves the lengths as routed. By default, when the `.kicad_dru` has `length` or `skew` rules, the routing first makes room next to the nets that are too short and then gets meanders that bring them into range, see [Length matching](concepts.md#length-matching). |
| `--tune-amplitude MM` | 1 | Highest meander bump (centre line above the original line). |
| `--tune-spacing W` | 2 | Air between neighbouring meander legs, in track widths (at least the clearance). |
| `--patterns LIST` | none | Hints from local patterns of the board (`gummiband info` lists them), comma separated: `decaps` connects a decoupling capacitor to its IC pin before everything else, `rows` lets the open end lay the connections of a pin row again in pin order, `shares` lets pins of a plane net next to each other reach the plane through one via, `pairs` routes differential pairs before the other signal connections (the longest first), `groups` routes the connections between the same two parts (bus, SPI, I2C, connector) as one block in pin order, the longest block first (`groups-long` is the same, `groups-short` puts the shortest first). `all` or `none`. Experimental, none wins on every board: see [Choosing the opt-in options](options.md). |
| `--layer-dirs W` | 0.5 | Weight of preferred directions per layer: the routing layers alternate horizontal and vertical, and running against the grain costs extra. A soft cost, used by every third run of the portfolio, so the search has candidates with and without it. 0 switches it off. |

The presets, and what each sets:

| `--preset` | `--runs` | `--generations` | `--geometry-generations` | `--open-end-seconds` | For |
| --- | --- | --- | --- | --- | --- |
| `draft` | 4 | 1 | 0 | 0 | The quickest look at whether the board routes and where it is tight. These are the settings the benchmark suite and the hash lists route every board with. Leaves many clearance violations. |
| `quick` | 14 | 3 | 0 | 0 | A first result on a real board: the whole order search without the rounds that select by the clearance check, in about a third of the time of `standard`. Many more clearance violations (Arty 32 instead of 1, ULX3S 54 instead of 4, LED controller 18 instead of 4). |
| `standard` | 14 | 3 | 3 | 0 | The default: a usable board in a few minutes. |
| `final` | 14 | 3 | 3 | 600 | The last run of a board: `standard`, then the open end improves the result for 10 minutes. On the LED controller 93 % of what the open end saves was in after 10 minutes, and two of its runs converged in 9. Not with `--pairs band`, which has no open end. |

A good default for a real board with a few hundred connections is the plain `--scope keep_locked`:
`standard`, on all cores a few minutes. For the final pass write `--preset final`, or add
`--until-stop` and stop when the progress reports `converged`.

### Degrees of freedom

| Option | Default | Effect |
| --- | --- | --- |
| `--move-parts` / `--no-move-parts` | on with `--scope fresh` and `keep_locked`, off with `finish` and `reroute` | During the geometry generations, parts next to clearance problems and next to the pins of open connections may shift a little to open a channel. At an open connection the part with that pin stays and its neighbours step aside. The routed copper goes along like rubber bands, as in [`move-part`](#gummiband-move-part): the parts move in small steps and the tracks give way; a shift stops where the copper cannot give way any more. Only if that keeps the problems does a new search on the shifted board follow (on boards up to 400 connections). Locked footprints, connectors, modules, mounting holes, switches, jumpers and test points stay (by footprint library name and by reference prefix J, P, CN, USB, H, MH, SW, TP). The output file has the moved footprints at their new positions, with the footprint's own zones (a keepout drawn inside the footprint) moved along, and the console lists every move. Footprints in a KiCad group form a block that moves as a whole with its kept tracks and vias (zones in the group do not move yet); a block with one fixed member stays put. Blocks are new and untested on a real board. |
| `--move-reach MM` | 2 | How far a part may end up from its place in the file under `--move-parts`. With `--drift` a longer reach also lets the parts go on for smaller gains, which takes longer. |
| `--drift` | off | Under `--move-parts` the parts otherwise move only where a clearance problem or an open connection asks for room. With it the routed tracks also push and pull the parts like rubber bands on floes: a track that bends around a part presses on it, a track that ends on a part pulls at it, and a part that comes up against the next one shoves it along, up to `--move-reach` from its place. The topology is kept, no step may leave a new problem, and the copper gets 4 to 15 % shorter on the boards measured. The route takes about three times as long at small settings. Not in an open ended run. |
| `--fixed R1,U3` | none | More references that never move under `--move-parts`, `--placements` and `--clear-corridors`. |
| `--areas tracks\|fill` | `tracks` | How nets with an area on a routed layer are connected. An area is a zone of the file with a net (a pour) or a pour named by `--pour`. `tracks`: such a net is laid as tracks like any other and the area is not looked at. `fill`: its fill connects it. The other nets are laid first and get the room; then the router's fill model (see [`gummiband areas`](#gummiband-areas)) says which pads the fill reaches on their copper, and only a group of pads it does not reach gets copper of its own: the shortest piece of track that ends in the fill, on a via that lands in the fill on another layer, or on a pad that hangs on the area. While the other nets are laid, a track that passes right next to a pad of such a net pays a small price, so that the pad stays open where there is another way. Where a pad finds no way, the tracks around it give way and are laid again. The lines `areas:` of the result say per net how many pads the fill reaches on the finished copper and which it does not; a group of pads that neither fill nor copper joins to the area counts as an open connection of the route (`unrouted` in the report, "open in the copper" in the log). The model runs once per candidate of the search, which costs time: see `bench/README.md`. Not together with `--pairs`, an open ended run or shove. |
| `--field-rules off\|auto\|5mil\|4mil\|3.5mil\|3mil` | `off` | Finer rules inside a ball field (BGA) that cannot be left at the rules of the board (`gummiband info` and `route` warn about such a field and name the step that fits). `auto` takes per field the mildest fab step at which a track of the class, or the least track of the step, passes between two balls and a via fits between four: `5mil` (0.127 mm track and clearance, vias of 0.5/0.25 mm), `4mil` (0.1 mm, 0.45/0.2 mm), `3.5mil` (0.09 mm, 0.35/0.2 mm) or `3mil` (0.075 mm, 0.3/0.15 mm); a step by name holds for every such field. The clearance and the via of the step hold only in a rectangle one pitch around the balls; everywhere else the rules of the board stay as they are. Where a track of the class does not pass between two balls even at the clearance of the step (0.5 mm pitch), the tracks of the balls may be as narrow as the step's track inside the rectangle, below the least width of the board; the 3 mil step keeps 0.15 mm between copper and its drill of 0.15 mm. The rectangle is written into the board as a rule area named `gummiband field <REF>` and its rule into the `.kicad_dru` next to the output (`A.intersectsArea(...)`, between two comment lines, replaced on every route), so KiCad's DRC counts as the router does. `field rules:` in the result and `field_rules` in the report say what was lowered where. Your fab has to make the step: the numbers are the usual ones of pooled production, check them against its capabilities. |
| `--area-stitch`, `--no-area-stitch` | on with `--areas fill` | An island of fill that holds pads (a piece of the pour that tracks of other nets cut off from the area) gets one via of the net where it joins the area on another layer, and no track. The via is set on the finished copper, where the fill model finds the spot with the most room; where that spot lands on a piece that is itself apart, a second via joins that piece. `areas: N vias set for islands of fill` in the result counts them. With `--no-area-stitch` a pad on an island gets a connection to the area like any pad the fill does not reach. |
| `--pour NET[:LAYERS]` | none | With `--areas fill`: a net that gets a pour after the route, e.g. `--pour GND` (both outer layers) or `--pour GND:F.Cu`. The route takes the pour as an area of the net, with the fill rules a pour gets by default; it does not write the zone, so lay it afterwards (KiCad, or the MCP tool `ground_pour`). Give the flag once per net; several nets on the same layers share the board by nearest pad. A net that has a zone on that layer already needs no `--pour`, and naming it is an error. |
| `--placements N` | 0 | Place the board N times from the netlist (see [`gummiband place`](#gummiband-place), default scope), route each result with the settings of this command and keep the best: fewest open connections, then clearance violations, vias and length. Takes N + 1 routes, the last one writes the winner; `--until-stop` applies to that last one only. Not with `--scope finish` or `reroute`, `--nets` or `--pairs band`. The JSON report gets a `placement` block with every try. |
| `--placement-seed S` | 1 | First seed of `--placements`, and the seed of `--clear-corridors`. |
| `--clear-corridors` | off | Before the routing, parts that sit in the band of a group of tracks between two parts (ICs, connectors sharing at least two signal nets) and are not on its nets get new positions with `place --corridors`; everything else stays, and so do decoupling capacitors (a capacitor on a ground or supply). ICs and connectors in a band move at most 1.5 mm (`place --leash`, `GB_CC_LEASH` to change it). Pairs with `--patterns groups`. Not with `--scope finish` or `reroute`. Experimental: `GB_CC_GAP`, `GB_CC_HALO` (mm), `GB_CC_ESCAPE=1` and `GB_CC_SEMANTIC=1` give the moved parts more room. When it pays: [options](options.md#room-for-track-groups). |
| `--teardrops` | off | Switches on KiCad's teardrops for every via and connected pad in the output file, and the track end teardrops (the wedges where a track changes width, for example at a neck) in the output's project. KiCad builds the shapes itself: open the file and fill the zones once (B), then the teardrops appear. The plugin cannot set them through KiCad's API and opens *Edit Teardrops* instead. |
| `--net-priorities prio.json` | none | Routing order per net from a JSON file `{"net name": priority, ...}`; lower numbers route first. Nets not in the file keep their net class priority. Wins over a `priority` in `--net-widths`. |
| `--net-widths widths.json` | none | Options per net from a JSON file with one entry per net name. A number is the track width in mm, overriding the net class width: `{"GND": 0.5}`; `bench/net_widths.py ORIGINAL.kicad_pcb --json widths.json` extracts the widths a designer used in an existing routing. An object prescribes more: `{"VBUS": {"width": 0.8, "min_width": 0.8, "neck_refs": ["U3"], "priority": 1}, "NC": {"skip": true}}`. `width` is the width the net is routed with, `min_width` the width it never necks below except in the courtyards of `neck_refs` (left out: the parts whose pad on the net is narrower than `min_width`), `priority` routes lower numbers first and `skip` leaves the net unrouted. These are the fields of the MCP tool `set_net_options`, and both go through the same function. Nets the board lacks are passed over; a field that does not exist or a minimum above the width is an error. |

### Old spellings

Spellings of earlier versions still work. They are mapped onto the options of today, the result
is the same, and one line `note: OLD is now NEW` says what to write. `--help` no longer lists
them.

| Earlier | Now |
| --- | --- |
| `--pairs` (a switch) | `--pairs band` |
| `--pair-pull W` without `--pairs` | `--pairs pull --pair-pull W` (`--pairs pull` alone pulls with 1) |
| `--pair-pull 0` | `--pairs off`, the default |
| `--pairs --pair-pull W` | `--pairs band --pair-pull W` |
| `--keep-locked` | `--scope keep_locked` |
| `--keep-all`, also with `--keep-locked` | `--scope finish` |
| `--keep-all --nets A,B` | `--scope finish --nets A,B` |
| `--keep-all --nets A,B --reroute`, also with `--keep-locked` | `--scope reroute --nets A,B` |
| none of the three | `--scope fresh`, the default |

`--reroute` without `--keep-all` had no meaning and was refused; it still is, and the message
names `--scope reroute`. `--keep-all --reroute` without `--nets` was refused too: `--scope
reroute` needs `--nets`. An old switch next to `--scope` is refused. `gummiband info --keep-all`
and `gummiband strip --keep-locked` are options of those commands and stay.

### Output and reports

| Option | Effect |
| --- | --- |
| `--report out.json` | Machine readable report, see below. Its `seconds` are the wall time of the whole route, the number the MCP tool `route` returns too. |
| `--progress` | Prints a `progress {json}` line after every phase: `phase`, `routed`, `conns`, `vias`, `length`, `violations` (null before the geometry step; in the open end these are spots, see `--until-stop`), `generation`, `seconds`, and in the open end `stale` (generations since the last noticeable gain), `level` (side branches that failed since then) `top` (how many have to fail) and `converged` (even bold changes do not help any more). The plugin's progress window reads these lines. |
| `--svg out.svg` | Debug drawing of the result: obstacles, tracks, vias and the violations. |
| `--svg-tris` | Also draw the triangulation into that SVG. |
| `--watch [ADDRESS]` | Serves a viewer of the running route and prints its URL (`watch: http://127.0.0.1:7878/`): open it in a browser, see [Watch the route in a browser](workflows.md#watch-the-route-in-a-browser). `ADDRESS` is a port (this machine only) or `address:port` (`0.0.0.0:7878` lets other machines look; the viewer only reads); default `127.0.0.1:7878`. The result is the same with and without. |
| `--watch-record FILE` | Writes what `--watch` shows into one HTML page that replays the route wherever it is opened, without a server. Works without `--watch`. |
| `--frames DIR` | One SVG (and PNG, if `rsvg-convert` is available) of the best candidate per generation into `DIR`, and `DIR/evolution.gif` if ImageMagick's `magick` is available. |

### Reading the console output

![The phases of a run as the console and the progress window report them](img/search-pipeline.svg)

```text
substrate: 1012 vertices, 2012 triangles, 2402 via sites
  gen  0 seed  0 fanout_first true  via cost 3.0: 9/9 routed, 0 vias, 113 mm
  gen  0 seed  1 fanout_first false via cost 3.0: 9/9 routed, 0 vias, 109 mm, 0 violations (0 shorts)
best: seed 24301 9/9 routed, 0 vias, 109 mm, 0.15 s
  length lower bound (signal nets, Steiner): 88 mm; signal length is at most 24% above the optimum
clearance check: 0 violations
  {}
wrote 83 items to routed.kicad_pcb
```

- One line per candidate of the portfolio and the generations: routed connections, vias, length,
  and after the geometry step the violations of the drawn tracks.
- `best`: the winner. Fewest unrouted connections first, then fewest violations, then vias and
  length. `seed` is the seed of the search (`--seed`, else `GB_EVO_SEED`, else the constant
  24301): the same seed on the same board gives this result again. The time is that of the whole
  route, from reading the board to the checked result.
- `alternative: FILE: ...` lines name the other results of an open ended run, those that differ
  from the output in vias and length, written next to it as `<output>.altN.kicad_pcb`.
- `copied FILE` names a project file copied next to the output.
- `unrouted: NET: PAD -> PAD` lines name the connections the router gave up on. Route them by
  hand, or lock the rest and run again.
- `diff pairs: N, X of Y mm coupled (Z%)` appears when the board has nets paired by name: how
  much of the pairs' length runs side by side on one layer, at most 1 mm apart.
- With `--pairs band`, one `pair P / N: wide ...` line per pair follows: `wide` or `single` (routed
  as two separate nets, with the reason), width and gap, the estimated differential impedance
  from the stackup (0 if the stackup is unknown), both track lengths, the remaining skew, vias
  and polarity swaps through the pair's vias.
- `room for meanders: N nets and pairs, made|none without new violations`: with `length` or
  `skew` rules, before the meanders, how many nets (pairs as one) wanted room next to them and
  whether pushing their neighbours aside was kept (`made`) or undone.
- `length tuning: N nets, M reached their length`: with `length` or `skew` rules, how many nets
  the meanders were to lengthen and how many got there; one line for each net that did not
  (before, after, aim, `(as a pair)` for a pair meandered as a band).
- `length rules: ...`: every `length`, `skew`, `diff_pair_uncoupled` and `diff_pair_gap` rule
  of the `.kicad_dru` with the nets (or pairs) it holds for, measured as the KiCad DRC measures
  them, and one line per net out of range with its length and, for skew, its distance to the
  longest net of the group. `gummiband lengths` prints the same for any routed file.
- `length lower bound`: an estimate of the shortest possible total signal length (minimum
  spanning trees, Steiner corrected). The percentage says how far the result is above it; plane
  fan-outs are not in the bound, so the real distance is smaller.
- `clearance check`: Gummiband's own check with a histogram by kind: `track` and `via` for two
  routed nets too close to each other, `pad`, `locked-track`, `locked-via`, `keepout`, `zone`,
  `hole`, `graphic` for a track too close to that kind of obstacle, `edge` for the board edge,
  `width` for a piece below the minimum of a `track_width (min ...)` rule out of the courtyards
  the rule exempts, and `current` for a net with such a rule (not of a differential pair) whose
  widest way between two pins that can take that width carries less, vias included (see
  [Track width and necking](concepts.md#track-width-and-necking)). KiCad's DRC is stricter in
  places and the final judge.
- `current paths: N vias added next to their layer changes` appears when layer changes of such
  nets got the vias that carry their current.
- `run of seed N in generation G lost: ...` means that one router run tripped over an
  inconsistency of its own and was dropped; the search goes on with the others. It is worth a bug
  report with the board.

### The JSON report

`--report out.json` writes:

```json
{
  "board": "board.kicad_pcb",
  "output": "routed.kicad_pcb",
  "seed": 24301,
  "seconds": 44.7,
  "search_seconds": 43.9,
  "connections": 348,
  "routed": 346,
  "unrouted": ["VBUS_IN: U6.5 -> C12.1"],
  "vias": 338,
  "length_mm": 2458.1,
  "length_lower_bound_mm": 1980.4,
  "items_written": 3306,
  "pours": ["the pour of VBUS does not reach pads Q3.5, judged by the fill model"],
  "violations": [
    {"what": "pad /SDA~GND", "x": 143.21, "y": 121.07,
     "actual_mm": 0.148, "required_mm": 0.15, "nets": ["/SDA", "GND"]}
  ],
  "portfolio": [
    {"generation": 0, "seed": 0, "fanout_first": true, "routed": 346, "connections": 348,
     "vias": 340, "length_mm": 2470.2, "violations": 31, "shorts": 0}
  ]
}
```

With `--pairs band` the report also has `pairs`: one entry per differential pair with `p`, `n`,
`wide`, `note` (why a pair was not routed wide, if so), `width`, `gap`, `length_p`, `length_n`,
`skew`, `vias`, `swaps` and `zdiff`.

With length rules the report has `matching` (every rule: `rule`, `kind`, `value` with `min`,
`opt`, `max`, `within_pairs`, and `nets` with `net`, `length`, `skew`, `target`, `ok`) and, unless
`--no-tune`, `length_tuning` (`nets`: `net`, `before`, `after`, `aim`, `coupled`; `patterns`: one
per meander with its nets, layer, base line and settings).

`seconds` is the wall time of the whole route: from reading the board (with `--clear-corridors`
and `--placements` their work too) to the result with every step after the search done and
checked; writing the files is not included. `search_seconds` is the part up to the end of the
search. `seed` is the seed the search ran with. The report also lists `alternatives` (the other
results of an open ended run: `path`, `routed`, `connections`, `vias`, `length_mm`,
`clearance_spots`), `copied` (project files copied next to the output), `skipped_nets` (left out
by `--nets` or a `skip`) and `cleared_corridors` (the parts `--clear-corridors` placed again).
`areas` (with `--areas fill`) holds the report of the fill model per net left to its fill, with
the fields of `gummiband areas --json` for a net: `summary`, `pads`, `reached`, `unreached` with
the reason of each, `islands`.
`pours` holds the second opinion of the fill model on the `gb:` pours of the nets routed: a
sentence per net whose pour holds a pad by its outline that its fill will not get to (tracks of
other nets cut the pad off). The router counts such a pad as connected, so check it;
`gummiband areas` on the written file has the details.

`violations[].nets` is the routed net and the other net (or null for an obstacle without a net,
such as the board edge or a hole). Positions are board millimetres as KiCad shows them. Scripts
and AI agents can act on this; the MCP server returns the same fields.

## `gummiband place`

Gives parts a position from the netlist, as a step of its own before routing. The input file stays
untouched. Where a moving part sits in the input does not matter, so a pile of freshly imported
footprints next to the board works as well as a placed board.

```sh
gummiband place my_board.kicad_pcb -o placed.kicad_pcb
gummiband route placed.kicad_pcb -o routed.kicad_pcb
```

| Option | Default | What |
| --- | --- | --- |
| `--only R1,C2` | | place just these references, everything else stays |
| `--outside` | | place just the parts outside the board outline |
| `--all-unlocked` | | place every unlocked part, connectors, modules and mounting holes too |
| `--fixed U1,U2` | | these stay in any case |
| `--free TP1` | | move these on top of the above (a test point, a button) |
| `--seed N` | 1 | another seed gives another set of starts, none shared with a neighbouring seed |
| `--starts N` | 1 | independent runs in parallel, the one with the fewest crossings is kept. The crossings hardly predict the routed result (correlation about 0 over 12 seeds on the LED controller), so for another attempt change `--seed`, or let `route --placements N` route several placements |
| `--iters N` | 3000000 | annealing moves per run |
| `--gap MM` | 0.3 | spacing between courtyards |
| `--margin MM` | 0.5 | distance of the courtyards from the outline |
| `--halo MM` | 0.3 | extra room around parts with five or more pads, for their escape |
| `--semantic` | off | use the schematic beyond the netlist, see below |
| `--corridors` | off | experimental: keep a band free for each group of tracks between two parts, see below |
| `--escape-halo` | off | experimental: room for the escape per side of a part, from its pins on that side, see below |
| `--leash MM` | 0 (free) | parts with 4 or more pads (ICs, connectors) stay within this distance of where they sit: a local change instead of a new placement, e.g. with `--only`. A leashed part keeps the room it has where its neighbours sit closer than `--gap`, and gets no halo |
| `--two-sided` | off | place on both sides: each side has its own room, small SMD parts may change sides, see below |
| `--back-max-pads N` | 8 | with `--two-sided`: parts with more pads keep their side |
| `--back-cost MM` | 6 | with `--two-sided`: what a part on the back costs, in mm of wire |
| `--on-front U3,C1` / `--on-back U6` | | with `--two-sided`: these parts go on that side, whatever their pads |
| `--report FILE` | | JSON report: poses, decoupling assignment, crossings, every start, with `--semantic` inductors and groups, with `--two-sided` `back`, `flipped`, `flipped_zones` and `back_free_area` |

Without a scope option, all parts move except locked footprints, connectors, modules, mounting
holes, buttons and test points. Locked footprints never move. A KiCad group moves as a whole; a
group with tracks stays, since tracks do not turn yet.

Locked tracks and vias stay: parts keep the `--gap` distance from them on the layers the moving
parts use, and a part with locked copper of its net on a pad stays where it is (the console and the
report name it). Copper added after placing is not known to the placer, so lock your pre-routed
copper first. Unlocked tracks and vias do not follow; the console says how many there are. Keepouts of a
moved part follow it (a keepout counts as the part's if its courtyard covers at least half of it),
other keepouts that forbid footprints or pads stay free of parts. Without `--two-sided` all parts
share one room as far as spacing goes and keep their side, so a two sided board comes out less
dense than it could be.

Before the search the placer compares the courtyard area of the movable parts with the free room
(of each side, with `--two-sided`). When they cannot fit, the error says so at once, with the area
missing, instead of after a search that has no chance; for a one sided placement it also says
when front and back together would have the room.

What it looks at: wire length per net (wide and differential nets double, switch nodes eightfold,
nets with a plane over most of the board not at all), the pins of a net with a partial plane
staying over that plane, decoupling capacitors next to a supply pin of an IC (bulk capacitors at
the inductor of their rail) and the courtyards.

`--semantic` adds what the schematic says beyond the netlist. It changes results, so it is off by
default; without it the output is the same as before.

- Each schematic sheet instance (from the footprint's `path`, named by `sheetname`) stays
  together, weakly, as a box around its parts.
- Inside a sheet, small signal nets (up to three parts) tie a cluster around one IC: a converter
  with its feedback divider, boot capacitor and mode resistors. A chain of passives does not tie
  two ICs together. Ground, planes and current paths tie nothing.
- An inductor is pulled to the IC with the most pads on one of its nets (the switch node), pad to
  pad.
- Decoupling capacitors prefer an IC of their own sheet.
- Current paths (classes of 0.5 mm and wider, switch nodes) count their spanning tree instead of a
  box, at a weight that grows with the class width. A series chain such as connector, fuse,
  shunt, eFuse then stays in order, and a TVS or input capacitor stays on the path instead of
  anywhere inside its box.

`--corridors` keeps room for groups of tracks: two parts with at least 4 pads on nets (ICs,
connectors) that share at least two signal nets (a bus, SPI, I2C; a pull-up on the way does not
count) get a band between the centres of their pins, as wide as the tracks of the group with
their clearances. Another part pays 2 mm of wire per mm2 of the band it covers; parts on the nets
of the group (series resistors, pull-ups) may sit there. It pairs with `route --patterns groups`,
which routes such a group as one block.

`--escape-halo` replaces the even halo of parts with five or more pads by a strip in front of each
side, as deep as the tracks of the signal pins on that side with their clearances, shared by the
routing layers (at most 3 mm; pins of a plane net leave through a via and do not count). A full
side of a QFN keeps room for its fan-out, an empty side none, and two chips with a bus between
them stay apart by what their pins need.

`--two-sided` gives each side its own room: a part on the front and one on the back may sit on
the same spot. A through hole part keeps its body on its side and takes on the other side only its
holes (a square of the larger pad size plus 0.25 mm around each, the solder joint and the cut
lead), so small parts fit under an electrolytic capacitor or a terminal, between its pins.
Keepouts count on the sides of their layers; kept copper counts on F.Cu for the front and on B.Cu
for the back. SMD parts with at most `--back-max-pads` pads (8: passives, diodes, transistors,
small regulators up to SOIC-8) may change sides; larger parts, through hole parts, blocks and
fixed parts keep theirs. `--on-front` and `--on-back` put a movable SMD part on a side whatever its
pads (a large IC on the back under a module, a part that has to stay on top). A part on the back
pays `--back-cost` mm of wire, and a net with pins on both sides and no through hole pin pays
1.5 mm per unit of net weight for the via it needs, so the back takes what does not fit on the
front or saves more wire there (a decoupling capacitor right under its IC). With `--back-cost 0`
both sides count alike. A part that changes sides is flipped as KiCad flips it: the footprint
mirrored, pads, graphics and texts on the layers of the other side, the texts mirrored; keepouts
that follow it change layers too. Groups of tracks (`--corridors`) count a part on the other side
of both their ends at half weight, `--escape-halo` and `--leash` work per side. Not modelled: the
vias of a BGA fan-out under parts on the back. The console prints the free room per side and how
many parts went to the back.

The console lists the inductors and groups. Connectors and power stages that matter still belong
in `--fixed`. On the LED controller (only connectors fixed, four seeds) the routed
VBUS_F came out at 18 to 26 mm instead of 58 to 78 mm and every inductor sat 3.2 mm from its switch
pins, at about the same via count and track length.

## `gummiband angles45`

```bash
gummiband angles45 routed.kicad_pcb -o routed-45.kicad_pcb [--nets A,B] [--report r.json]
```

The 45 degree step of `route --angles 45` on a board that is already routed, without routing
again: the unlocked tracks become conventional 45 degree tracks with chamfered corners and no
arcs. Each run of track between two vias, branches or pads is converted on its own; vias, track
ends, pads and locked tracks stay where they are, so connectivity stays as it was. Every new
piece keeps the clearances, and a piece with no room on the grid keeps its angle. Runs of track
that do not change stay in the file byte for byte. Narrow necks below a minimum width rule stay
as they are. `--nets` converts only the tracks of these nets; the others stay and count as
obstacles.

The console shows one line like `45 degrees: 626 tracks, 606 changed, 2348 -> 2446 mm, 31
pieces off the grid (60.4 mm), 1 sharp corners, violations 17 -> 17, 1.1 s`, where the
violations are Gummiband's own check before and after. `--report` writes the same numbers as
JSON under `angles_45`. The plugin button *45 degree tracks with Gummiband* runs this command.

## `gummiband move-part`

```bash
gummiband move-part routed.kicad_pcb C12 152.4 118.0 -o moved.kicad_pcb [--report r.json] [--svg moved.svg]
```

Moves one part on a board that is already routed, and the copper around it follows like rubber
bands; nothing is routed again. The part (with the rest of its KiCad group, if it is in one)
moves to the new position in steps no longer than the smallest clearance, so a pad can never
jump over a track. After every step the track ends and vias on its pads go along, the tracks of
its own nets stretch, and tracks and vias of other nets that the pads now press against give way
within their clearances and push their own neighbours in turn. Copper that nothing touches stays
in the file byte for byte, locked copper stays anyway.

The part stops short, at the last clean step, where the copper cannot give way any more (a
track clamped between the pad and fixed copper or the board edge), where its courtyard runs into
another part, or where it would leave the board. A step counts as clean if Gummiband's own check
finds no clearance spot that was not there before the move: a spot of two nets that had none
nearby, or one where more is missing than before. A problem that only moves from one pair of
nets to another stops the part as well. Keep the `.kicad_pro` (and `.kicad_dru`) next to the
board, otherwise the copper gives way by default rules; the command warns then. The console says how far it got and why it
stopped, for example `moved Q1 from (105.000, 121.000) to (105.000, 119.500), 15 of 15 steps; 8
tracks and 0 vias of 6 nets followed, at most 1.500 mm; clearance spots 91 -> 64`, followed by
`stopped short: ...` if it did. Only translations; to turn a part, use the MCP tool `move_part`
with `rotation` (the tracks do not follow then). `--report` writes the numbers as JSON under
`move_part`, `--svg` draws the result.

## `gummiband strip`

```bash
gummiband strip board.kicad_pcb -o stripped.kicad_pcb [--keep-locked] [--keep-zones]
```

Removes all tracks, arcs and vias and the copper zones on the routing layers (pours on plane
layers stay). This is how the benchmarks make an unrouted board out of a finished one.
`--keep-locked` keeps locked tracks and vias, `--keep-zones` keeps the outer pours.

## `gummiband lengths`

```bash
gummiband lengths routed.kicad_pcb [--nets 'DQ*,CLK*'] [--json]
```

Measures a routed board as the KiCad DRC does and checks the `length`, `skew`,
`diff_pair_uncoupled` and `diff_pair_gap` rules of its `.kicad_dru`: net lengths with the via
heights from the stackup and the pad-to-die lengths, the skew within each group (a rule holds for
the nets it wins, the last matching rule per kind; the target is the longest net), the coupled and
uncoupled length of each differential pair. Tracks of KiCad tuning patterns count for the length
and stay out of the coupling, as in KiCad. `--nets` also lists the lengths of these nets (glob
patterns). On the Antmicro DDR5 testbed the lengths equal those of the DRC to 0.0001 mm; the
uncoupled length can differ, KiCad's coupling test has corner cases this one does not copy.

## `gummiband areas`

```bash
gummiband areas board.kicad_pcb [--nets GND,+3V3] [--pour F.Cu,B.Cu] [--json] [--brief]
```

A zone in a board file is an outline. The copper inside it, the fill, is computed by KiCad
later, and what it connects depends on every track and via of the other nets: a pour over a
routed layer falls into pieces, and a pad on a piece that nothing joins to the rest is not
connected, although it lies "in the pour". `areas` computes the fill with the router's own
model and tells you what it reaches, for every net with a zone (or `--nets`), on the copper
the file has:

```text
The area of GND (1203.4 mm2 on F.Cu, B.Cu) reaches 49 of 52 pads; 3 are not reached: 2 on islands, 1 without a spoke.
  52 pads: 44 by fill, 5 through other copper of the net, 3 not reached in 3 groups apart from the area; 96.1 mm2 of fill apart from the area; step 0.04 mm, 1.9 s
  F.Cu: 31 pieces of fill (1 of the area, 28 that hold nothing of the net), 601.0 mm2
  B.Cu: 12 pieces of fill (1 of the area, 11 that hold nothing of the net), 698.5 mm2
  island 0 on F.Cu: 2.31 mm2, pads C7.2; one via at 31.42 18.06 joins it (F.Cu to B.Cu, 0.21 mm to spare)
  island 1 on F.Cu: 0.18 mm2, pads R3.1; no via joins it: its widest spot is 0.36 mm and a via has 0.60 mm
  not reached, has a thermal relief and none of its spokes ends in fill: U2.17
  from a pad to the nearest spot where a via lands in the area: mean 0.71 mm, at most 2.40 mm (J1.4)
  doubtful, the answer changes when every clearance moves by half a raster cell: 1 pads
    reached, but not then: C12.2
```

- **The area** of a net is the fill and copper that hang together and join the most fill among
  the groups that join at least two pads. Where no piece joins two pads the first line says so
  ("The fill of GND joins no two pads") and the largest piece is taken.
- **Islands** are pieces of fill with pads on them that are cut off from the area. For each the
  model looks for the spot where one via joins it to the area on another layer, with the most
  room, or says why there is none.
- **Not reached** names the other pads with the reason: walled in by other nets, a thermal
  relief without a spoke that ends in fill, outside the outline, or on a layer where the net has
  no area.
- **From a pad to the nearest spot where a via lands in the area** tells how far the pins of a
  plane net are from their via.
- **Pieces that hold nothing of the net** are left out of the fill, as KiCad leaves them out
  (unless the zone is set to keep them). Where no piece of a zone holds anything, KiCad keeps
  them all and warns of isolated copper for each: a line under the layer says so. A pour on a
  layer without a pad or via of the net is such a zone.
- **Doubtful** pads change their answer when every clearance moves by half a raster cell. The
  model works on a raster of 0.04 to 0.05 mm (`--step`); a strip of fill within one cell of the
  minimum width can come out either way, and so can a thermal spoke that ends within a cell of
  the border of the fill. Read them as "not reached until KiCad says otherwise".
  `--no-doubtful` leaves the two extra runs per net out.

`--pour LAYERS` with `--nets` lays an area of those nets for the report where they have none
yet: what a pour would reach before one exists. One net gets the board outline; several nets
share the board by nearest pad, as the MCP tool `ground_pour` lays them. `--zone-clearance`,
`--zone-min-width`, `--thermal-gap`, `--thermal-spoke-width` and `--pad-connection` are its
settings (0.2, 0.2, 0.3, 0.3 mm, `thermal`). The file is never changed. `--json` prints
everything for a program, `--brief` one sentence per net, `--pgm PREFIX` writes the fill per
net and layer as a grey picture. Where the file holds a fill (KiCad's, from its last refill),
a line per layer holds the model against it.

The model is the router's own and not KiCad's filler: KiCad's fill and its DRC have the last
word. On the planes of the LED controller the two differ in 0.08 % of the area and touch the
same pads. On routed bench boards with a pour it was held against KiCad 10
(`bench/areas-kicad.sh`) and follows it where the two disagreed: a strip of just the minimum
width passes, pads in a row whose thermal gaps meet are joined by their spokes, and a pour that
nothing holds stays as isolated copper.

## Judging a result with KiCad

```bash
cp board.kicad_pro routed.kicad_pro      # and board.kicad_dru if you have one
kicad-cli pcb drc --refill-zones --format json --units mm -o drc.json routed.kicad_pcb
python3 bench/drc_report.py drc.json     # counts per type, worst clearances
```

The project file must have the same base name as the routed board, otherwise `kicad-cli` runs
with default net classes.

## Environment variables

| Variable | Effect |
| --- | --- |
| `RAYON_NUM_THREADS` | Default for `--threads`. |
| `GB_EVO_SEED` | Seed of the evolutionary search when `route --seed` is not given (default fixed). Same board, same options, same seed give the same result; another seed gives another attempt. |
| `GB_GPU=1` | Experimental, macOS only. Runs most of the track relaxation as a compute shader on the GPU (Metal). Needs a binary built with `cargo build --release -p gummiband-cli --features gpu`; without the variable such a binary behaves exactly like the normal one, and a binary without the feature prints a warning and stays on the CPU. Only the relaxation moves to the GPU, so the gain is bounded by its share of the work: about 30 percent of the core seconds in a default run on boards like the LED controller, about 60 percent with `--geometry-generations 3 --move-parts`, and 1 to 5 percent on boards where the search dominates (Corne, ULX3S, dense BGAs), where the GPU gains nothing. In the quality run on the LED controller (4 seeds, 4 threads) it needed about 40 percent fewer core seconds than the CPU; when all cores are already busy the gain shrinks. Completion is the same; violation counts are comparable but vary more from seed to seed. Results repeat on one machine but not across GPUs or drivers, so for a final run use the CPU or try several seeds. |

The router reads more `GB_*` variables: logs (`GB_LOG=timing,open`), switches that turn a default
behaviour off for a comparison, and knobs of experiments. They are for development and
measurements, not a stable interface; the list is in [docs/ENVIRONMENT.md](../ENVIRONMENT.md).

## Exit status

0 on success, including runs with unrouted connections or violations (read the report for
those). Non-zero only when the board could not be read or written.
