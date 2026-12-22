# Gummiband architecture

Gummiband is a topological ("rubber band") PCB autorouter for KiCad. Routes are planned as
topology first (which side of which obstacle a connection passes) and only then turned into
geometry: tight any-angle tracks that wrap around obstacles with arcs, like rubber bands pulled
taut between pins. The core is written in Rust and uses every core of the machine; KiCad talks to
it through a thin plugin.

The design is our own. It follows ideas that are public in the literature (constrained Delaunay
triangulation as routing substrate, topological routing with sketch/"rubber band" representation,
negotiated congestion), not any existing product's code.

## Goals

- Any-angle tracks and arcs instead of a 45 degree grid; shortest paths around obstacles.
- Manual work stays in charge: everything locked in KiCad (pre-routed power lanes, scripted
  copper, critical pairs) is kept as an obstacle and never touched.
- Nets are routed by priority (net class priority, overridable per net).
- Use all cores: independent work (portfolio search over net orders, per layer realization,
  per net checks) runs in parallel with rayon.
- Deterministic: the same input and seed give the same board, on every machine. Transcendental
  functions come from `gummiband_core::math` (pure Rust), not from the system's maths library.
- First target: two signal layers (F.Cu, B.Cu); inner plane layers are only crossed by vias.

## Overview

```
 KiCad (.kicad_pcb + .kicad_pro)
        |  gummiband-kicad: s-expression reader
        v
 Board model (gummiband-core::board)
   layers, outline, pads, locked copper, keepouts, nets, net classes, rules
        |
        v
 Routing substrate (gummiband-core::topo)
   one constrained Delaunay triangulation of all obstacle points of all layers,
   plus free via sites; per layer: blocked triangles, edge capacities
        |
        v
 Topological router (gummiband-core::route)
   nets -> two pin connections (MST), A* over triangle edges with slot positions,
   planar by construction, vias at via sites, rip-up and reroute;
   portfolio of orderings in parallel, best result wins
        |
        v
 Geometric realization (gummiband-core::realize)
   per layer: order of routes on each edge -> portals -> funnel (taut string) ->
   arcs around the inflated obstacles -> tracks, arcs, vias
        |
        v
 Check (gummiband-core::check) and writer (gummiband-kicad)
   clearance check in the core, then new segments/arcs/vias into a copy of the board
   (a track whose ends fall on the same nanometre is left out: KiCad takes it for a crossing);
   kicad-cli pcb drc as the final judge
```

## Crates

| Crate | What |
| --- | --- |
| `gummiband-core` | geometry, board model, triangulation substrate, topological router, realization, checks. No I/O. |
| `gummiband-kicad` | KiCad 9/10 s-expression reader and writer, net class and rule import from `.kicad_pro`. |
| `gummiband-place` | placement: `auto` places any board from its netlist (`gummiband place`, MCP `place_parts`), a library without a program of its own. Its `variants` example (a benchmark tool, `bench/place`) makes the LED controller outline variants. |
| `gummiband-app` | the pipelines behind the front ends: `RouteOptions` (every option of a route with its default, defined once, and the table `OPTIONS` of them), their checks, `NetOptions` per net, `route_board` and `route_file`, the writing of the result (see [Route pipeline](#route-pipeline)), the area report with its options `AreaOptions` and their table `AREA_OPTIONS` (see [Areas](#areas-pours-and-planes)), and the debug SVG. Prints nothing. |
| `gummiband-watch` | watching a route while it runs: the feed of views, a small HTTP server for it and the viewer page (one HTML file, WebGL), see [Watching a route](#watching-a-route). Knows the core only; the front ends hand its watch to `gummiband-app`. |
| `gummiband-cli` | `gummiband` binary: `info`, `place`, `route`, `angles45`, `move-part`, `lengths`, `areas`, `strip`. Maps its arguments to `gummiband-app`, prints the reports. The plugin calls this. |
| `gummiband-mcp` | `gummiband-mcp` binary: the MCP server (stdio) for AI agents, see `docs/MCP.md`. Keeps the session (loaded boards, working copies, net options) and calls `gummiband-app` for `route`, `try_seeds` and `area_report`. |
| `plugin/` | KiCad action plugin (Python, KiCad IPC API): exports the board, runs the CLI, imports the result. |

Units: millimetres as `f64` in the core. The writer rounds to KiCad's nanometre grid.

Maths: every crate takes `sin`, `cos`, `atan2`, `exp`, `ln`, `powf`, `hypot` and the like from
`gummiband_core::math` (free functions, `math::atan2(y, x)`), which wraps the `libm` crate. The
methods of `f64` call the system's maths library, whose last bits differ between systems; a test
in that module fails when one of them, or `powi`, appears in a source file. `sqrt`, `abs`,
rounding and `mul_add` are exact everywhere and stay with the standard library.

## Route pipeline

"Route a board with these options" exists once, in `gummiband-app::route`, and both front ends
are adapters around it: they map their arguments to `RouteOptions`, call `route_file`, and
present the result. A rule about options or about what is written belongs here, never in a
front end.

- `RouteOptions` has every option. `Default` gives the documented defaults from the constants in
  `gummiband_app::defaults`; the clap defaults of the CLI name these constants and the MCP server
  falls back to `RouteOptions::default()`. Options that follow from others are `Option`s with one
  method each that resolves them: `move_parts` (on with `scope` fresh and keep_locked), `shove` (on for single
  nets on kept copper with fixed parts: `scope` reroute, or finish with `nets`), `give` (8 mm
  there), `air` (0.03 mm in every other open ended run), `pair_pull` (1 with `pairs` pull, 0 with band).
- `OPTIONS` is the table of them: name, kind of value, default in words and one sentence per
  option. The CLI offers each as `--kebab-case`, the MCP tool `route` as an argument of the same
  name. Three tests keep this true: the table against the fields of `RouteOptions`
  (`options.rs`), the flags of `gummiband route` against the table (`gummiband-cli`), the
  arguments of the tool against the table (`gummiband-mcp`). What a front end adds of its own
  is listed in its test (`OWN`): where the result goes and how it is shown. An option with a
  fixed list of words (`Kind::Choice`: `scope`, `preset`, `pairs`, `angles`) has its words in the table, each with
  one sentence. The CLI's `--help` and the schema of the MCP tool take the words and the text
  from there (`OptionDoc::describe`), and the type of the option parses with the table
  (`Pairs::parse`). The other help texts are to follow.
- `gummiband_app::export` writes the table and the presets as JSON for the front end that is
  not Rust: the KiCad plugin keeps a copy (`plugin/gb_plugin/route_options.json`) and takes the
  words of `scope`, `preset` and `pairs`, their sentences and the values of the presets from it.
  A test (`tests/plugin_table.rs`) fails when the copy differs and names the command that
  writes it anew (`cargo run -p gummiband-app --example plugin_table`).
- `gummiband_app::old` holds the spellings of earlier versions that the front ends still take
  (`pairs` as a switch, `pair_pull` without `pairs`, the switches `keep_locked`, `keep_all` and
  `reroute` that `scope` replaced): one function per option that gives the
  value of today and a `Respelled`, the line that says what to write now. The CLI prints it as
  `note: ...`, the MCP tool returns it in `notes`. The old spellings are hidden flags of the
  CLI and no part of the MCP schema; the tests there pin each mapping.
- `RouteOptions::validate` checks the options against each other. Options that contradict each
  other are errors that say what to change, and nothing is adjusted silently; `route_board` and
  `route_file` call it first, so both front ends return the same message.
- `NetOptions` (`nets.rs`) is what a user prescribes for one net: width, minimum width, the
  parts to neck at, priority, skip. `apply_net_options` puts them on the board model. They come
  from the file of `net_widths` (a width or an object per net), from `net_priorities` and from
  `RouteOptions::net_options`, which the MCP server fills from its session.
- `route_board(board, options, hooks)` takes a board model and returns `Routed`: the search
  (`finish_nets` around `route_pairs` or `route_board` of the core), then room for meanders, the
  45 degree step, length tuning, the exit pieces of the pads as tracks (`exit::stub_tracks`),
  the last check on the finished copper, the length rules, the clearance check and the soft
  copper that moved. The last check (`gummiband_core::legal`) is the
  final word on what was routed: a track that still touches copper of another net is taken out
  with what hangs on it, and every net is followed through its pads, tracks, vias and planes
  (pads that touch are one piece, a via joins the pad its copper overlaps and the track it sits
  on, a via or a through hole pad inside a plane of its net reaches the plane). A connection that is not there in copper is reported as open, whatever the search
  counted. Then the stubs go: a track of the route whose end lies on nothing of its net is cut
  back to where it is last held (or goes as a whole, with a via that then joins nothing: a via
  of the route must join on two layers), and the copper is counted once more as the final word.
  Only copper of the file is spared in all of this, told by its origin; that a track rested in
  the last round of the relaxation says nothing. At the very end a line of the route that a
  track end of its net meets in its middle gets a corner there, so that every junction is one of
  ends, which is how KiCad reads a connection for certain. It prints a line when it had to step in; a routed file holds no short between two
  nets. Every way to a routed file passes it: the plain run, the open end with each of its
  alternatives and with what it has when it is stopped, finishing nets, the pairs, and so both
  front ends, which write through `RouteOutcome::write` only. The writer (`Routed::board_text`)
  looks once more at whatever geometry it is handed and leaves out a track of the route that
  shorts another net. The two commands that change copper they did not lay (`angles45`,
  `move-part`) may not take a track out; they refuse to write a result with a short that their
  input does not have (`legal::new_shorts`). `Routed::seconds` is the wall time of the route and `Routed::seed` the seed of the
  search, the numbers every front end reports. The reports of both front ends are built from
  `Routed`.
- `route_file(board, output, options, hooks)` is the whole way from a file: the checks,
  `clear_corridors`, the search over `placements`, `load_board` (copper to keep, planes, movable
  parts, options per net), then `route_board`. `RouteOutcome::write` writes the result: the
  routed board, the alternatives of the open end next to it (`<output>.altN.kicad_pcb`), the
  project files of the input where they are missing, and the pictures of `frames`. The input is
  never the output. Temporary copies (cleared corridors, placements) go when the outcome is
  dropped.
- The open end: `open_end_seconds` is a time budget whose clock starts when the search reports
  the phase `open end`; `Hooks::stop` is the stop from outside (the CLI sets it on a line on
  stdin). Either makes the run open ended.
- `Hooks` carry what differs between front ends while a route runs: that stop flag, the progress
  callback of the search, the `Event`s of the steps before it (the CLI prints them) and the
  watch of a viewer (see [Watching a route](#watching-a-route)). The crate itself prints
  nothing.

The MCP server keeps one thing of its own on this path: with `clear_corridors` it calls
`gummiband_app::clear_corridors` itself and puts the placement into the working copy of the
session, so that the agent can go on from it, then routes that file. The debugging switches of
the environment that belong to the pipeline are read there (`GB_SHIFT`, `GB_NO_TUNE_ROOM`,
`GB_CC_*`), so they act in both front ends.

## Board model

- `Layer`: copper layers by name and index; a routing layer set (default F.Cu and B.Cu).
- `Obstacle`: a polygon on a set of layers with a net (or none), a clearance class and a kind
  (pad, locked track, locked via, keepout, zone, edge). Pads, track capsules and circles are
  converted to polygons with a bounded error (`max_error`, default 5 um outward). A solder mask
  opening of its own is a keepout, with the net of the copper in it if there is one: that net
  must be able to draw track there, so the triangles stay free and only close to other nets
  (`Mesh::opening`). A pad's own opening is simply its clearance.
- `Pin`: a pad that a net must connect, with its position, layers and the polygon.
- `Net`: name, net class, pins, priority. Net class gives width, clearance, via size.
- Net ties: a footprint may name groups of pads that are one piece of copper although their
  nets differ (KiCad's `net_tie_pad_groups`; a Kelvin shunt with sense pads inside its power
  pads). `Board::tied` holds the group of each such pin. KiCad waives the clearance of a track
  to the other pad of its group where it enters its own (`IsNetTieExclusion`), but only in one
  of the two orders it may test the pair in, and the order follows the UUIDs: the same copper
  is clean in one file and a short in the next. So the check waives nothing. Instead a track
  ends on such a pad where it keeps its clearance to the other pads of the group
  (`Board::tie_anchor`: the place nearest to the middle of the pad with that room; the reader
  sets it as the place of the pin), and the pads of a group are no tight row for the pad exits.
- Locked tracks and vias are obstacles of their net; their endpoints join the net's pin set, so a
  pre-routed lane counts as connected copper the router may attach to.
- Unlocked tracks and vias are removed (or kept with `--keep-unlocked`).
- A keep-out zone with holes (KiCad writes the outline first and each hole as a polygon of its
  own; the usual case is a keep-out along the board edge, a rectangle with the board as its
  hole) is cut into pieces without holes that touch along vertical lines
  (`geom::without_holes`), each an obstacle. Planes and other zones still take the outline
  alone.

## Routing substrate

Each routing layer has its own constrained Delaunay triangulation (`topo::Mesh`) of the
obstacles on that layer. Edges run between real obstacles, so the room on an edge is the room
between the obstacles at its ends (a shared mesh for all layers turned the pads of one layer
into ghost points on the other, and capacities went wrong).

- Vertices: obstacle polygon vertices, board outline, a frame, and a coarse Steiner grid
  (2.5 mm) in empty regions that breaks up long sliver triangles.
- Per triangle: free, outside, or covered by an obstacle (a net's own pads are passable).
- Edge end demands: clearance plus half width from the obstacle at the vertex, and 1/sin(angle)
  for obstacle sides leaving the vertex at a sharp angle.
- Apex constraints: an obstacle or via at the vertex opposite an edge blocks the middle of the
  edge; each crossing knows on which side of that apex it passes.
- The second diagonal: a triangulation holds one diagonal of every quadrilateral, and the room
  between the two apexes across an edge is tested nowhere although it is as real a passage as
  the edge. Where both apexes are fixed copper and the quadrilateral is convex, the tracks that
  pass between them (through the edge on different sides of the two apexes, or around the
  corner of one of them) are counted against the length of that diagonal like the tracks of an
  edge (`Router::flip_cut`). The search refuses a way that overfills such a cut, a negotiating
  search prices it, and the conflict count of the negotiation sees it. A via at an apex takes
  the cut out: it gives way in the relaxation. A bound from the widths and clearances of the
  tracks at hand (`Router::flip_tight`) keeps the test off the many cuts with room to spare.
  `GB_CUTS=0` turns the test off.
- Via sites: a 0.4 mm grid of candidate points, plus via-in-pad points for plane nets, plus the
  dog-bone points of every ball field (`patterns::grids`: the middle between four balls and half a
  pitch outside the outer ones). Placing a via splits the triangle that holds the site in every layer mesh; routes that already cross it
  are threaded through the three new triangles.
- Phantom points: Steiner vertices and via vertices whose via was ripped up keep a half
  clearance, so tracks never bunch up at a free vertex.

## Topological routing

A route on one layer is a sequence of edge crossings. Each crossing has a slot (its position
among the other routes on that edge). Inside a free triangle every route is a chord between two
boundary positions; a new chord must not interleave with an existing chord of another net, so
each layer stays planar by construction.

- Search: A* over (triangle, entry edge, slot, layer), loop free, with via transitions to sites
  inside the triangle or to existing via vertices, through-hole pads as free layer changes,
  plane fan-out goals (a via inside the plane outline or a nearby through-hole pad). Every pin of
  a plane net reaches the plane through a via of its own: a via another pin fanned out through
  and the fan-out track of another pin are no goal (`RouterConfig::own_plane_vias`,
  `GB_OWN_VIA`), because pins on one via share its impedance and the noise of one goes into
  the other. Vias of the kept copper and through hole pads stay goals for every pin.
- Return paths: a step of a signal net on a layer next to a plane layer pays per mm where none
  of its reference planes (the plane layers right above and below) has copper, and 2 mm for
  every split, where it passes from the plane of one net into that of another
  (`refplane::RefMap`, rastered at 0.25 mm once per board; `RouterConfig::ref_cost`,
  `GB_REF_COST`, 0.5 by default). Nets with a plane of their own and nets of clearly wide
  classes do not pay. Only the zone outlines count, not the antipads; `route` prints what is
  left (`return paths: ...`), the MCP tool `reference_check` measures the filled zones.
- Grounds: a board with more than one ground net by name (GND, AGND, PGND, VSS, ...) gets a
  warning in `info`, `route` and `load_board` (`Board::ground_warning`).
- Capacity: packing of all crossings on an edge with end demands, apex bounds, net class
  clearances and custom rule clearances between net pairs.
- Track width: net class width; near pins it may neck down to 0.25 mm if no minimum width rule
  forbids it; under such a rule only inside the courtyard of a part the rule exempts, and only at
  a pin there that cannot take the minimum (`Board::narrow_pin`): at a wide pad of such a part
  the track arrives wide, so no thin track shares a gap with it that fits the two only at neck
  width. Under such a rule a line that leaves the
  courtyard is cut where a track of the class width would no longer reach into it, wherever a
  track gets its shape (`realize::zone_cuts`: the band, the taut pass, the widening), so only the
  piece into the courtyard is narrow and the round end of the wide one stays out of it. On the
  finished geometry the necks widen piece by piece as far as there is room
  (`relax::widen_necks`).
- Pad exits (`exit.rs`, `GB_EXITS=0`: off): between the pads of a fine pitch part a track has
  room on the middle line of its pad and hardly anywhere else, so its first piece is constructed
  and not left to the relaxation. The rule (`exit::plan`): a pad on one routing layer without a
  hole, convex, at least 1.25 times as long as wide, with its pin on the middle line, whose net
  is routed (not one of a differential pair), and with a pad of another net of the same part
  beside one of its long sides so near that a track on the middle line has less than one
  clearance of room to the side. The exit point lies on the middle line beyond the end of the
  pad, as near to it as a track may turn there by 45 degrees towards either neighbour and keep
  its clearance to that pad (searched in steps of 5 µm up to 0.6 mm; about 0.1 mm at 0.4 mm
  pitch); both ends of the pad get one where the piece keeps its distance from other copper,
  holes, keep-outs, the board edge and the pieces laid before, so a pad can also be left inwards
  under its part. The piece is as wide as the track at the pin, or narrower down to the board
  minimum where the row asks for it and the rules allow a neck there. Where even that is too
  wide the pad is listed with what is missing (`Board::tight_pads`, `Routed::tight_pads`, a line
  per pad in the report of both front ends): no route can mend a footprint that leaves no legal
  way out.
  The piece belongs to the pad for every step of the route: `Board::set_exits` (called by
  `finish_nets` for every try) gives the pad obstacle the shape of pad and pieces together
  (`Board::bare_shape` keeps the shape of the file), the mesh shuts the outline of such a pad for
  its own net except at a gate of 0.02 mm in the middle of the far end of a piece, 0.01 mm
  beyond the exit point (`Mesh::exit_edges`; an edge also stays open where the free triangle
  behind it touches other copper of the net, so two pads of one net side by side still join
  directly), and a track that crosses the outline there ends at the exit point
  (`Router::seg_end`). The gate is narrow on purpose: through a wide one the track would pass
  the corner of the piece and stand beside the middle line again. So the search judges every
  candidate with the exit it will have, the capacity test sees the piece as copper of its net
  between the neighbouring pads, and no step after the search can move, split or shorten the
  piece, because it is no track. Beyond the exit point the track stays on the middle line for
  another 0.15 mm (`GB_EXIT_RAIL`; the rails of `relax::pin_rails`): the tracks of a row leave it
  side by side with a few µm to spare, and a first point that the neighbours push aside right
  behind the fixed exit point breaks the clearance to the track on the other side.
  During the search other nets keep their clearance from every piece, also from one that no
  track takes in the end. Once the winner is known such a piece is given back
  (`exit::release_unused`: the pad has the outline of the file again at that end): the tracks
  of the nets that the search left too near to it get the rounds without tension of the polish
  while the rest of the board sleeps (kept only with fewer clearance problems), and the last
  steps of the search (wider necks, preferred widths, tapers), the comparison of two searches or
  placements and the later steps of `gummiband_app::route_board` see the pads without those
  pieces. At the end of `route_board` the pieces that carry a track become tracks of one line
  each (`exit::stub_tracks`) and the board gets the pads of the file back
  (`Board::without_exits`): the last check, the clearance check and the writer see plain copper.
  The length of a net counts its pieces (`matching::net_length`). Pads with exits have no rail
  in the relaxation. Not covered: the nets of differential pairs, and boards whose unlocked
  copper is part of the topology.
- Layer changes on current paths: a connection with a pin at one of its ends that takes the
  minimum width of its class (`Board::current_min`: not for the nets of a differential pair)
  pays as many vias per layer change as carry that width (`Router::via_factor`,
  `Board::vias_for`, IPC-2221). One wide end is enough, because the copper of a net is shared:
  the way from a wide pin to a fine pitch pin can be a piece of the way between two wide pins
  once the rest of the net is laid, and the check counts it so. The room of those vias is kept
  from the moment the search sets the via: it is one via with the radius of the circle around
  them (`Board::cluster_radius`: the vias on a ring at the hole pitch, with copper of the width
  of the path to the centre). Search and relaxation keep it to other copper. The search keeps
  it off the pads of its own net as well and does not set such a via in a pad, where one via
  may stand (`Router::site_clear`): the vias stand beside each other and out of the pads. The
  check counts such a via as the vias it stands for (`Board::stands_for`). After the placement
  rounds `relax::set_clusters` sets the vias on their ring with a piece of copper from the
  centre on every layer with wide copper there, in every geometry that leaves `route_board`.
  The first via stands towards the longest straight end of a track; where the ring does not
  fit so (the relaxation does not hold a via off the pads of its own net), it is turned in
  six steps. A via that does not join wide copper of two layers, or whose vias fit at no turn,
  is one via of its class again. For those, and for
  vias of kept copper, `relax::stitch_vias` looks for room afterwards: the missing vias go next
  to the via, in a row on a straight track with a piece of the other layer over them or around
  it with a piece on each layer, tested with the rules of the check (`check::Copper::clear`);
  it counts the vias a layer change already has by their copper. Looking for room only
  afterwards was the first form of this and left the layer change of VBUS_F on the LED
  controller short on three of four seeds: the USB pair lay around the via by then.
  `GB_NO_VIA_ROOM` switches the kept room off, `GB_LOG=current` tells what became of each such
  via.
- Fine vias: a class whose via ring is narrower than the hole clearance minus its copper
  clearance is routed with a wider via, its drill and that room (`wide_rings` in
  `gummiband-app/src/route.rs`), because search and relaxation know one size of a via and KiCad
  keeps foreign copper `hole_clearance` away from the drill. The finished vias have the diameter
  of their class again (`narrow_rings`), and the findings are those of the check on that copper.
- A chain whose new vias split triangles is checked before it is committed: consecutive
  triangles must still be neighbours, and a via must still be a corner of the triangles the
  chain arrives from and leaves through, since another via of the same chain may have split one
  of them; otherwise the connection is searched again (`Router::commit`). A run that still trips
  over its own topology is lost and counts as one that routed nothing (`evaluate`), so the
  search goes on.
- Multi pin nets: Prim order, each new pin to the tree; overlapping pads of one net count as
  one pin. Under a minimum width rule with exempt courtyards the pins that cannot take the
  minimum (`Board::narrow_pin`) join last, so that each ends a branch and the current between
  two other pins never passes a neck.
- Rip-up and reroute of connections near a failed one, via-in-pad as a last resort for
  fan-outs. What gives way is a guess: the connections that pass within a millimetre or so of
  the straight line of the failed one (`Router::blockers`), up to six, whatever comes of it.
  The exact rip-up (`RouterConfig::ripup_cut`) in one of the drafts that negotiate, and in the
  order generations of a draft that negotiated: the failed
  connection looks for its way through everything at the price of a crossing
  (`Router::way_through`, as the open end and the area pass do), and what it runs into gives
  way, nothing else; if it still finds no way, it looks again from there, up to three times.
  The state before is kept and comes back when more connections are open afterwards, or as
  many with the failed one still open (`Router::rip_cut`): a rip-up may move an open
  connection to another place and never adds one. It applies while at most 15 % of the
  connections are open (or eight); beyond that the board has more connections than room and
  the guess is as good and cheaper. The two win on different boards, see "Fewer options" in
  `MILESTONES.md`.

### Negotiated routing

Most runs of the portfolio negotiate (see [Search](#search)): they do not reserve their
space firmly at first, in the spirit of PathFinder (`Router::negotiate`). In the negotiation phase
capacity and planarity are soft: the search may overfill an edge or cross a track of another net,
and pays for it in mm of track. Cross lists and chords stay as they are, a route with a conflict
is an ordinary route in the state, so the search, the via splits and the rip-up need no second
data structure.

- First pass: every connection takes its way in the plain order.
- Then up to N rounds: the connections in a conflict (on an edge that does not pack, or crossing
  another net in a triangle) are ripped up and routed again, one at a time and seeing all the
  others, the worst first. A connection whose conflict has gone by then stays. The prices of a
  conflict rise from round to round, and every edge in a conflict also gets a history price that
  stays, so that the connection with the fewest alternatives ends up keeping the place.
- Any illegal step costs at least the price of a crossing, whatever the overflow: otherwise a
  connection sits on a 0.01 mm overflow for ever instead of taking up the conflict with a
  neighbour.
- A phase ends when no conflict is left, after N rounds, or after five rounds without progress
  (a connection without any legal way, or a board with more connections than room on its layers,
  which no price can settle). What is still in a conflict is then ripped up, worst first, which
  leaves a legal topology. From there on `Router::run` goes on
  as always (via in pad, plane fallback, rip-up passes), with the history as a guide.
- In a conflict only the cheapest slot of an edge goes into the search: its many ways through a
  bundle would use up the expansion limit.
- A crossing that leaves an edge little room pays a small price throughout (`tight`, up to
  3 mm; free from 0.05 mm per gap): tracks take a tight gap only if they must. This is the soft
  form of a larger router margin, which forbids such gaps and loses the connections that need
  them.

Three of four runs of the portfolio negotiate, with 20 rounds (`AUTO_NEGOTIATE`), and the fourth is
a plain one (since 2026-12-21; `GB_AUTO_NEGOTIATE=0`: all plain). The negotiation completes the dense
boards, and because it comes back to a connection it can ask a high price for a via: three times
the one of a plain run (`NEGOTIATED_VIA`), about what a via is worth in the result, where a plain
run at that price leaves many connections open. The plain run takes a fraction of the time and
wins where there are more connections than room on the layers (ULX3S), which no price settles.
A board with soft copper (finishing nets
with shove, see below) does not negotiate, its router cannot (`Router::run`).

Before, a negotiation was a second whole search, taken up only when the plain one had left
connections open.

Vias that a ripped connection leaves behind stay in the mesh as phantom vertices, and the wraps of
the rubber band must keep to their portals after a negotiation: its routes leave more slack in
the portals, where a wrap around a far pivot could swing past a neighbour.

## Importing existing copper

For finishing nets on a routed board (`--scope finish --nets` and `--scope reroute`, shove on by default) the unlocked
tracks and vias of the other nets are no obstacles but part of the topology
(`gummiband-core::import`). `finish_nets` drives it in the route pipeline: when a
connection still finds no way, the nets near its pins give way in growing circles, and the try
with the fewest open connections, then violations is kept. With an open end (`--until-stop`,
MCP `open_end_seconds`, since 2026-11-01) the tries run without it, and the one kept runs again:
the same search first, so the open end goes on from where that try ended; if it ends worse (a
stop during its search part), the try stays. Its connections are those of the nets asked for and
of the nets that gave way; the soft copper shifts aside in its relaxation as in the search.

- Board side: `Board::soften` builds chains from the file's items: a chain is a run of one width
  between two nodes. Nodes are vias, branches, open ends and changes of width; ends in a pad stay
  fixed. Necks below a minimum width rule stay obstacles, a neck may be allowed only where it is.
- Mesh side: every node becomes a vertex (a via in all layer meshes, a branch point in its own
  layer) with the same splits as a placed via. Each chain is walked through its layer mesh into
  crossings and chords, in the order the tracks really have on each edge, and keeps the real
  crossing points. The router sees ordinary segments: capacity, chords and via threading work as
  always, and a new connection threads in between them.
- Geometry: imported tracks start exactly where they are, a routed track goes through portals
  between its real neighbours. Only where it runs into a bend of an imported track (or a new via
  splits a triangle) that stretch becomes the straight chord the topology assumes.
- Relaxation: imported copper sleeps. It wakes when copper that is awake violates its clearance
  and takes its neighbours along in the same way, so the wave ends where there is room. Sleeping
  copper is not written: the file keeps those items byte for byte, and changed ones are replaced
  (`import::soft_changes`). The passes of the open end put soft copper to sleep for themselves,
  also copper that has moved, so at its end the place decides what is written again, not the
  flag (`import::rest_in_place`): a track that lies on its chain, and its chain on it, rests.

## Areas: pours and planes

An area net is a net with a copper zone: a pour on an outer layer or a plane on an inner one.
The zone is an outline with settings; the copper in it, the fill, is what KiCad computes when
it refills, and what the fill joins depends on all other copper on its layer.

**One model, the fill computed.** `gummiband_core::fill::Area` is the outline of one net on one
layer with the settings of its fill (clearance, minimum width, pad connection, thermal gap and
spoke width, priority, island removal). `gummiband_kicad::area::areas` reads every copper zone
of a file into it, with the pads that set their own zone connection and the rule areas that
forbid fill. The fill is never stored and never read from the file as truth: `fill::fill_net`
computes it from the board and the copper the board has at that moment, and every caller asks
again when the copper has changed.

The model works on a raster (cell centres, an exact Euclidean distance transform, 0.04 to
0.05 mm; the step divides the minimum width into an odd number of cells, which makes "narrower
than the minimum width" exact for strips along the axes):

1. the outline, inside the board and its edge clearance, without the outlines of other nets'
   areas that win by priority;
2. without the copper of other nets and holes grown by the clearance, and without the thermal
   gap around the net's own pads that get a relief;
3. without everything narrower than the minimum width (an opening);
4. with the thermal spokes that end in what is left;
5. the pieces, joined with the pads, tracks and vias of the net over all layers into groups.

The area is the group with the most fill among those that join at least two pads; where no
group does, the largest piece, and the result says so (`NetFill::main_pads`). A pin outside the
area is not reached, with a reason (`Reach`: on an island, walled in, no spoke, outside the
outline, no area on its layer). A group with pads outside the area is an island, and for each
the best cell for one via that joins it to the area is looked for: clear of other nets on every
layer, off every hole, in the island on one layer and in the area (or in a piece that one more
via joins to the area) on another, with the most room; or the reason why none exists.
`Options::slack` moves every clearance by a part of a cell; the report runs the model with half
a cell less and half a cell more and lists the pads whose answer changes as doubtful.

`gummiband_app::areas::area_report` turns this into the report of `gummiband areas` and of the
MCP tool `area_report`; both front ends only map their arguments to `AreaOptions`, whose table
`AREA_OPTIONS` the same guard tests hold them to as `OPTIONS` for a route.

**Laying pours.** `gummiband_app::areas::lay_pours` makes the areas of a pour: one net gets the
board outline; several nets share the board by nearest pad (`gummiband_core::region`: a raster
labelled with the net of the nearest pad, a corridor of two cells between two nets, the pieces
traced into outlines with their staircase corners cut, a region enclosed by another cut in as a
hole through a slit, and no region for a pad alone among the pads of another net).
`stitch_islands` sets one via per island at the model's site and runs the model again on the
board with those vias until no island has a site left; `stitch_pads` sets a via in a pad that
holds one, only where asked for. The MCP tool `ground_pour` writes the result (the zones with
the fill rules given, the vias locked) and reports what stays unreached on the board as
written; the report option `pour` lays the same areas without writing anything.

**What the router does with a pour today.** A `gb:` zone (the pours of `power_copper`) is
copper of its net like a large pad: other nets keep out, the pads under one pour count as
connected, and a connection that reaches the pour ends where it enters it (`End::Area` in
`route.rs`), not at a pad under the pour across its holes. Other zones on routing layers are
not obstacles: KiCad's fill gives way to the tracks. Planes on plane layers are reached by a
via into the outline. The router does not yet use the fill model while it searches; that, and
counting a pad the model leaves unreached as open, are the next stages. Until then the last
check on the copper (`legal::pours`) gives the model's second opinion on the finished result:
for every net with a `gb:` pour it fills the pours on the copper as routed and names the pads
that lie on a pour by its outline but do not hang on the body of its fill ("the pour of GND
does not reach pads ..., judged by the fill model"). The sentence goes to the console, into
`pours` of the JSON report and into the notes of the MCP tool `route`; the count of routed
connections stays as the router has it.

**Area nets in a route (option `areas`).** With `areas tracks`, the default, a net with a
zone on a routed layer is laid as tracks like any net. With `areas fill` the app builds a
`fill::AreaPlan` when it loads the board (`gummiband_app::areas::route_plan`): the areas of the
file, the pours named by the option `pour` as `lay_pours` would lay them, the settings of the
model, and the nets the fill connects (those with an area that is not a `gb:` pour on a routed
layer). The plan rides on the board (`Board::areas`), and everything that treats such a net
differently asks it. With no plan on the board nothing in the router changes, which is what
keeps the route hashes of `areas tracks`.

`Router::plan` gives the area nets no connections, so the first pass (`Router::run`) lays the
other nets alone. Then `Router::area_pass` runs, once per candidate of the search: the model
fills the areas on the copper of the candidate (`fill::goals`: after a short relaxation, on a
raster of a third of the minimum width, with half a cell of reserve on every clearance, so
that a strip of fill the search counts on is still there on the finished copper), and every
group of pads the fill does not reach becomes one connection with the goal `Goal::Area`. The
goal is copper of the net that hangs together with its area, on whatever layer
(`fill::AreaGoal`): the search ends where it enters a free triangle at a spot of the fill at
least half the minimum width inside (`inside`), on a pad that hangs on the area (by the
model, or through a connection laid: `Router::area_joined`), or on a via whose landing lies in
the fill on another layer (`lands`; an inner plane is such a layer). A via is only a change
of layer: where its landing is not in the fill, the search goes on from it. What finds no way
gets a via in its pad as a second chance and then a rip-up: the connections in its way give
way, the pad goes first, they are laid again, the model runs again, and a connection whose
end the new fill no longer holds is laid again as well. What is in the way of a pad is found
by letting its connection look for a way through whatever lies there
(`Router::area_blockers` with `Router::way_through`): a way into an area has no straight line
to guess from, as the rip-up of the first pass does, and what shuts a pad off from the area
often lies millimetres from it. A net
whose area has no fill at all is joined by tracks. What the fill joins stays in the count of
connections (`Router::area_base`), so that rules on a share of them (the second, negotiating
search at 15 % open) mean the same as with tracks.

While the first pass runs, the pads of the area nets count as waiting
(`Router::area_pads_wait`): a track of another net that passes right next to one pays
`RouterConfig::area_escape` (2 mm of track; `GB_AREA_ESCAPE`), the escape price that
`escape_penalty` knows for pads with an unrouted connection. It reserves nothing and takes no
capacity; it only makes the way around the pad the cheaper one where there is one, so that
the fill, or the pad's own piece of copper, finds the pad open.

An island of fill that holds pads and has a spot for one via (`fill::Island::via`, with
`fill::SITE_ROOM` to spare) gets no connection in that pass when the plan says `stitch` (the
option `area_stitch`): `gummiband_app::areas::stitch_route` sets that via on the finished
copper, where the model finds the spot, as `ground_pour` does for a pour that is laid. The
search judges each net without its own copper of this pass (`fill::goals` with `bare`): a pad
that hangs on the area only through a connection must not count as held by the area once that
connection is taken out again.

The last check (`legal::enforce`) runs the model once on the finished copper and takes a
track end or a via in the fill of its net's area as held. It counts these nets by the fill
(`legal::count_areas`): a group of pads that neither the fill nor copper joins to the area is
one open connection, in the count of the route and in its list of unrouted connections, one
less where the area itself holds no pad (as KiCad's ratsnest counts); a connection the search
gave up whose pad the fill joins after all is not open.

The search joins a pad to the fill as its model has it on the copper of the search (a short
relaxation, a coarse raster). The copper that is written differs: tracks spread and parts
shift, and a piece of fill that hung on the area can end as an island. The last check then
takes back the track that ends in it. So after the check what it found open of these nets is
laid again (`repair_areas` in `gummiband-app/src/route.rs`): the finished copper becomes kept
copper of a board (`fill::with_copper`), and the open connections are laid on it with a small
search as `scope` finish lays single nets, nothing else moving. The result is kept when fewer
connections are open with it, or as many with fewer clearance violations, and
`Routed::area_repair` says what was open and what is left (`GB_NO_AREA_REPAIR` switches the
step off). It cannot help a pad that only gets out when its neighbours move; letting whole
nets around the pad give way was tried on Corne and cost more connections than it joined.

What is still open then is not chased pad by pad. One rule holds for every board: `areas` fill
never ends with fewer connections than `areas` tracks. Where the route with the fill leaves
any connection open, of a net left to its fill or of another net, the board is routed a second
time with every net as tracks (`area_fallback` in `gummiband-app/src/route.rs`; the areas stay
areas of the board), and the better of the two routes is the result: fewer connections open,
or as many with fewer clearance violations, and a tie keeps the fill. `Routed::area_fallback`
names what was open and gives both pairs of numbers. The price is the time of the second
route, paid only where the fill left something open (`GB_NO_AREA_FALLBACK` switches the step
off, for measurements of the fill alone).

After the route `Routed::areas` holds
the report of the model per net on the finished copper (`fill::with_copper` puts a geometry
on the board as obstacles).

**Validation.** The model was held against KiCad's fill of the planes of the LED controller
(0.08 % of the area differs, the same pads are touched by both) and against KiCad 10 on routed
bench boards with a pour; `bench/areas-kicad.sh` holds the commands and `bench/README.md` says
how to read its table and what KiCad said. Where the two disagreed the model follows KiCad: a
cell centre at just the clearance is fill (a strip of the minimum width passes), a thermal
spoke is laid and tested as KiCad lays it (also against the spokes of other pads), and the
pieces of a zone in which no piece holds anything stay. Five small boards in
`bench/boards/areas` hold one situation each (strips of fill of six widths, two islands with
strips that hold nothing, two pour nets on two halves, an area far from its pins, a split
plane), and `bench/boards/areas/kicad` holds four routed boards as KiCad got them;
`crates/gummiband-app/tests/area_boards.rs` pins what the model says about them, which on the
latter is KiCad's answer.

The cells of the area (`NetFill::of_area`) are told by the pieces as `fill_net` labels them,
before the pieces that hold nothing are taken out of the fill: `AreaGoal` and through it the
last check (`Board::area_fill_at`) read that mask. Labelling the fill a second time after
pieces went gives other numbers, and a track end or a via in the fill was then not held.

## Geometry

1. Portals on every crossed edge (room for the neighbours and the edge end clearances) and the
   funnel algorithm give a first taut polyline. It runs from pin to pin, or to a via; at a pad
   with exits (`exit.rs`) from the exit point, which is a fixed end like a pin for every step
   below.
   By default (`Router::disc_path`; `GB_NO_DISC` keeps the funnel line) the first polyline is replaced by a band that
   is constructed from the topology alone. Every vertex at an end of an edge the track crosses
   is a disc on the side the track passes it; its radius is what the copper at the vertex asks
   for, counted squarely, plus the gaps of the tracks that lie between the track and the vertex
   on that edge (the largest over the edges of the vertex). The funnel through the portals
   those radii leave says which discs the string bends around and in which order; then the
   disc the string violates most is wrapped and a wrap it has lifted off is dropped, until it
   keeps them all. Two discs with less room between their vertices than they take give way in
   proportion, and the check reports what is missing. No share of the slack of an edge enters,
   so two tracks around the same vertices get radii that differ by their gap: parallel lines
   and concentric arcs, each track built without looking at another. The relaxation runs
   after it as before. Measured with `examples/band_stage.rs` (construction alone, quick
   settings, seed 1): spots of the own check 57 to 9 on bga_dense, 70 to 39 on bus, 19 to 4 on
   medium, 88 to 41 on parts_hard, with one crossing of two bands left on bus and on
   parts_hard; the full pipeline ends clean on six boards either way, with 1 to 2.5 % less
   length.
2. Elastic optimizer (`relax`): every track is a chain of points under tension, obstacles,
   vias and other tracks push with their clearance, vias move as well and drag their tracks.
   All tracks relax in parallel (Jacobi rounds); the last quarter resolves clearances only.
   Every tenth round the chains get new points at an even spacing, and there a fold goes: a
   point that the pushes moved past its neighbour, so that the chain turns back by more than 90
   degrees. Every such point is dropped; the tracks and the fixed copper answer in the rounds
   that follow. The GPU rounds take their tracks from the same step.
   Experimental: with the `gpu` cargo feature and `GB_GPU=1` the rounds before the last quarter
   run as a compute shader (`relax_gpu.rs`, `relax_gpu.wgsl`, wgpu on Metal), see M4b in
   `MILESTONES.md`.
3. Taut pass: straight shortcuts wherever they keep all clearances (removes the waves).
4. Fillets: every corner is rounded with the largest arc that keeps all clearances; the output
   uses real KiCad arcs.
5. Arcs around pivots (`relax::pivot_pass`, `pivot.rs`; `GB_PIVOT_ARCS=0`: off): the shortcuts
   leave a corner every 40 to 100 µm where a track turns around a pad corner or a via, and each
   gets its own small arc. Once, on the finished copper and before the widths are fitted, every
   track is built again from the corners it has (the ends of its lines and, for an arc, the
   point where its tangents meet): one arc per thing it bends around (a vertex of an obstacle,
   a rounded pad corner as one circle, the outline, a via), with the radius of what lies
   between (the pivot, its clearance, and for every track further in its width and the
   clearance to the next), and tangent lines. Every line and every chord of an arc passes the
   clearance test of the shortcuts; a wrap that fails is taken out alone, and a corner that
   had an arc keeps it. A track takes the new form only where that is fewer pieces under 50 µm,
   or as many and fewer elements. The check has the last word twice. In the pass: of two nets
   with more findings between them than before, the changed tracks next to those findings go
   back to the copper they had, then all their tracks, then the whole board. At the end of the
   pipeline: the steps after the pass (fitted widths, preferred width, the zip of the pairs,
   the taper, straight pad exits) start from other copper than without it, so `route_fixed`
   finishes the copper without the arcs as well wherever the end with them has a finding left,
   and if that end has fewer clearance findings, fewer spots or fewer width findings, it is the
   one that stays and gets the pass last, where nothing follows it.
6. Clearance check in the core; for the nets with such a rule the pieces below the minimum out
   of exempt courtyards (`width`) and the widest way through their copper between the pins that
   can take the minimum (`current` where it carries less: copper by layer and thickness, a layer
   change by the barrels of all vias that join the same copper, `Board::current_width`,
   `Board::via_current_width`); the KiCad DRC is the final judge in the benchmark.
7. Optional, `--angles 45` (`octo.rs`): the finished tracks become conventional 45 degree
   routing. Per track a greedy walk along its path: the farthest point reachable with two legs on
   the grid (or a Z of three), else a staircase or the old piece; then 45 degree chamfers on the
   90 and 135 degree corners. Every leg is tested with the clearance rules of `check` against the
   current copper, with its own width (the old width, a neck only where the router had one), so
   no violation is added. Four passes over all tracks, because a tight bundle only gets room from
   the outside in. Vias and track ends stay. `octilinear_copper` runs the same step on the
   copper of a routed file (`gummiband angles45`): `Board::soften` cuts the unlocked tracks into
   runs between vias, branches and pads, each run is one track, and `soft_changes` names the
   file items to replace; runs that did not change stay in the file.

### Copper areas after the route

`fill.rs` is a model of how KiCad fills a zone: a raster over the board, the clearances of the
copper of other nets, thermal spokes, the minimum width, and the pieces that are left. `ground.rs`
counts those pieces for a pour of one net over the whole board: how many there are on a layer,
which share of the fill the largest holds, and how many pads of the net sit on another piece. A
ground area works where it is one piece under the tracks, so this is the number to hold a route
against; `cargo run --release --example ground BOARD.kicad_pcb [NET]` prints it for a routed
file. It is a measurement: no step of the route reads it yet.

## Moving parts with the copper

`follow::follow_steps` moves parts from one set of footprint offsets to another in steps no
longer than the smallest clearance (0.02 to 0.1 mm), so that no pad can pass a track within one
step. Per step: `follow_parts` takes the track ends and vias on moved pads along (spread over
the first millimetre of the track, so it does not kink), `wake_near` wakes the sleeping copper of
other nets that the moved pads now come too close to, and `relax` lets it give way; the
relaxation wakes what that copper touches in turn. A step that leaves a clearance spot of a net
pair that had none within reach, or a worse one (`is_new`), a courtyard that runs into another part or leaves the board, ends the move at the
last clean step. Copper that stays asleep keeps its exact shape. `move_with_copper` runs this on
the soft copper of a routed file (`gummiband move-part`, MCP `move_part`).

## Parts as floes

Under `--move-parts` the parts that may move lie on the board like floes on water, and the routed
copper moves them (`gummiband_core::floes`). A floe is one movable part, or a block (a KiCad
group) that moves as a whole. Three forces act on it, all read from the copper as it lies:

- **Press.** A clearance problem pushes the floes within 1 mm away from it, and so does the pin
  of an open connection (its own part stays, the neighbours make room). A problem between two
  pads of one part, or between a pad and the track on the pad next to it, moves with the part
  and pushes nothing (`own_affair`).
- **Wrap.** A track of another net that bends around a pad of the floe presses on it with the
  turning vector of the bend (the unit vector out minus the unit vector in).
- **Pull.** A track that ends on a pad of the floe pulls it along the direction in which it
  leaves the pad.

Wrap and pull together are the exact gradient of the track length by the offset of the part, so
a floe that follows them makes the copper shorter. `targets` turns the forces into offsets: a
step per round, limited to `--move-reach` (2 mm by default) from the place in the file, and a
floe whose courtyard would run into a movable neighbour shoves it along, down a chain (`shove`);
a fixed part ends the chain.

`floes::drift` then takes the floes there in steps no longer than the smallest clearance (0.02
to 0.1 mm). Per step `follow_parts` takes the track ends and vias on moved pads along and `relax`
lets the rest give way, with the topology kept. A step is judged by the check: a clearance
problem that was not there, one that got worse or fell into more pieces, or a net whose copper
came apart (`legal::open_in_copper`), and the step is taken back. Then the floes next to the
problem answer for it. The floe on the far side of the squeezed copper is shoved along through
it, up to three floes in a row (it goes first for one step, the floe that came waits); only
where nothing can be shoved does the floe that made the problem stop for good, and the others
go on. A problem that no floe made alone stops the floes within 5 mm, the second time those
within 15 mm. A courtyard that would run into a part or leave the board stops its own floe.
Copper farther than 5 mm from every moving floe and every spot sleeps, so a step is not judged
on what settles a few micrometres differently at the other end of the board.

Two stages use this:

1. **Drift, inside the search** (`drift_with_bands`, only with `--drift`). After the geometry
   stage has chosen its winner and before the finishing steps, wrap and pull move the parts in
   up to `GB_FLOE_ROUNDS` rounds (more with a reach of more than 3 mm); a round counts if it leaves no more findings and shorter
   copper, and the rounds end when one gains less than 1 % (`GB_FLOE_GAIN`; with a reach of more than 2 mm less in proportion, 0.1 % at 20 mm, so that a long reach is used). The winner is then finished on the
   board with the parts where they drifted. This has to come before the finishing steps: the
   finished copper (arcs around pivots, fitted widths, tapers, closed up pairs) is no fixed
   point of the relaxation, and relaxing it again without moving anything already makes new
   findings (Duo: 6 to 12), so no step on it could be judged. The runners-up are finished on
   the placement of the search and compared with the drifted winner as before. An open ended
   run does without the drift: its alternatives have to lie on the same parts as its result.
2. **Rounds for room, after the search** (`place_and_route`). The problems and open pins of the
   finished result press, in up to `GB_PLACE_ROUNDS` rounds. A round that solves nothing may
   route the board anew on the shifted parts (`GB_PLACE_SEARCHES` times, and only with at most
   20 problems and 400 connections); after that the spots press twice as hard, once. After a
   round the pairs of `--pairs pull` close up again (`pairs::zip`), because the relaxation of
   the steps draws every track taut on its own.

Measured on 2026-11-27 (`--runs 4 --generations 1 --geometry-generations 1 --seed 1`, 4 threads,
Gummiband's own check; see `docs/MILESTONES.md` for the table): the drift makes the copper 4 to
15 % shorter with the same or fewer problem spots, and at these small settings the route takes
about three times as long, because every step relaxes and checks the copper around the moving
parts.

## Differential pairs

With `--pairs band` (`gummiband_core::pairs`, experimental, off by default) a pair is routed as one wide
track and split afterwards.

1. Merge: the two nets become one net whose track is as wide as both tracks and their gap, with a
   via that holds both vias of the pair. The pads of an end merge into one pin (their hull, if it
   keeps its distance from foreign copper). A pair has one wide track, between its two ends
   farthest apart; other pins get single tracks in the last pass. Breakout zones (experimental,
   `--breakouts`): the wide track of an end starts at a point just outside the pads and outside
   the part, towards the other end (else on the other side), where the hull of the pads and the
   end of the wide track keeps its distance from foreign copper. That hull is the pin, so nothing else runs
   where the two tracks go to the pads, and the pads themselves block the wide track, so it
   cannot run over them. An end on a part with more pins of the pair (a USB-C socket) stays at
   its pads.
2. The normal search and geometry steps route that net. With `--angles 45` the wide tracks go
   onto the grid here, in one `octo` run with all other tracks (each wide track a little wider,
   so that the mitred outer corner of its two tracks fits); the first and last `max(1, 3 w)` mm
   of every wide track are held (`octo::octilinear_only` with a `hold` per element), because the
   split decides there how the tracks leave the pads and where the vias go.
3. Split: the centre line is offset to both sides, arcs stay arcs, folds on the inner side of tight
   bends are cut out. The tracks leave the pads straight and join the curves past the pad tips.
   Where the pads lie farther apart than the pair (an edge connector, a BGA), each track first
   steps over towards its partner within its pad (`pairs::pad_step`), so that the two run out at
   the pair's gap: at the pitch of the pads KiCad takes them as coupled at a gap out of range.
   After the 45 degree step the outer side of a corner of at most 45 degrees is mitred, so both
   tracks stay on the grid, and the side of the pads the band leaves to is judged 1 mm along it.
   At a breakout the band may leave its start in any direction: the tracks go straight out of
   the pads towards it, and which of them takes which side of the band is what keeps the links
   (to a point 1 mm along the band) from crossing; where both sides would do, the one that spares
   the pair a change of sides, else the shorter.
4. Polarity: vias side by side change the sides of the two tracks where the band turns back and
   keep them where it goes on; vias in line the other way round, but there the far via's track
   passes the near via, which takes room. So all vias of a pair stand side by side where that
   gives the polarity the pads ask for (the P pad on the same or on different sides at the two
   ends), else one joint gets its vias in line, where the legs are longest and best where the
   band goes on (`pairs::side_changes`). A crossed pair without a via keeps its sides to the
   far end, where the tracks would cross before the pads: the repair takes them back by 3 mm at
   least (`CROSS_CUT`) and the router joins them to their pads.
   Via pairs (experimental, `--via-pairs`): after the search a trial split tells which joints get
   their vias side by side (`pairs::pair_vias`; not where the band turns nearly square). Each
   such via of the wide track becomes a via pair (`Via::half`): a capsule along the line of the
   two vias, `diameter` the circle around it. The check (`check.rs`) and the relaxation
   (`relax.rs`: forces from the nearest points of the line, the line turned each round across
   the bisector of the two tracks that end on it, `realize::pair_half`) see the capsule, and the
   relaxation then runs once more for these wide tracks, the rest waking where they come too
   close. The split takes the change of sides at a via pair that turns back (there side by side
   is the change) and avoids the others, and leads the tracks to their vias within the capsule.
5. Repair: clearance problems within 6 mm of an end take the tracks and vias away up to the last
   problem; the normal router connects pad and track end. If that finds no way, or only one more
   than three times as long as the straight line plus 3 mm (it would set the aim of its length
   group), the pair is given
   up and its nets are routed as single tracks (reported as such); only if they find no way
   either do the ends that found no way keep the two tracks they had (a crossed pair never
   keeps its crossed tracks, it stays open). Repaired ends that cross each other on their way to
   the pads give the pair up as well.
6. Last pass: what is still open is routed around everything as single tracks. Copper of a pair
   net that no pad of its net holds any more (a wide track repaired at both ends) is a pin of its
   net there, else the tracks of its pins without partner, joined among themselves, would leave
   the net looking done. A pair with pins
   without partner (the second pads of a USB-C socket) whose single tracks this pass joins with
   new clearance problems (along the pair, onto its partner) gives up its wide track as well,
   once; only if its single tracks then find no way does it keep the tracks of the pass.
7. Tuning: the shorter track of a path gets 45 degree bumps on its outer side, where they fit,
   down to `--pair-skew` or a `skew` rule. A bump is a point without a flat top: KiCad's DRC
   takes a top parallel to the other track as coupled at a wider gap (`diff_pair_gap`), the two
   slopes only count as uncoupled length.

Width, gap and via gap per layer come from `diff_pair_gap` and `track_width` rules in the
`.kicad_dru`, then the net class. `--pair-zdiff` sets the width per layer from the stackup with the
IPC-2141 formulas (microstrip outside, symmetric stripline inside); the report gives the estimate.
A pair is merged only if a `diff_pair_gap` rule or a net class of its own marks it as a pair
(`Board::coupled_pairs`; `--pair-all` merges every pair recognised by name).

## Length rules and tuning

`gummiband-kicad::dru::match_rules` reads the `length`, `skew`, `diff_pair_uncoupled` and
`diff_pair_gap` constraints as KiCad groups them: per net and kind the last rule whose condition
holds wins (`Board::match_rules`). `matching.rs` measures as KiCad's DRC does
(`LENGTH_DELAY_CALCULATION`, `DRC_TEST_PROVIDER_MATCHED_LENGTH`,
`DRC_TEST_PROVIDER_DIFF_PAIR_COUPLING`): tracks joined into runs where exactly two ends meet, the
part inside a via (and inside a pad, for runs ending in its centre) straightened, vias over the
layers they really connect with the stackup distance (outer copper in full, inner copper half;
an SMD pad the via touches counts as one of them, even with the via's centre off the pad),
pad-to-die lengths; skew against the longest net of a group; coupling of exactly parallel lines
(within KiCad's int32 tolerance) and of arcs about nearly the same centre, if nothing lies between
and the gap fits the rule. Tracks of tuning patterns stay out of the coupling, as in KiCad.

Before that, still inside the geometry step, `tune::make_room` makes room: `room_wanted` gives
every net (with `--pairs band` every pair band, keyed by its P net) that is too short an extra width
of twice the bump height its missing length needs, from the gain of one bump per `4r` of line
(`2h + (2 pi - 8) r`), clamped to `[2r, amplitude]`. `push_aside` widens these tracks in steps of
0.15 mm with `relax` (no tension, vias fixed, only the widened tracks and what they touch awake),
keeps the old width as necks at the ends, near pads and zones and at spots that already had a
violation, then pulls the moved tracks taut and restores the widths. `make_room_judged` keeps the
result only if the judge (the router's clearance check, with `--pairs band` on the split geometry)
finds no spot that was not there before; otherwise it bisects the set and pushes the halves on
top of what was accepted, at most 12 pushes. In `pairs.rs` this runs on the merged board, before
the split.

The search already looks ahead to the tuning: `RunStats::cost` adds 0.5 per mm of
`skew_need`, the mm the nets of each skew rule lack to the longest net of the rule beyond the
allowed skew (`GB_SKEW_WEIGHT` sets the weight). One net the long way round would make the
whole group meander towards it.

`tune.rs` runs after the routing (and after the 45 degree step) when the board has such rules.
It computes an aim per net (length window first, then the skew groups against their longest
net), then places meanders: per straight line of the track, and per run of lines and arcs
that stays within 0.1 mm of its chord (the router leaves few long straight lines; the run becomes
its chord, checked against all foreign copper, and the gain counts what the chord takes off; not
with `--angles 45`, whose chords would leave the grid), slots of `4r` along the line
(`2r` = track width plus the leg spacing), per slot the side and the highest bump that keeps the
clearance to all foreign copper and the edge (bisection on the height), then one common cap on
the heights, found by bisection, so that the gain matches the need; below the gain of one low
bump, a single bump with a smaller radius. A pair whose two nets both need length is tuned on
the lines where its two tracks run side by side: the bumps are planned for the centre line with
the width of the whole band, and both tracks are its offsets, so both gain about the same (the
plan is lowered until neither net gets past its `ceiling`: window max, longest net of its
group). The meander becomes a track of its own (the original track is split around it) and a
`tune::Pattern`, which the writer turns into a KiCad `tuning_pattern` group (base line, target,
settings, members).

## Search

The search has two halves: whole drafts of the board, and then a local search that only ever lays a
few connections again (`route_fixed`).

**Drafts.** A portfolio of router runs (different orders, fan-outs first or last, via prices, most
of them negotiating) runs on all cores. While connections are open, up to
`--generations` rounds mutate the order of the best one (failed connections move forward, a few
random moves) and route whole boards again; a round without a further connection is the last. The best four
(`GB_FINALISTS`) keep their router: each gets the via pass on it, its geometry is relaxed and
checked, and the one with the fewest violations wins. Without a local search (`--preset draft`) the
runners-up are finished as well, and the best finished result counts.

**Local search** (`improve.rs`). It goes on from the router state of the winner and keeps the relaxed
geometry next to it, with the segment of each track and the site of each via. A move clones the
router (the lists per edge and triangle are shared until one is written, `cow::CowVec`, so a copy is
cheap), rips up a few connections around one spot (with those that share a via), routes them in a
random order at a varied via cost, and takes over from the parent what is still there, asleep;
only the new copper starts awake, and the relaxation wakes what it touches. This costs about 1/20
of a full evaluation.

- A generation is 24 moves (`GB_OPEN_POP`), whatever the size of the portfolio, spread over the
  cores. Many come to nothing within milliseconds (the connections find their old ways again).
- **All winners count** (`improve::merge_wins`). Every move that beats the parent does so in its own
  corner of the board. The best one stays; the moves of the others that changed other connections
  are made once more on its topology, which takes a few milliseconds each, and all of the new
  copper is relaxed at once, in the time of one move. If that is no better, the better half of the
  moves has a try, and so on. So many regions of the board improve at the same time.
- **Moves go where they pay** (`improve::Focus`). A spot, an open connection or a routed one that
  many moves failed at is drawn less often, and comes back slowly or when something changes
  there. Without this more than half of the time could go into one hopeless spot.
- `--geometry-generations` sets the rounds: each is a fixed number of moves per connection of the
  board (`GB_LOCAL_WORK`), so the result does not depend on the machine or its number of cores.
- `--until-stop` and `--open-end-seconds` add an open end: the same search simply goes on.

A board with areas (`--areas fill`) does without the local search: the fill is no part of the
topology, and a moved track can cut a pad off from it unseen. Such a board gets a
generation of the order search for every round instead, the polish and the finished runners-up.

The local search replaces the geometry generations (2026-12-21), which routed the whole board again
for every candidate and kept one of them: most of the time of a run for hardly any change.

Every 24 generations and at the end of the rounds the whole board is relaxed again, tension first,
which also tightens what has been asleep. After 24 generations without a noticeable gain a side
branch starts from the result with a bold change, from a handful of connections around a spot up to
a quarter of the board with every branch that failed, that may be worse, gets a third of the moves
for 32 generations and replaces the result if it beats it. A gain means more connections, fewer
violations or shorts, or 0.2 % less via and length cost.

While connections are open, half of the moves aim at one of them instead of at a spot:

1. The connection looks for its way as in a negotiation (`Router::way_through`, on a copy of the
   router): it may run through tracks and overfull edges at a price, which the move varies. Only an
   edge with no room for it even when empty stays closed. What it ran into is what really blocks
   it: the tracks it crosses, what lies on the edges that overflow, the vias at those edges and
   what passes its own vias, on every layer. `Router::blockers` can only guess this from the
   straight line, and a spot at a pin of the connection did not even take the connection itself.
2. These connections go, with those that share a via and a few more around the way.
3. The open connection is laid first, at its own via cost, between 0.1 and 1 of the normal one: the
   last connections often need a change of layer that the normal price talks them out of. The
   others follow at a varied via cost, then at the normal one. Where it finds no way at all, for
   instance from a pad in a pocket, a via in the pad helps, the last resort of a run.
4. A connection that lost its way in this clears its own in the same way (`clear_ways`), as long as
   the chain of the move lasts, and never at the expense of one that already cleared its way.

A side branch aims at open connections too, in four of five bold moves; the others take out a whole
area as before. With every branch that failed the moves get bolder: more goes around the way, it
costs less to run into something, the chain gets longer. So far a mutant could not lose a
connection even in a side branch, because a lost connection was also a net in one more piece.
`Router::net_splits` counts the pieces no open connection accounts for, so that a split stays
forbidden and a lost connection does not.

A mutant with one more connection that does not beat the result, because of its shorts, starts a
side branch of its own at once, if it is better than the one running, and a branch lives on as
long as it gains. Two in five spots go to a short while there are any.

The start of the relaxation decides most of this. On Corne only 3 of 84 mutants with one more
connection beat the result, the others brought 4 to 20 shorts, because a track that starts on the
wrong side of a neighbour stays there. The realization places tracks by the topology, the
neighbours asleep lie where the relaxation left them, so a new track now starts between its
neighbours as they really are (`Router::threaded`: on every edge between the real crossings of its
neighbours, a taut polyline through those portals), with the vias at their real places. And the
site of a new via can lie behind a track that has moved over it since: its track then crosses that
track an odd number of times, which no push undoes, so the via goes along its track past the
crossing if that leaves fewer such crossings on all its tracks (`place_new_vias`). A via in the
plane of its net does not go where it would leave that plane: a connection can count as made
through the plane at that via, and outside it KiCad sees the connection open and the via dangling
(`GB_PLANE_HOLD=0` lets it go, as before 2026-11-01).

Three ideas of the night series of 2026-11-01 run by default, combination A (`improve::Ideas`,
`docs/MILESTONES.md`), in the local search as in its open end: the via price of a move reaches up to what a via is worth in the cost of the
result and is drawn by what has won on this board so far (`GB_BANDIT`, Thompson sampling); a quarter
of the moves aims at an expensive routed connection (`GB_AIM_COST`, the share); and a mutant that
cannot beat its parent is dropped before its relaxation (`GB_PRUNE`). Against the open end without
them the cost after 20 minutes fell by 12 % on the LED controller and 15 % on Arty (median of 4 and 3
seeds), with fewer vias and a little more length. `GB_BANDIT=0`, `GB_AIM_COST=0` and `GB_PRUNE=0`
switch them off. The bold moves that start a side
branch are not pruned: they may start worse than their parent on purpose. Pruned as well, nearly every
start on a board without clearance spots came to nothing, and the level climbed by one per
generation up to "converged" (they are left out since 2026-11-02).

The local search does not count violations but spots: all violations of one pair of nets within 2 mm
are one spot (`check::spots`), because the check reports every short piece of track, so that one
curve around a pad can make twenty out of one problem. A spot weighs 300 and up to 1000 more for
what is missing, full at 0.03 mm, so a spot that gets better counts before it is gone. A short weighs
5000 on top. Before every tightening a pass works on the spots: the tracks there stay at their
neck width for 1 mm around the spot, where the rules allow it, and only those nets move.

In the local search a connection may end on a track of its net, also a plane fan-out (`End::Tap`):
right after crossing an edge next to such a track the search is done, if that track is not on its
own side of the gap. Before, it could only end on a pad or a via, so a connection to the same place
ran the whole way next to the first one. The end stays on that segment: in the relaxation it slides
along it to where its way is shortest, and whatever rips up a segment rips up what ends on it. Two
fan-outs that end on each other reach no plane, `Router::net_pieces` counts that. The drafts
have no taps. A via weighs 20 mm of track in the local search, half of its weight in the
search before, or the taps pay for fewer vias with long ways; `--open-via-cost` sets that price.

The open end has converged when even bold changes do not help: `TOP_LEVEL` side branches in a row
have failed, each bolder than the last. One more connection or fewer spots start that over, a gain
in vias or length only holds it, because those can go on falling for hours. It has no count of
generations. Meanwhile a front keeps the results at the level of the best one that no other beats
in both vias and length; they are finished like the best one and written next to the output, for
the user to choose, because the cost weighs vias against length once and for all.

`--air` then relaxes the whole board without tension and with a larger margin. Where that leaves
new violations, the nets involved go back to the normal margin. These passes and the open end
also let the board edge push vias and keep a via in the plane it reaches (`RelaxConfig::via_edge`).

`--prefer-width` runs at the very end, on the best result, because the topology keeps counting
with the narrow tracks. First the tracks push as if they had the target width, without tension,
so that neighbours and vias give way in chains. A spot that has no room for that becomes a neck of
1.2 mm at the old width, and the pushing goes on, for a few rounds; one tight spot must not cost a
track its whole length. After that `relax::prefer_width` lets every piece of track grow in steps of
0.025 mm, round by round so that a bundle shares its room, drops wider stretches under 1.5 mm and
ramps every change of width by one step per piece.

The last step tapers (`improve::taper_spots`, on by default since 2026-11-01, `GB_TAPER=0`
switches it off): a spot that misses its clearance by at most 50 µm gets the nearest line or arc
of a net whose class has a minimum width rule narrower as a whole, so that its edge moves back by
the deficit and 2 µm, never below the minimum. The width goes to point zones in the middle of its
pieces and of its chord, as `relax::prefer_width` sets them: the file has one width per arc, and a
zone around the spot would also reach a neck next to it and make it as wide as the taper. Three
rounds; the result counts only with fewer violations.

## Local patterns

`gummiband_core::patterns` finds, once per board and from the pins alone, the situations a
person routes by habit: rows of pins of one part at a regular pitch (with the side tracks leave
to), pad grids of at least 3 x 3 (BGA), decoupling capacitors (a two pin part next to a pin of a
larger part, on the supply net they share, its other pin on a plane or a net with many pins),
pins of a plane net close enough to reach the plane through one via, and buses between two pin
rows. `gummiband info`, `route --report` and the MCP tool `board_patterns` list them.

The via sites use the ball fields of `patterns::grids` always, without a hint: the SMD pads of a
part with a neighbour one pitch away along both axes of a square lattice, at least 3 lines each
way. Unlike the pad grids above this takes fields of short rows (a DDR package: two blocks of 3
columns) and leaves out the pads off the lattice (support balls, a thermal pad).

Whether a ball field can be left at all is arithmetic before any search
(`patterns::escape_warnings`, a warning line in `info`, `route` and `load_board`): an inner ball
leaves between two balls on its own layer (the gap must hold a track and two clearances), through
a via between four balls (the diagonal room must hold a via and two clearances) or through a via
in its pad. Where the rules of the narrowest class on the field allow neither of the first two,
the line says so and names the clearance, track or via that would fit, and the mildest fab step
of `patterns::FAB_STEPS` at which the field can be left.

`route --field-rules` routes such a field at that step, and only the field
(`patterns::field_rules`): a `RuleArea` of the board, a rectangle one pitch around the balls with
a clearance and a via of its own. Rules that hold in a place are the same thing wherever they
come from: the areas of the option, a named rule area of the file with a rule
`A.intersectsArea('name')`, and the courtyard rules (`A.intersectsCourtyard('U4')` with a
clearance, a via diameter and a hole size). The board answers for a place
(`Board::clearance_at`, `Board::via_at`), and between two pieces of copper the larger clearance
holds, so a rule counts where both lie in its place: KiCad lets it count where one of them does,
which is never stricter. The pads in such a place ask only its clearance
(`Board::settle_courtyard_rules`), the search takes the clearance of a track per mesh edge
(`Router::c_on`) and the size and clearance of a via from its site (`Router::via_size_at`), and
the via sites of a place are kept by the room of its via. The passages, the spreading and the
check knew the courtyard clearance before and take the areas the same way. The writer puts the
areas of the option into the board as rule areas that forbid nothing and their rules into the
`.kicad_dru` next to it (`dru::with_area_rules`), so that KiCad's DRC counts as the router does.
The track width stays that of the class. `GB_LOCAL_RULES=0` leaves the rules of places to the
check alone, as before.

A pattern is only a hint to the search, never fixed copper: what does not fit a board costs at
most the run that tried it, and nothing is ever given up for it. `route --patterns` switches the
hints on, all off by default (and then byte for byte the same as without them):

- `decaps`: the connection between a capacitor and its IC pin goes first, while the room at the
  pin is free (`Router::plan`).
- `shares`: a pin of a plane net connects to its neighbour or its capacitor (the leader, which
  fans out) instead of taking a via of its own. A connection that takes a via or a detour
  for that falls back to a fan-out of its own (`Router::detour_bridge`).
- `rows`: a move of the open end (`improve::row_move`, 15 % of the moves) takes the connections
  of one pin row out and lays them again in the order of their pins, from one end, the other,
  the middle out or the ends in.
- `pairs`: the connections of differential pairs (as two nets, or as the one wide net of
  `--pairs band`) go before the other signal connections of their priority, the longest first: a pair
  has the fewest ways, and a wide track that comes late finds its corridor taken
  (`Router::order_keys`).
- `groups`: the connections between the same two parts (ICs or connectors, at least 4 pins on
  nets: a bus, SPI, I2C; a pull-up on the way does not count) form a block of at least two, laid in pin
  order across the block, from one side or the other by seed. All blocks go before the other signal
  connections of their priority: the longest block first (`groups`, `groups-long`) or the
  shortest first (`groups-short`). The evolutionary search may still move single
  connections out of a block.

Pockets (a pad that can only be left through a via in it) are not a pattern: the tracks of its
neighbours close the pocket, not the fixed copper, so the empty board does not show them (see
the via in a pad experiments in `MILESTONES.md`).

## Watching a route

A user can look over the shoulder of the router: `gummiband route --watch`, the MCP tool
`watch`. Three parts, each of which knows only the one before it.

- Parts that move: a search that moves parts (`--move-parts`, `--drift`) tells the watch where
  they lie (`Watch::set_moved`, the footprint offsets), and every view that follows carries
  them (`View::offsets`) until the next call. The scene of the feed names the part of each
  shape (`owner`, `refs`), the head of a frame has `moved` in full and not as a change, so a
  frame that is left after the feed thinned out still knows where its parts lie, and the
  viewer draws pads, courtyards and names there. No new scene per step.
- `gummiband_core::watch` is the interface of the search. A front end gives the search a `Watch`
  (`SearchConfig::watch`), and the search shows it `View`s: tracks as polylines, vias, the open
  connections, where a search for a way looked, the clearance violations. A view has a `Stage`:
  - `Laying`: all the copper of one run as its topology gives it at the moment, with what is
    still open. It is the geometry of `Router::geometry`, which costs milliseconds, so it is a
    glimpse: built only when the last one is long enough ago (`Watch::glimpse`, at most a tenth
    of the time of the run).
  - `Step`: one connection laid or given up (`Router::route_one`), as a change of the views
    before it: the connections and via sites that went, and the copper of the connections that
    got other segments, each laid out on its own (`seg_tracks`). The neighbours that the new
    track pushes aside are not laid out again for it; the next `Laying` view has them anew. A
    step is cheap, so every one is shown, and a run can be followed connection by connection.
  - `Relaxing`: the tracks of one candidate between the rounds of `relax_while`, a glimpse.
  - `Best`: the best candidate after a phase, at every progress report
    (`SearchConfig::report_stats`), and at the end the copper as it is written (`route_from`
    of `gummiband-app`, phase `finished`).
- The runs of a generation go side by side, and a viewer can follow one. So one of them is the
  lead: run 0 of the portfolio and of each generation gets the watch in its `RouterConfig`,
  the first finalist in its `RelaxConfig`. The others never see it. A copy of a router that only tries something (`Router::trial`) has no
  watch; a copy made to go back to keeps it, and the views go on after the state is put back,
  since every view reads the state as it is.
- Watching reads and never writes, and a view that fails on a state half way is dropped
  (`catch_unwind`): a watched route gives the same board as an unwatched one
  (`gummiband-app/tests/watch.rs` holds that, and that the steps turn each whole view into the
  next).
- `gummiband-watch` is the transport. A `Feed` turns the board into a scene (JSON: outline,
  pads, kept copper, planes, courtyards) and every view into a frame (a JSON head and 32 bit
  floats), keeps all of a route so that a browser that opens late sees it from the start, and
  thins out old steps and relaxation rounds beyond 192 MB. A `Server` hands out the viewer
  page and the feed over HTTP with nothing but the standard library: the page asks `/poll`
  for what it lacks, and the request waits until there is something (long polling, binary
  answers). `Feed::recording` is the page with the feed inside it, a file that replays the
  route without a server. There the feed is packed (`pack`): the numbers of the frames are most
  of it, and as 32 bit floats they hardly compress (zlib alone halves the file). So each is
  rounded to a micrometre and written as the difference to its neighbour of the same kind (the
  x before an x of a track, the same field of the via before), zigzag coded, with the four
  bytes of all numbers in four planes of their own, and then zlib (`miniz_oxide`; the page
  unpacks with the browser's `DecompressionStream`). Lichtschnitzel with `--drift`: 35.3 MB
  became 7.4 MB, parts_xhard 5.5 MB became 1.3 MB. What is left is mostly the places the
  search looked at in each step and the tracks of the whole views; frames that reuse the
  tracks of the frame before would be the next step.
- The viewer (`viewer.html`) draws with WebGL 2: every piece of track, pad and via is one
  instanced quad whose fragment shader cuts a line with round ends, so a board of a hundred
  thousand pieces is two draw calls. Copper is blended with `MAX`, so the joints of a track do
  not add up and two layers over each other both show. It keeps every frame, follows the
  route live (a burst of steps is played within 1.5 s instead of being skipped), and replays
  it from a time line with a step per connection.
- The front ends: the CLI serves the feed for one route (`--watch [ADDRESS]`) and writes the
  recording (`--watch-record FILE`); the MCP server serves one feed for its session (tool
  `watch`, or `GUMMIBAND_WATCH` at its start) and every `route` begins a new route in it.
  `gummiband-app` takes the watch through `Hooks::watch` and knows no server.

## Parallelism

- Portfolio: N independent router runs (different orders and seeds), one per core.
- Within a run: A* candidates for independent connections in the same congestion round, the
  realization per layer and the checks per net run in parallel.
- Local search: the moves of a generation run side by side, each on its own copy of the router, and
  the winners are merged (`improve::merge_wins`).
- Data shared between threads is immutable (substrate); per run state is owned by the run.

## KiCad integration

- File based first: `gummiband route board.kicad_pcb -o routed.kicad_pcb`. Reads net classes and
  rules from the `.kicad_pro` next to the board.
- Plugin: KiCad IPC API (KiCad 9 and 10). It saves the board, runs `gummiband route` with the
  options of a small dialog (nets or net classes, priorities, layers), and loads the new
  tracks into the open board as one undo step.
- Manual control: lock tracks in KiCad to keep them; per net options in a `gummiband.toml` next
  to the board (priority, width, skip).

## Testing

- Unit tests for geometry, triangulation substrate, chord planarity and the funnel.
- Small synthetic boards in `testdata/` with expected completion.
- Real board: the LED controller (4 layers, signals on F.Cu and B.Cu, inner planes).
  The benchmark routes it completely: all tracks and vias are removed first, including the
  locked scripted copper and the outer layer pours; placement, outline, keepouts and the inner
  planes stay. Metrics: completion, vias, length, runtime, `kicad-cli pcb drc` result, compared
  with the Freerouting pipeline of the LED controller repo.
