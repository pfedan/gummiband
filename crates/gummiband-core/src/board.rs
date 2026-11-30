//! Board model: everything the router needs to know, independent of the file format.

use crate::math;
use serde::{Deserialize, Serialize};

use crate::geom::{Point, Polygon, Rect, Shape};

/// Distance kept from rule areas: KiCad flags a track that merely touches one.
pub const KEEPOUT_GAP: f64 = 0.02;
/// How far inside the rim of its pad a track ends on a pad of a net tie, in mm
/// ([`Board::tie_anchor`]).
pub const TIE_INSET: f64 = 0.02;
/// Copper thickness of a layer without a stackup (1 oz).
pub const COPPER_MM: f64 = 0.035;
/// Plating of a via barrel (IPC class 2 average).
pub const PLATING_MM: f64 = 0.025;

/// Cross-section of a via barrel of `drill` mm in mm².
fn barrel_mm2(drill: f64) -> f64 {
    std::f64::consts::PI * (drill + PLATING_MM) * PLATING_MM
}

pub type LayerId = u8;
pub type NetId = u32;
pub type ClassId = u16;

/// Set of copper layers as a bit mask (bit i = copper layer index i).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default, serde::Serialize, serde::Deserialize)]
pub struct LayerSet(pub u64);

impl LayerSet {
    pub const fn single(l: LayerId) -> LayerSet {
        LayerSet(1 << l)
    }
    pub fn all(n: usize) -> LayerSet {
        LayerSet(if n >= 64 { u64::MAX } else { (1u64 << n) - 1 })
    }
    pub fn has(self, l: LayerId) -> bool {
        self.0 & (1 << l) != 0
    }
    pub fn insert(&mut self, l: LayerId) {
        self.0 |= 1 << l;
    }
    pub fn intersects(self, o: LayerSet) -> bool {
        self.0 & o.0 != 0
    }
    pub fn iter(self) -> impl Iterator<Item = LayerId> {
        (0..64u8).filter(move |&l| self.has(l))
    }
    pub fn is_empty(self) -> bool {
        self.0 == 0
    }
}

#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
pub struct Layer {
    pub name: String,
    /// Inner layers used as planes are not routed on.
    pub is_plane: bool,
}

#[derive(Debug, Clone, Default, serde::Serialize, serde::Deserialize)]
pub struct NetClass {
    pub name: String,
    pub track_width: f64,
    pub clearance: f64,
    pub via_diameter: f64,
    pub via_drill: f64,
    /// Lower value = routed first (KiCad net class priority convention).
    pub priority: i32,
    /// Minimum track width from custom rules (necking below the class width is limited by it).
    #[serde(default)]
    pub min_width: Option<f64>,
    /// Width the tracks of the class grow to where there is room, from the `opt` of a custom
    /// track width rule (the class width stays the width they are routed with).
    #[serde(default)]
    pub target_width: Option<f64>,
    /// Footprints (references) inside whose courtyard the minimum width does not apply.
    #[serde(default)]
    pub neck_refs: Vec<String>,
    /// Track width, gap and via gap of differential pairs (0: not set).
    #[serde(default)]
    pub diff_width: f64,
    #[serde(default)]
    pub diff_gap: f64,
    #[serde(default)]
    pub diff_via_gap: f64,
    /// Width and gap of differential pairs on outer and on inner layers, from custom rules; they
    /// win over the values above.
    #[serde(default)]
    pub diff_outer: Option<(f64, f64)>,
    #[serde(default)]
    pub diff_inner: Option<(f64, f64)>,
    /// Largest length difference within a pair, from custom rules.
    #[serde(default)]
    pub diff_skew: Option<f64>,
}

#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
pub struct Net {
    pub name: String,
    pub class: ClassId,
    pub pins: Vec<usize>,
    /// Inner layers that carry a plane of this net (connect pins by fan-out vias).
    pub planes: LayerSet,
    /// Routing order; lower first. Defaults to the class priority.
    pub priority: i32,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum ObstacleKind {
    Pad,
    Track,
    Via,
    /// Rule area: no tracks (and maybe no vias) on its layers.
    Keepout {
        vias: bool,
        tracks: bool,
        /// A solder mask opening, a rule area on the outer copper layer below it. It may have a
        /// net: the net of the copper that lies in it, which is free to enter (see
        /// [`crate::topo::Mesh::opening`]).
        #[serde(default)]
        mask: bool,
    },
    /// Copper zone fill or outline.
    Zone,
    /// A pour laid out before routing (a "gb:" zone of `power_copper`): like a zone, and the
    /// pads under it count as joined.
    Pour,
    /// Copper graphics without net.
    Graphic,
    /// Drilled hole without copper (NPTH).
    Hole,
}

#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
pub struct Obstacle {
    pub shape: Shape,
    pub layers: LayerSet,
    pub net: Option<NetId>,
    pub kind: ObstacleKind,
    /// Drill radius if the obstacle has a hole (THT pad, via, NPTH).
    pub hole: Option<f64>,
    /// Clearance the obstacle itself demands (from its net class), at least the board minimum.
    pub clearance: f64,
    /// Index of the pin if this obstacle is (part of) a pad.
    pub pin: Option<usize>,
    pub locked: bool,
}

/// A via with the size of an area is set at least this far inside it, in mm.
pub const VIA_HOME: f64 = 0.3;

/// A named rectangle with a clearance and a via of its own, below those of the net classes
/// and of the board: the field of a ball grid that is routed at a finer step than the rest
/// (`patterns::field_rules`). Written as a rule area with a custom rule
/// (`A.intersectsArea('name')`), so that KiCad's DRC counts as the router does.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct RuleArea {
    pub name: String,
    /// The part the area belongs to and moves with.
    pub part: Option<String>,
    pub rect: Rect,
    pub clearance: Option<f64>,
    /// Diameter and drill.
    pub via: Option<(f64, f64)>,
    /// What copper of another net keeps from a drill in the area, below the hole clearance of
    /// the board.
    #[serde(default)]
    pub hole: Option<f64>,
    /// The width a track may have in the area, below the least width of the board: the neck
    /// of a connection with a pin in the area is the whole area, at this width.
    #[serde(default)]
    pub track: Option<f64>,
    /// What the area is for, in words for the report.
    pub why: String,
}

#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
pub struct Pin {
    /// "R8.1"
    pub name: String,
    /// Footprint reference, "R8".
    pub footprint: String,
    pub net: NetId,
    pub pos: Point,
    pub layers: LayerSet,
    /// Obstacles that make up the pad copper.
    pub obstacles: Vec<usize>,
    /// Size of the pad bounding box, for fan-out decisions.
    pub size: (f64, f64),
}

#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
pub struct Rules {
    pub min_clearance: f64,
    pub min_track_width: f64,
    pub edge_clearance: f64,
    pub hole_to_hole: f64,
    pub hole_clearance: f64,
    pub min_via_diameter: f64,
    /// The narrowest track KiCad's DRC accepts anywhere: the larger of the project's
    /// min_track_width and min_connection (0 without project rules).
    #[serde(default)]
    pub kicad_min_width: f64,
    /// Polygon approximation error for round shapes.
    pub max_error: f64,
}

impl Rules {
    /// The narrowest a track may be anywhere ([`Rules::kicad_min_width`]; net class
    /// exemptions do not reach it).
    pub fn width_floor(&self) -> f64 {
        self.kicad_min_width
    }
}

impl Default for Rules {
    fn default() -> Self {
        Rules {
            min_clearance: 0.15,
            min_track_width: 0.15,
            edge_clearance: 0.3,
            hole_to_hole: 0.25,
            hole_clearance: 0.2,
            min_via_diameter: 0.45,
            kicad_min_width: 0.0,
            max_error: 0.005,
        }
    }
}

/// Plane area of a net on an inner layer. Vias of the net inside it connect to the plane.
#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
pub struct Plane {
    pub net: NetId,
    pub layer: LayerId,
    pub outline: Polygon,
    /// Zone priority (KiCad fills a higher priority zone first).
    #[serde(default)]
    pub priority: i64,
    /// Outlines of other nets' zones on the layer with a higher priority: KiCad fills them
    /// first, so the plane has no copper there.
    #[serde(default)]
    pub cut: Vec<Polygon>,
}

impl Plane {
    pub fn new(net: NetId, layer: LayerId, outline: Polygon) -> Plane {
        Plane {
            net,
            layer,
            outline,
            priority: 0,
            cut: Vec::new(),
        }
    }

    /// Whether p lies in the copper of the plane: inside its outline and outside the zones of
    /// other nets that KiCad fills first.
    pub fn covers(&self, p: Point) -> bool {
        self.outline.contains(p) && !self.cut.iter().any(|c| c.contains(p))
    }

    /// Distance from p to the nearest border of the plane copper (its outline or a cut).
    pub fn edge_dist(&self, p: Point) -> f64 {
        self.cut
            .iter()
            .map(|c| c.boundary_dist(p))
            .fold(self.outline.boundary_dist(p), f64::min)
    }

    /// p in the plane copper with at least `margin` to its borders.
    pub fn holds(&self, p: Point, margin: f64) -> bool {
        self.covers(p) && self.edge_dist(p) >= margin
    }

    /// Whether a via of radius `r` at p connects to the plane: `r + 0.3` inside the outline,
    /// and fully outside the zones that cut the plane. Next to such a zone the plane fill
    /// already keeps its clearance to the zone's copper, so the via only has to stay off the
    /// zone itself; the larger outline margin there would drop the sites the router needs.
    pub fn takes_via(&self, p: Point, r: f64) -> bool {
        self.outline.contains(p)
            && self.outline.boundary_dist(p) >= r + 0.3
            && self.cut.iter().all(|c| !c.contains(p) && c.boundary_dist(p) >= r)
    }
}

#[derive(Debug, Clone, Default, serde::Serialize, serde::Deserialize)]
pub struct Board {
    pub layers: Vec<Layer>,
    pub outline: Vec<Polygon>,
    pub obstacles: Vec<Obstacle>,
    pub pins: Vec<Pin>,
    pub planes: Vec<Plane>,
    pub nets: Vec<Net>,
    pub classes: Vec<NetClass>,
    pub rules: Rules,
    /// Courtyard bounding boxes by footprint reference.
    pub courtyards: std::collections::HashMap<String, Rect>,
    /// Courtyard outlines by footprint reference, where the courtyard lines close into
    /// polygons (an L or T shaped module courtyard is much smaller than its box).
    #[serde(default)]
    pub courtyard_shapes: std::collections::HashMap<String, Vec<Polygon>>,
    /// Track to track clearances of custom rules, above the net class clearance (a < b).
    pub pair_clearance: crate::index::FastMap<(NetId, NetId), f64>,
    /// Clearances of custom rules for copper of any kind, above the net class clearance (a < b).
    #[serde(default)]
    pub item_clearance: crate::index::FastMap<(NetId, NetId), f64>,
    /// Hole clearances of custom rules per net, above the one of the board.
    #[serde(default)]
    pub net_hole_clearance: crate::index::FastMap<NetId, f64>,
    /// Obstacles (pads, holes, copper graphics) by footprint reference.
    #[serde(default)]
    pub footprint_obstacles: std::collections::HashMap<String, Vec<usize>>,
    /// Footprints the router may shift a little (empty: placement is fixed).
    #[serde(default)]
    pub movable: Vec<String>,
    /// How far a movable footprint may end up from its place in the file, in mm.
    #[serde(default)]
    pub move_reach: f64,
    /// The tracks push and pull the movable footprints even where nothing asks for room
    /// (see [`crate::floes`]).
    #[serde(default)]
    pub drift: bool,
    /// Groups of parts with their pre-routed copper that move only as a whole.
    #[serde(default)]
    pub blocks: Vec<Block>,
    /// Kept tracks and vias as the file has them.
    #[serde(default)]
    pub copper: Vec<CopperItem>,
    /// Unlocked copper that is part of the topology instead of an obstacle, see [`Board::soften`].
    #[serde(skip)]
    pub soft: crate::import::SoftCopper,
    /// The areas of the board for a route that leaves the nets with an area to the fill
    /// (`areas fill`); none: every net is laid as tracks and the areas are not looked at.
    #[serde(skip)]
    pub areas: Option<std::sync::Arc<crate::fill::AreaPlan>>,
    /// In the last check of a route with `areas fill`: the fill of every area net on the
    /// finished copper, as the model has it.
    #[serde(skip)]
    pub area_fill: Option<std::sync::Arc<Vec<crate::fill::AreaGoal>>>,
    /// Stackup from top to bottom, if the board has one.
    #[serde(default)]
    pub stackup: Vec<StackItem>,
    /// Board thickness from the file (`general`), for via lengths without a stackup.
    #[serde(default)]
    pub thickness: f64,
    /// Pad-to-die lengths of pins that have one, by pin index.
    #[serde(default)]
    pub die_length: std::collections::HashMap<usize, f64>,
    /// Length, skew and uncoupled length rules of the `.kicad_dru`, with the nets they hold for.
    #[serde(default)]
    pub match_rules: Vec<MatchRule>,
    /// Clearances of custom rules that hold in the courtyard of a footprint
    /// (`A.intersectsCourtyard('U4')`): reference and minimum, below the net class clearance.
    #[serde(default)]
    pub courtyard_clearance: Vec<(String, f64)>,
    /// Vias of rules that hold in the courtyard of a footprint: reference, diameter and drill,
    /// below those of the net classes. A via whose centre lies in the courtyard has this size.
    #[serde(default)]
    pub courtyard_via: Vec<(String, f64, f64)>,
    /// Areas with rules of their own, see [`RuleArea`].
    #[serde(default)]
    pub rule_areas: Vec<RuleArea>,
    /// The exits of tracks from pads in tight rows, sorted by pin ([`Board::set_exits`]).
    #[serde(default)]
    pub exits: Vec<Exit>,
    /// The pads that carry an exit, as the file has them: obstacle and its shape without the
    /// exit pieces.
    #[serde(default)]
    pub bare_pads: Vec<(usize, Shape)>,
    /// Pads whose row leaves a track on the middle line less than its clearance.
    #[serde(default)]
    pub tight_pads: Vec<TightPad>,
    /// Set by [`Board::set_exits`]: this board lays out exits, and a copy with moved parts
    /// ([`Board::with_offsets`]) lays them out anew.
    #[serde(default)]
    pub exits_on: bool,
    /// Net ties: the pins that a footprint names in a pad group (`net_tie_pad_groups`), each
    /// with the number of its group. The pads of one group are joined on purpose (a Kelvin
    /// shunt, a star point), see [`Board::tie_anchor`].
    #[serde(default)]
    pub tied: std::collections::BTreeMap<usize, u32>,
}

/// The way a track leaves a pad in a tight row: one straight piece on the middle line of the
/// pad, from the pin to `at` beyond the end of the pad. The piece belongs to the pad for every
/// step of the route (the shape of the pad obstacle holds it), tracks of the net end at `at`, and
/// it becomes a line of its own when the board is written. See `exit.rs`.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Exit {
    pub pin: usize,
    /// The pad obstacle that holds the piece.
    pub obs: usize,
    /// The exit point: where the tracks of the net end.
    pub at: Point,
    /// From the pin towards `at`.
    pub dir: Point,
    /// Width of the piece.
    pub width: f64,
    /// What the row leaves beside the piece after the clearance (negative: missing).
    pub spare: f64,
}

/// A pad in a row that is too tight for its track: on the middle line of the pad a piece of
/// `width` comes `missing` mm nearer to the next pad of another net than the clearance allows.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct TightPad {
    pub pin: usize,
    pub width: f64,
    pub missing: f64,
}

/// A min, opt and max value of a custom rule constraint.
#[derive(Debug, Clone, Copy, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct MinOptMax {
    pub min: Option<f64>,
    pub opt: Option<f64>,
    pub max: Option<f64>,
}

/// What a [`MatchRule`] constrains.
#[derive(Debug, Clone, Copy, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum MatchKind {
    /// Length of every net (`length`).
    Length,
    /// Length difference to the longest net of the rule (`skew`), or within each differential
    /// pair of the rule (`skew ... (within_diff_pairs)`).
    Skew,
    /// Length of a differential pair that does not run coupled (`diff_pair_uncoupled`).
    Uncoupled,
    /// Gap within a differential pair (`diff_pair_gap`): only a gap inside its min and max counts
    /// as coupled.
    Gap,
}

/// One constraint of a custom rule on lengths, as KiCad groups it: every net whose items the rule
/// governs for this kind of constraint (the last rule in the file whose condition holds wins).
#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
pub struct MatchRule {
    pub name: String,
    pub kind: MatchKind,
    pub value: MinOptMax,
    /// Skew within each differential pair instead of across the whole group.
    #[serde(default)]
    pub within_pairs: bool,
    pub nets: Vec<NetId>,
}

/// A layer of the stackup: copper (with its layer) or dielectric.
#[derive(Debug, Clone, Default, serde::Serialize, serde::Deserialize)]
pub struct StackItem {
    pub copper: Option<LayerId>,
    pub thickness: f64,
    pub epsilon_r: f64,
}

/// One kept track, arc or via of the file.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CopperItem {
    pub kind: CopperKind,
    pub net: Option<NetId>,
    pub locked: bool,
    /// Its place among the items of the file, for the writer.
    pub source: u32,
    /// Its obstacles.
    pub first: u32,
    pub last: u32,
    /// Member of a length tuning pattern (KiCad leaves those out of the diff pair coupling).
    #[serde(default)]
    pub pattern: bool,
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub enum CopperKind {
    Line {
        a: Point,
        b: Point,
        width: f64,
        layer: LayerId,
    },
    Arc {
        a: Point,
        mid: Point,
        b: Point,
        width: f64,
        layer: LayerId,
    },
    Via {
        at: Point,
        diameter: f64,
        drill: f64,
        layers: LayerSet,
    },
}

/// A fixed block: a KiCad group of footprints and copper.
#[derive(Debug, Clone, Default, serde::Serialize, serde::Deserialize)]
pub struct Block {
    pub name: String,
    /// Footprint references.
    pub refs: Vec<String>,
    /// Obstacles of the group's kept tracks and vias.
    pub copper: Vec<usize>,
    /// File ids of the group's tracks, arcs and vias, for the writer.
    pub uuids: Vec<String>,
}

impl Board {
    /// The board with footprints shifted by the given offsets (pads, holes, graphics, pins and
    /// courtyards move together).
    pub fn with_offsets(&self, offsets: &std::collections::HashMap<String, Point>) -> Board {
        let mut b = self.clone();
        for block in &self.blocks {
            if let Some(&d) = block.refs.iter().find_map(|r| offsets.get(r)) {
                for &i in &block.copper {
                    b.obstacles[i].shape = b.obstacles[i].shape.translated(d);
                }
            }
        }
        for (fp, &d) in offsets {
            if let Some(obs) = self.footprint_obstacles.get(fp) {
                for &i in obs {
                    b.obstacles[i].shape = b.obstacles[i].shape.translated(d);
                }
            }
            for p in b.pins.iter_mut().filter(|p| &p.footprint == fp) {
                p.pos = p.pos + d;
            }
            // the shapes under the exits go along; the exits are laid out again below
            for (o, shape) in b.bare_pads.iter_mut() {
                if self.obstacles[*o].pin.is_some_and(|p| &self.pins[p].footprint == fp) {
                    *shape = shape.translated(d);
                }
            }
            if let Some(r) = b.courtyards.get_mut(fp) {
                *r = Rect {
                    min: r.min + d,
                    max: r.max + d,
                };
            }
            for a in b.rule_areas.iter_mut().filter(|a| a.part.as_ref() == Some(fp)) {
                a.rect = Rect {
                    min: a.rect.min + d,
                    max: a.rect.max + d,
                };
            }
            if let Some(polys) = b.courtyard_shapes.get_mut(fp) {
                for q in polys.iter_mut() {
                    for p in q.pts.iter_mut() {
                        *p = *p + d;
                    }
                }
            }
        }
        // what is free at the end of a pad depends on where the other parts are
        if b.exits_on {
            b.set_exits();
        }
        b
    }

    /// Kept tracks and vias that touch no pad of their net are pieces of a route in progress:
    /// each such island becomes a pin of the net, so that the router connects it.
    pub fn add_island_pins(&mut self) {
        self.add_island_pins_of(|_| true);
    }

    /// [`Board::add_island_pins`] for the kept tracks and vias (by obstacle index) that `of`
    /// takes.
    pub fn add_island_pins_of(&mut self, of: impl Fn(usize) -> bool) {
        let kept: Vec<usize> = (0..self.obstacles.len())
            .filter(|&i| matches!(self.obstacles[i].kind, ObstacleKind::Track | ObstacleKind::Via) && of(i))
            .collect();
        let touches = |a: &Obstacle, b: &Obstacle| {
            a.net == b.net && a.layers.intersects(b.layers) && a.shape.dist(&b.shape) <= 0.0
        };
        let mut seen = vec![false; self.obstacles.len()];
        let mut islands: Vec<Vec<usize>> = Vec::new();
        for &start in &kept {
            if seen[start] {
                continue;
            }
            seen[start] = true;
            let (mut stack, mut members, mut on_pin) = (vec![start], vec![start], false);
            while let Some(o) = stack.pop() {
                let a = &self.obstacles[o];
                let Some(net) = a.net else { continue };
                let bb = a.shape.bbox();
                on_pin |= self.nets[net as usize].pins.iter().any(|&p| {
                    self.pins[p].obstacles.iter().any(|&q| {
                        let b = &self.obstacles[q];
                        b.shape.bbox().overlaps(&bb) && touches(a, b)
                    })
                });
                for &q in &kept {
                    if !seen[q] && self.obstacles[q].net == a.net {
                        let b = &self.obstacles[q];
                        if b.shape.bbox().overlaps(&bb) && touches(a, b) {
                            seen[q] = true;
                            stack.push(q);
                            members.push(q);
                        }
                    }
                }
            }
            if !on_pin && self.obstacles[start].net.is_some() {
                islands.push(members);
            }
        }
        for members in islands {
            let first = &self.obstacles[members[0]];
            let net = first.net.unwrap();
            let bb = first.shape.bbox();
            let id = self.pins.len();
            let mut layers = LayerSet::default();
            for &m in &members {
                layers.0 |= self.obstacles[m].layers.0;
                self.obstacles[m].pin = Some(id);
            }
            self.pins.push(Pin {
                name: format!("copper{id}"),
                footprint: String::new(),
                net,
                pos: (bb.min + bb.max) * 0.5,
                layers,
                obstacles: members,
                size: (bb.width().min(bb.height()), bb.width().max(bb.height())),
            });
            self.nets[net as usize].pins.push(id);
        }
    }

    /// Differential pairs by net name, as KiCad pairs them: the same name with `_P`/`_N`,
    /// `P`/`N`, `+`/`-` at the end (so `DP`/`DN` as well). Both nets need 2 or more pins.
    pub fn diff_pairs(&self) -> Vec<(NetId, NetId)> {
        let mut out = Vec::new();
        for (i, n) in self.nets.iter().enumerate() {
            if n.pins.len() < 2 {
                continue;
            }
            for (a, b) in [('P', 'N'), ('+', '-')] {
                if let Some(stem) = n.name.strip_suffix(a)
                    && let Some(j) = self.net_id(&format!("{stem}{b}"))
                    && self.nets[j as usize].pins.len() >= 2
                {
                    out.push((i as NetId, j));
                }
            }
        }
        out
    }

    /// Track width, gap and via gap of a differential pair on a layer: custom rules, then the net
    /// class, then track width and clearance. The gap is never below the clearance of the nets.
    pub fn pair_shape(&self, p: NetId, n: NetId, layer: LayerId) -> (f64, f64, f64) {
        let (cp, cn) = (self.class_of(p), self.class_of(n));
        let outer = layer == 0 || layer as usize + 1 == self.layers.len();
        let (w, g) = if outer { cp.diff_outer } else { cp.diff_inner }.unwrap_or((0.0, 0.0));
        let set = |x: f64, d: f64| if x > 0.0 { x } else { d };
        let (w, g) = (set(w, set(cp.diff_width, cp.track_width)), set(g, cp.diff_gap));
        let clr = self.track_clearance(p, n).max(cn.clearance);
        // a little above: exactly the clearance is a coin flip after rounding to the file's grid
        let g = g.max(clr + 0.005);
        (w, g, set(cp.diff_via_gap, g).max(clr + 0.005))
    }

    /// Differential impedance of a pair on a layer in ohm, from the stackup: IPC-2141 formulas,
    /// microstrip on outer layers, symmetric stripline on inner ones. Good to a few percent;
    /// a field solver or the manufacturer has the last word.
    pub fn zdiff(&self, layer: LayerId, w: f64, g: f64) -> Option<f64> {
        let at = self.stackup.iter().position(|s| s.copper == Some(layer))?;
        let t = self.stackup[at].thickness;
        // dielectric up to the next copper on each side
        let side = |it: &mut dyn Iterator<Item = &StackItem>| -> Option<(f64, f64)> {
            let (mut h, mut e) = (0.0, 0.0);
            for s in it {
                if s.copper.is_some() {
                    return (h > 0.0).then_some((h, e / h));
                }
                h += s.thickness;
                e += s.thickness * s.epsilon_r;
            }
            None
        };
        let up = side(&mut self.stackup[..at].iter().rev());
        let down = side(&mut self.stackup[at + 1..].iter());
        match (up, down) {
            (Some((h1, e1)), Some((h2, e2))) => {
                let b = h1 + h2 + t;
                let er = (h1 * e1 + h2 * e2) / (h1 + h2);
                let z0 = 60.0 / er.sqrt() * math::ln(1.9 * b / (0.8 * w + t));
                Some(2.0 * z0 * (1.0 - 0.347 * math::exp(-2.9 * g / b)))
            }
            (Some((h, er)), None) | (None, Some((h, er))) => {
                let z0 = 87.0 / (er + 1.41).sqrt() * math::ln(5.98 * h / (0.8 * w + t));
                Some(2.0 * z0 * (1.0 - 0.48 * math::exp(-0.96 * g / h)))
            }
            (None, None) => None,
        }
    }

    /// Track width that gives `target` ohm on a layer with gap g.
    pub fn width_for_zdiff(&self, layer: LayerId, g: f64, target: f64, min_w: f64) -> Option<f64> {
        let (mut lo, mut hi) = (min_w, 2.0);
        if self.zdiff(layer, lo, g)? < target {
            return Some(lo);
        }
        for _ in 0..40 {
            let mid = (lo + hi) / 2.0;
            if self.zdiff(layer, mid, g)? > target {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        // the writer's grid is fine enough, a board house's is not finer than a micrometre
        Some((lo * 1000.0).round() / 1000.0)
    }

    /// Distance between two copper layers through the board, as KiCad counts the length of a via
    /// (`BOARD_STACKUP::GetLayerDistance`): the copper of both layers (half of an inner one) and the
    /// dielectric between them. Without a stackup the board thickness is shared out evenly.
    pub fn layer_distance(&self, a: LayerId, b: LayerId) -> f64 {
        if a == b {
            return 0.0;
        }
        let (a, b) = (a.min(b), a.max(b));
        let last = self.layers.len().saturating_sub(1) as LayerId;
        let outer = |l: LayerId| l == 0 || l == last;
        let ia = self.stackup.iter().position(|s| s.copper == Some(a));
        let ib = self.stackup.iter().position(|s| s.copper == Some(b));
        if let (Some(ia), Some(ib)) = (ia, ib) {
            let mut total = 0.0;
            for (i, s) in self.stackup.iter().enumerate().take(ib + 1).skip(ia) {
                let half = (i == ia && !outer(a)) || (i == ib && !outer(b));
                total += if half { s.thickness / 2.0 } else { s.thickness };
            }
            return total;
        }
        let t = if self.thickness > 0.0 { self.thickness } else { 1.6 };
        t * (b - a) as f64 / last.max(1) as f64
    }

    /// The pairs that `--pairs` routes coupled: pairs by name that a `diff_pair_gap` rule or a net
    /// class of their own marks as a differential pair. A pair of the default class without such a
    /// rule (`MOTOR_P` and `MOTOR_N`) is recognised but not coupled, unless `all` is set.
    pub fn coupled_pairs(&self, all: bool) -> Vec<(NetId, NetId)> {
        self.diff_pairs()
            .into_iter()
            .filter(|&(p, n)| {
                let (cp, cn) = (self.class_of(p), self.class_of(n));
                all || cp.diff_outer.is_some()
                    || cp.diff_inner.is_some()
                    || (cp.name != "Default" && cp.name == cn.name)
            })
            .collect()
    }

    /// The largest length difference allowed within the pair p, n: a `skew` rule with
    /// `within_diff_pairs` over the pair, or a plain `skew` rule whose nets are just these two.
    pub fn pair_skew_limit(&self, p: NetId, n: NetId) -> Option<f64> {
        self.match_rules
            .iter()
            .filter(|r| r.kind == MatchKind::Skew && r.nets.contains(&p) && r.nets.contains(&n))
            .filter(|r| r.within_pairs || r.nets.len() == 2)
            .filter_map(|r| r.value.max)
            .fold(None, |m: Option<f64>, v| Some(m.map_or(v, |m| m.min(v))))
    }

    /// The largest differential impedance of a pair over the routing layers, in ohm.
    pub fn pair_impedance(&self, p: NetId, n: NetId) -> Option<f64> {
        self.routing_layers()
            .iter()
            .filter_map(|l| {
                let (w, g, _) = self.pair_shape(p, n, l);
                self.zdiff(l, w, g)
            })
            .fold(None, |a: Option<f64>, z| Some(a.map_or(z, |x| x.max(z))))
    }

    /// The board for routing only `nets` and `given` (all nets if `nets` is empty). The unlocked
    /// kept copper of `given` is gone; the other nets get no connections and stay as obstacles.
    pub fn only_nets(&self, nets: &[String], given: &std::collections::BTreeSet<String>) -> Board {
        let mut b = self.clone();
        if nets.is_empty() {
            return b;
        }
        let ids: Vec<bool> = b.nets.iter().map(|n| given.contains(&n.name)).collect();
        for o in b.obstacles.iter_mut() {
            if !o.locked
                && matches!(o.kind, ObstacleKind::Track | ObstacleKind::Via)
                && o.net.is_some_and(|n| ids[n as usize])
            {
                o.layers = LayerSet::default();
            }
        }
        let pins = &b.pins;
        for n in b.nets.iter_mut() {
            if nets.contains(&n.name) {
                continue;
            }
            if given.contains(&n.name) {
                n.pins.retain(|&p| !pins[p].footprint.is_empty());
            } else {
                n.pins.clear();
            }
        }
        b
    }

    /// Nets with unlocked tracks within `radius` of the pins of unrouted connections, given as
    /// "NET from PIN": around the pin and the pins of its net, or around the pin only for a
    /// plane net and for a net left to the fill of its area.
    pub fn nets_near_pins(&self, unrouted: &[String], radius: f64) -> Vec<String> {
        let mut out = Vec::new();
        for u in unrouted {
            let Some(pin) = u
                .rsplit(" from ")
                .next()
                .and_then(|n| self.pins.iter().find(|p| p.name == n))
            else {
                continue;
            };
            // a pin of a plane net goes to its plane through a via next to it: the other pins of
            // the net (all over the board) are no end of that connection. A pin of a net left
            // to its fill (`areas fill`) goes to the fill next to it in the same way.
            let filled = |n: NetId| self.areas.as_ref().is_some_and(|a| a.holds(n));
            let to_plane = self.planes.iter().any(|p| p.net == pin.net) || filled(pin.net);
            let targets = self.nets[pin.net as usize]
                .pins
                .iter()
                .filter(|_| !to_plane)
                .map(|&p| self.pins[p].pos);
            for at in std::iter::once(pin.pos).chain(targets) {
                for o in &self.obstacles {
                    if !o.locked
                        && matches!(o.kind, ObstacleKind::Track | ObstacleKind::Via)
                        && o.shape.dist_to_point(at) < radius
                        && let Some(n) = o.net
                    {
                        let name = self.nets[n as usize].name.clone();
                        // plane nets stay: they have hundreds of small stubs and vias, and
                        // so do the nets left to their fill
                        let plane = self.planes.iter().any(|p| p.net == n) || filled(n);
                        if n != pin.net && !plane && !out.contains(&name) {
                            out.push(name);
                        }
                    }
                }
            }
        }
        out
    }

    /// Give one net its own track width (a copy of its class with that width; the class's
    /// other nets keep theirs).
    pub fn set_net_width(&mut self, net: NetId, width: f64) {
        let ci = self.nets[net as usize].class as usize;
        if (self.classes[ci].track_width - width).abs() < 1e-9 {
            return;
        }
        let mut c = self.classes[ci].clone();
        c.name = format!("{}@{width}", c.name);
        c.track_width = width;
        if let Some(i) = self.classes.iter().position(|k| k.name == c.name) {
            self.nets[net as usize].class = i as ClassId;
        } else {
            self.classes.push(c);
            self.nets[net as usize].class = (self.classes.len() - 1) as ClassId;
        }
    }

    pub fn layer_id(&self, name: &str) -> Option<LayerId> {
        self.layers.iter().position(|l| l.name == name).map(|i| i as LayerId)
    }

    pub fn all_layers(&self) -> LayerSet {
        LayerSet::all(self.layers.len())
    }

    /// Copper layers tracks may be drawn on.
    pub fn routing_layers(&self) -> LayerSet {
        let mut s = LayerSet::default();
        for (i, l) in self.layers.iter().enumerate() {
            if !l.is_plane {
                s.insert(i as LayerId);
            }
        }
        s
    }

    /// Nets that are a ground by their name (GND, AGND, PGND, GNDA, VSS, 0V and the like, the
    /// last part of a hierarchical name), with at least two pins.
    pub fn ground_nets(&self) -> Vec<NetId> {
        let ground = |name: &str| {
            let n = name.rsplit('/').next().unwrap_or(name).to_ascii_uppercase();
            n.contains("GND") || n.starts_with("VSS") || n == "0V"
        };
        (0..self.nets.len() as NetId)
            .filter(|&n| self.nets[n as usize].pins.len() >= 2 && ground(&self.nets[n as usize].name))
            .collect()
    }

    /// A warning when the board has more than one ground: split grounds make the return current
    /// of a signal that crosses from one to the other detour, and a filter capacitor on the wrong
    /// one does not filter. One ground plane is the better default.
    pub fn ground_warning(&self) -> Option<String> {
        let g = self.ground_nets();
        if g.len() < 2 {
            return None;
        }
        let names: Vec<&str> = g.iter().map(|&n| self.nets[n as usize].name.as_str()).collect();
        Some(format!(
            "{} ground nets ({}): separate grounds make return currents detour; one ground plane is the better default, joined at one point (a net tie) only where the design needs it",
            names.len(),
            names.join(", ")
        ))
    }

    pub fn net_id(&self, name: &str) -> Option<NetId> {
        self.nets.iter().position(|n| n.name == name).map(|i| i as NetId)
    }

    /// Width a net grows to where there is room, 0 if it does not grow: the target of its
    /// class, else `default` for the default class. Nets in `pairs` keep their width.
    pub fn target_width(&self, net: NetId, default: f64, pairs: &[NetId]) -> f64 {
        if pairs.contains(&net) {
            return 0.0;
        }
        let class = self.nets[net as usize].class;
        match self.classes.get(class as usize).and_then(|c| c.target_width) {
            Some(w) => w,
            None if class == 0 => default,
            None => 0.0,
        }
    }

    pub fn class_of(&self, net: NetId) -> &NetClass {
        &self.classes[self.nets[net as usize].class as usize]
    }

    /// How wide a track can be where it arrives at pin p: the narrow side of the pad, and at
    /// fine pitch the pitch to the next foreign pin of the part minus the clearance `clr`.
    pub fn pin_room(&self, p: usize, clr: f64) -> f64 {
        let pin = &self.pins[p];
        let pitch = self
            .pins
            .iter()
            .filter(|q| q.footprint == pin.footprint && q.net != pin.net)
            .map(|q| q.pos.dist(pin.pos))
            .fold(f64::INFINITY, f64::min);
        pin.size.0.min(pin.size.1).min(pitch - clr - 0.02)
    }

    /// True if the class of pin p has a minimum width rule with exempt parts and the copper at
    /// the pin is narrower than that minimum: such a pin ends a branch of its net, and the
    /// current between the other pins never passes it.
    pub fn narrow_pin(&self, p: usize) -> bool {
        let cls = self.class_of(self.pins[p].net);
        match cls.min_width {
            Some(min) if !cls.neck_refs.is_empty() => {
                self.pin_room(p, cls.clearance.max(self.rules.min_clearance)) < min - 1e-9
            }
            _ => false,
        }
    }

    /// Copper thickness of a layer in mm, from the stackup (35 um without one).
    pub fn copper_thickness(&self, layer: LayerId) -> f64 {
        self.stackup
            .iter()
            .find(|s| s.copper == Some(layer) && s.thickness > 0.0)
            .map_or(COPPER_MM, |s| s.thickness)
    }

    /// The copper a minimum width rule is made for: the thicker outer layer.
    fn reference_copper(&self) -> f64 {
        let last = self.layers.len().saturating_sub(1) as LayerId;
        self.copper_thickness(0).max(self.copper_thickness(last))
    }

    /// What a piece `w` mm wide on `layer` carries, as the width of a track on the outer
    /// copper. IPC-2221: I = k dT^0.44 A^0.725 with k = 0.048 outside and 0.024 inside, so
    /// the rise drops out of every comparison.
    pub fn current_width(&self, layer: LayerId, w: f64) -> f64 {
        let outer = layer == 0 || layer as usize + 1 == self.layers.len();
        let k: f64 = if outer { 1.0 } else { 0.5 };
        math::powf(k, 1.0 / 0.725) * w * self.copper_thickness(layer) / self.reference_copper()
    }

    /// What vias of these drills carry together, as the width of a track on the outer copper:
    /// a barrel is an inner conductor with the plating as its thickness, and parallel barrels
    /// add their currents.
    pub fn via_current_width(&self, drills: impl IntoIterator<Item = f64>) -> f64 {
        let sum: f64 = drills.into_iter().map(|d| 0.5 * math::powf(barrel_mm2(d), 0.725)).sum();
        math::powf(sum, 1.0 / 0.725) / self.reference_copper()
    }

    /// How many vias of `drill` carry what `w` mm of outer copper carry (at least one).
    pub fn vias_for(&self, w: f64, drill: f64) -> usize {
        let n = 2.0 * math::powf(w * self.reference_copper() / barrel_mm2(drill), 0.725);
        ((n - 1e-9).ceil() as usize).max(1)
    }

    /// The vias a layer change of a current path of `net` takes ([`Board::vias_for`] with the
    /// via of its class), 1 where the net has no minimum width or one via carries it.
    pub fn via_cluster(&self, net: NetId) -> usize {
        match self.current_min(net) {
            Some(min) => self.vias_for(min, self.class_of(net).via_drill),
            None => 1,
        }
    }

    /// The pitch of the vias of one layer change: the holes keep their distance, with a
    /// little to spare.
    pub fn via_pitch(&self, drill: f64) -> f64 {
        drill + self.rules.hole_to_hole + 0.02
    }

    /// How far from its centre a layer change of `n` vias of `net` lies: the vias stand on a
    /// ring at [`Board::via_pitch`] from one to the next (two: side by side), and a piece of
    /// copper of the width of the path joins each to the centre, where the tracks end.
    pub fn cluster_ring(&self, net: NetId, n: usize) -> f64 {
        if n < 2 {
            return 0.0;
        }
        let drill = self.class_of(net).via_drill;
        self.via_pitch(drill) / (2.0 * math::sin(std::f64::consts::PI / n as f64))
    }

    /// The radius of the circle around a layer change of `n` vias of `net`
    /// ([`Board::cluster_ring`]): the room the search and the relaxation keep for it while it
    /// is still one via. With one via: the radius of that via.
    pub fn cluster_radius(&self, net: NetId, n: usize) -> f64 {
        let cls = self.class_of(net);
        let r = cls.via_diameter / 2.0;
        if n < 2 {
            return r;
        }
        let w = cls.track_width.max(self.current_min(net).unwrap_or(0.0));
        self.cluster_ring(net, n) + r.max(w / 2.0)
    }

    /// How many vias a via of `net` with this diameter stands for: [`Board::via_cluster`]
    /// where it has the size of the circle around them (the search made it for a layer
    /// change of a current path, and [`crate::relax::stitch_vias`] has not set the vias
    /// yet), else one.
    pub fn stands_for(&self, net: NetId, diameter: f64) -> usize {
        let n = self.via_cluster(net);
        if n > 1 && diameter / 2.0 >= self.cluster_radius(net, n) - 1e-6 {
            n
        } else {
            1
        }
    }

    /// What the copper of a current path of the net carries at least, as a width: the minimum
    /// of the width rule of its class. Not for a net of a differential pair, whose width is a
    /// matter of its impedance ([`Board::in_diff_pair`]).
    pub fn current_min(&self, net: NetId) -> Option<f64> {
        self.class_of(net).min_width.filter(|_| !self.in_diff_pair(net))
    }

    /// Whether the net is one of a differential pair ([`Board::diff_pairs`]).
    pub fn in_diff_pair(&self, net: NetId) -> bool {
        let n = &self.nets[net as usize];
        n.pins.len() >= 2
            && [('P', 'N'), ('N', 'P'), ('+', '-'), ('-', '+')].iter().any(|&(a, b)| {
                n.name
                    .strip_suffix(a)
                    .and_then(|stem| self.net_id(&format!("{stem}{b}")))
                    .is_some_and(|j| self.nets[j as usize].pins.len() >= 2)
            })
    }

    /// Clearance between copper of two nets: the larger of both class clearances.
    pub fn clearance(&self, a: Option<NetId>, b: Option<NetId>) -> f64 {
        let ca = a.map_or(0.0, |n| self.class_of(n).clearance);
        let cb = b.map_or(0.0, |n| self.class_of(n).clearance);
        ca.max(cb).max(self.rules.min_clearance)
    }

    /// Clearance between tracks of two nets, custom rules included.
    pub fn track_clearance(&self, a: NetId, b: NetId) -> f64 {
        let base = self.clearance(Some(a), Some(b));
        let key = (a.min(b), a.max(b));
        self.pair_clearance.get(&key).map_or(base, |&c| c.max(base))
    }

    /// What a custom rule between the tracks of two nets asks between a track of `net` and the
    /// edge of a via of `via_net` with radius `r` (0: no such rule, the classes decide). The
    /// track of the via's net ends in the centre of the via and is copper of its own there: it
    /// reaches half its width towards the passing track where the via reaches `r`, and the
    /// rule holds against it. With 0.5 mm between two 0.25 mm tracks and a 0.6 mm via that is
    /// 0.325 mm from the edge of the via, where the classes ask 0.2.
    pub fn via_track_gap(&self, net: NetId, via_net: NetId, r: f64) -> f64 {
        if self.pair_clearance.is_empty() {
            return 0.0;
        }
        let key = (net.min(via_net), net.max(via_net));
        self.pair_clearance
            .get(&key)
            .map_or(0.0, |&c| (c + self.class_of(via_net).track_width / 2.0 - r).max(0.0))
    }

    /// Clearance of custom rules between any copper of two nets (0: none, the class decides).
    pub fn item_gap(&self, a: NetId, b: Option<NetId>) -> f64 {
        let Some(b) = b.filter(|_| !self.item_clearance.is_empty()) else {
            return 0.0;
        };
        self.item_clearance.get(&(a.min(b), a.max(b))).copied().unwrap_or(0.0)
    }

    /// The clearance of copper at p whose class asks `c`: less where a courtyard rule holds at p.
    /// Between two pieces of copper the larger of both holds, so the rule counts where both lie
    /// in the courtyard: KiCad lets it count where one does, which is never stricter.
    pub fn clearance_at(&self, p: Point, c: f64) -> f64 {
        if !self.local_clearances() {
            return c;
        }
        let areas = self
            .rule_areas
            .iter()
            .filter(|a| a.rect.contains(p))
            .filter_map(|a| a.clearance);
        self.courtyard_clearance
            .iter()
            .filter(|(r, m)| *m < c && self.in_courtyard(r, p, 0.0))
            .map(|(_, m)| *m)
            .chain(areas)
            .fold(c, f64::min)
    }

    /// Whether any courtyard or area has a clearance of its own that the router goes by.
    pub fn local_clearances(&self) -> bool {
        (!self.courtyard_clearance.is_empty() || self.rule_areas.iter().any(|a| a.clearance.is_some()))
            && crate::knobs::LOCAL_RULES.on()
    }

    /// Whether any courtyard or area has a via of its own.
    pub fn local_vias(&self) -> bool {
        (!self.courtyard_via.is_empty() || self.rule_areas.iter().any(|a| a.via.is_some()))
            && crate::knobs::LOCAL_RULES.on()
    }

    /// [`Board::clearance_at`] of a piece from a to b: of the end where it asks more.
    pub fn clearance_on(&self, a: Point, b: Point, c: f64) -> f64 {
        if !self.local_clearances() {
            return c;
        }
        self.clearance_at(a, c).max(self.clearance_at(b, c))
    }

    /// Diameter and drill of the smallest via a courtyard rule allows at p (None: no such rule
    /// there).
    ///
    /// A via is set only [`VIA_HOME`] inside an area, so that a geometry step that shifts it
    /// leaves it in the area whose rule allows its size.
    pub fn courtyard_via_at(&self, p: Point) -> Option<(f64, f64)> {
        self.via_rule_at(p, VIA_HOME)
    }

    /// [`Board::courtyard_via_at`] for a via that keeps `margin` from the border of an area.
    pub fn via_rule_at(&self, p: Point, margin: f64) -> Option<(f64, f64)> {
        if !self.local_vias() {
            return None;
        }
        let areas = self
            .rule_areas
            .iter()
            .filter(|a| a.rect.grow(-margin).contains(p))
            .filter_map(|a| a.via);
        self.courtyard_via
            .iter()
            .filter(|(r, _, _)| self.in_courtyard(r, p, 0.0))
            .map(|&(_, d, drill)| (d, drill))
            .chain(areas)
            .min_by(|a, b| a.0.total_cmp(&b.0))
    }

    /// What copper of another net keeps from the drill of a via of `net` at p: the hole
    /// clearance of the board and the rules ([`Board::hole_gap`]), or less where an area says so.
    pub fn hole_gap_at(&self, net: NetId, p: Point) -> f64 {
        let gap = self.hole_gap(net);
        if !self.local_vias() {
            return gap;
        }
        self.rule_areas
            .iter()
            .filter(|a| a.rect.contains(p))
            .filter_map(|a| a.hole)
            .fold(gap, f64::min)
    }

    /// Diameter and drill of a via of `net` at p: those of its class, or the smaller ones of a
    /// courtyard rule that holds there.
    pub fn via_at(&self, net: NetId, p: Point) -> (f64, f64) {
        let c = self.class_of(net);
        match self.courtyard_via_at(p) {
            Some((d, drill)) if d < c.via_diameter => (d, drill.min(c.via_drill)),
            _ => (c.via_diameter, c.via_drill),
        }
    }

    /// Pads take the clearance of their class when the board is read. Where a courtyard rule
    /// asks less, the pads in that courtyard ask only that (a pad with a clearance of its own,
    /// or one its mask opening widens, keeps it).
    pub fn settle_courtyard_rules(&mut self) {
        if !self.local_clearances() {
            return;
        }
        for i in 0..self.obstacles.len() {
            let o = &self.obstacles[i];
            let (ObstacleKind::Pad, Some(net)) = (o.kind, o.net) else {
                continue;
            };
            let class = self.clearance(Some(net), None);
            if o.clearance > class + 1e-9 {
                continue;
            }
            let c = self.clearance_at(o.shape.bbox().center(), o.clearance);
            self.obstacles[i].clearance = c;
        }
    }

    /// The smallest clearance a custom courtyard rule allows at p (None: no such rule there).
    /// KiCad applies such a rule when either item touches the courtyard; `reach` grows the
    /// courtyards by the distance to the other item.
    pub fn courtyard_clearance_at(&self, p: crate::geom::Point, reach: f64) -> Option<f64> {
        let areas = self
            .rule_areas
            .iter()
            .filter(|a| a.rect.grow(reach).contains(p))
            .filter_map(|a| a.clearance);
        self.courtyard_clearance
            .iter()
            .filter(|(r, _)| self.courtyards.get(r).is_some_and(|c| c.grow(reach).contains(p)))
            .map(|(_, m)| *m)
            .chain(areas)
            .reduce(f64::min)
    }

    /// The pads of `net` that a net tie joins to the pad of obstacle `o`: the pads of the same
    /// footprint in a pad group, on a layer of `o`. Empty for every obstacle that is no pad of a
    /// net tie.
    pub fn tie_pads(&self, net: NetId, o: &Obstacle) -> impl Iterator<Item = &Obstacle> {
        let part = o
            .pin
            .filter(|p| self.tied.contains_key(p))
            .map(|p| self.pins[p].footprint.as_str());
        self.tied
            .keys()
            .filter(move |&&q| part.is_some_and(|f| self.pins[q].footprint == f) && self.pins[q].net == net)
            .flat_map(|&q| self.pins[q].obstacles.iter().map(|&i| &self.obstacles[i]))
            .filter(|t| t.layers.iter().any(|l| o.layers.has(l)))
    }

    /// Where a track ends on the pad of pin `p` of a net tie: the place on the pad nearest to
    /// its middle where a track of the class keeps its clearance to the other pads of the
    /// group, or where the pad has no such place, the one farthest from them (a little inside
    /// the rim). None where the pin is in no group or the middle of the pad will do.
    ///
    /// KiCad lets a track come near the other pad of the group where it enters its own
    /// (`IsNetTieExclusion`), but only for one of the two orders in which it may test the pair,
    /// and the order follows the UUIDs: the same copper is clean in one file and a short in the
    /// next (measured with KiCad 10.0.7 on a Kelvin shunt). So a track keeps its full clearance
    /// to the other pads of the group, and ends where the pad leaves it the room for that.
    pub fn tie_anchor(&self, p: usize) -> Option<crate::geom::Point> {
        use crate::geom::pt;
        let pin = &self.pins[p];
        let others: Vec<&Obstacle> = (0..self.pins.len())
            .filter(|&q| q != p && self.tied_pins(p, q))
            .flat_map(|q| self.pins[q].obstacles.iter().map(|&i| &self.obstacles[i]))
            .filter(|o| o.layers.iter().any(|l| pin.layers.has(l)))
            .collect();
        let [own] = pin.obstacles[..] else {
            return None;
        };
        let own = &self.obstacles[own].shape;
        if others.is_empty() {
            return None;
        }
        let far = |q: crate::geom::Point| {
            others
                .iter()
                .map(|o| o.shape.dist_to_point(q))
                .fold(f64::INFINITY, f64::min)
        };
        let inside = |q: crate::geom::Point| {
            [
                pt(TIE_INSET, 0.0),
                pt(-TIE_INSET, 0.0),
                pt(0.0, TIE_INSET),
                pt(0.0, -TIE_INSET),
            ]
            .iter()
            .all(|&d| own.dist_to_point(q + d) <= 0.0)
        };
        // what a track of the class needs from its middle line to the other pads
        let need = others
            .iter()
            .map(|o| self.clearance(Some(pin.net), o.net).max(o.clearance))
            .fold(0.0, f64::max)
            + self.class_of(pin.net).track_width / 2.0
            + TIE_INSET;
        if far(pin.pos) >= need {
            return None;
        }
        // the place nearest to the middle of the pad with that room, or the one with the most
        let b = own.bbox();
        const N: usize = 40;
        let mut best = (far(pin.pos), pin.pos);
        for i in 0..=N {
            for j in 0..=N {
                let q = pt(
                    b.min.x + (b.max.x - b.min.x) * i as f64 / N as f64,
                    b.min.y + (b.max.y - b.min.y) * j as f64 / N as f64,
                );
                if !inside(q) {
                    continue;
                }
                let d = far(q);
                let better = if d >= need {
                    best.0 < need || q.dist(pin.pos) < best.1.dist(pin.pos) - 1e-9
                } else {
                    best.0 < need && d > best.0 + 1e-6
                };
                if better {
                    best = (d, q);
                }
            }
        }
        (best.1 != pin.pos).then_some(best.1)
    }

    /// Whether a net tie joins the pads of the two pins: both in the same pad group of one
    /// footprint. Such pads may touch and overlap whatever their nets are.
    pub fn tied_pins(&self, p: usize, q: usize) -> bool {
        match (self.tied.get(&p), self.tied.get(&q)) {
            (Some(a), Some(b)) => a == b && self.pins[p].footprint == self.pins[q].footprint,
            _ => false,
        }
    }

    /// Clearance between copper of a net and a hole.
    pub fn hole_gap(&self, net: NetId) -> f64 {
        self.net_hole_clearance
            .get(&net)
            .map_or(self.rules.hole_clearance, |&c| c.max(self.rules.hole_clearance))
    }

    pub fn bbox(&self) -> Rect {
        let mut r = Rect::empty();
        for p in &self.outline {
            for &q in &p.pts {
                r.add(q);
            }
        }
        r
    }

    /// Main outline: the polygon with the largest area.
    pub fn main_outline(&self) -> Option<&Polygon> {
        self.outline
            .iter()
            .max_by(|a, b| a.signed_area().abs().total_cmp(&b.signed_area().abs()))
    }

    /// True if p lies inside the board: inside an odd number of outline polygons (a board may
    /// consist of several pieces, cut-outs lie inside a piece, islands inside cut-outs).
    /// Cuts every plane by the higher priority planes of other nets on its layer, which KiCad
    /// fills first (see [`Plane::cut`]).
    pub fn cut_planes(&mut self) {
        let all = self.planes.clone();
        for p in self.planes.iter_mut() {
            p.cut = all
                .iter()
                .filter(|o| o.layer == p.layer && o.net != p.net && o.priority > p.priority)
                .map(|o| o.outline.clone())
                .collect();
        }
    }

    /// Whether p lies in the courtyard of `part` grown by `grow`: by its outline where the
    /// courtyard lines close into polygons, by its box otherwise.
    pub fn in_courtyard(&self, part: &str, p: Point, grow: f64) -> bool {
        match self.courtyard_shapes.get(part) {
            Some(polys) if !polys.is_empty() => polys.iter().any(|q| q.dist_to_point(p) < grow.max(1e-9)),
            _ => self.courtyards.get(part).is_some_and(|c| c.grow(grow).contains(p)),
        }
    }

    /// The parts whose courtyard holds p (grown by `grow`), see [`Board::in_courtyard`].
    pub fn courtyards_at(&self, p: Point, grow: f64) -> Vec<&str> {
        self.courtyards
            .iter()
            .filter(|(r, c)| c.grow(grow).contains(p) && self.in_courtyard(r, p, grow))
            .map(|(r, _)| r.as_str())
            .collect()
    }

    /// Courtyard outlines of `part`: the closed polygons, or its box as one polygon.
    pub fn courtyard_polys(&self, part: &str) -> Vec<Polygon> {
        match self.courtyard_shapes.get(part) {
            Some(polys) if !polys.is_empty() => polys.clone(),
            _ => self
                .courtyards
                .get(part)
                .map(|c| {
                    vec![Polygon::new(vec![
                        c.min,
                        Point { x: c.max.x, y: c.min.y },
                        c.max,
                        Point { x: c.min.x, y: c.max.y },
                    ])]
                })
                .unwrap_or_default(),
        }
    }

    /// Whether the courtyards of a and b overlap by more than `tol` (outlines, not boxes).
    pub fn courtyards_overlap(&self, a: &str, b: &str, tol: f64) -> bool {
        let (Some(ca), Some(cb)) = (self.courtyards.get(a), self.courtyards.get(b)) else {
            return false;
        };
        if !ca.grow(-tol).overlaps(&cb.grow(-tol)) {
            return false;
        }
        let pa: Vec<Polygon> = self.courtyard_polys(a).iter().map(|q| q.grown(-tol)).collect();
        let pb = self.courtyard_polys(b);
        pa.iter().any(|x| pb.iter().any(|y| x.dist_to_poly(y) <= 0.0))
    }

    pub fn inside(&self, p: Point) -> bool {
        if self.outline.is_empty() {
            return true;
        }
        self.outline.iter().filter(|o| o.contains(p)).count() % 2 == 1
    }

    /// Distance from p to the board edge (0 outside).
    pub fn edge_dist(&self, p: Point) -> f64 {
        if !self.inside(p) {
            return 0.0;
        }
        self.outline
            .iter()
            .map(|o| o.boundary_dist(p))
            .fold(f64::INFINITY, f64::min)
    }

    /// Nets that need routing: two or more pins.
    /// The layers on which `p` lies in the fill of the area of `net`, where the fill is known
    /// ([`Board::area_fill`]): none otherwise.
    pub fn area_fill_at(&self, net: NetId, p: Point) -> LayerSet {
        self.area_fill
            .as_ref()
            .and_then(|fills| fills.iter().find(|f| f.net == net))
            .map_or(LayerSet::default(), |f| f.layers_at(p))
    }

    pub fn routable_nets(&self) -> impl Iterator<Item = NetId> + '_ {
        self.nets
            .iter()
            .enumerate()
            .filter(|(_, n)| n.pins.len() >= 2)
            .map(|(i, _)| i as NetId)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> Polygon {
        Polygon::new(vec![
            crate::geom::pt(x0, y0),
            crate::geom::pt(x1, y0),
            crate::geom::pt(x1, y1),
            crate::geom::pt(x0, y1),
        ])
    }

    #[test]
    fn two_grounds_give_a_warning_one_does_not() {
        let mut b = crate::topo::tests::two_pad_board();
        b.nets[0].name = "GND".into();
        assert!(b.ground_warning().is_none());
        let mut a = b.nets[0].clone();
        a.name = "/Audio/AGND".into();
        b.nets.push(a);
        let w = b.ground_warning().unwrap();
        assert!(w.contains("GND, /Audio/AGND"), "{w}");
    }

    #[test]
    fn via_next_to_a_cut_reaches_the_plane() {
        let mut pl = Plane::new(0, 1, rect(0.0, 0.0, 20.0, 20.0));
        pl.cut = vec![rect(5.0, 5.0, 10.0, 10.0)];
        let r = 0.3;
        // inside the cut: no copper of the plane
        assert!(!pl.takes_via(crate::geom::pt(7.0, 7.0), r));
        // the via overlaps the cut zone
        assert!(!pl.takes_via(crate::geom::pt(10.2, 7.0), r));
        // just off the cut zone: the plane fill reaches it
        assert!(pl.takes_via(crate::geom::pt(10.35, 7.0), r));
        assert!(!pl.holds(crate::geom::pt(10.35, 7.0), r + 0.3));
        // the outline keeps its larger margin
        assert!(!pl.takes_via(crate::geom::pt(19.5, 15.0), r));
        assert!(pl.takes_via(crate::geom::pt(19.3, 15.0), r));
    }

    /// An open connection of a plane net goes to the plane next to its pin: only the tracks
    /// around that pin give way, not those around every other pin of the net.
    #[test]
    fn a_plane_net_gives_way_around_its_open_pin_only() {
        let pt = crate::geom::pt;
        let mut b = Board::default();
        for (name, pins) in [("GND", vec![0, 1]), ("A", vec![]), ("B", vec![])] {
            b.nets.push(Net {
                name: name.into(),
                class: 0,
                pins,
                planes: LayerSet::default(),
                priority: 0,
            });
        }
        for (i, at) in [pt(5.0, 5.0), pt(40.0, 40.0)].into_iter().enumerate() {
            b.pins.push(Pin {
                name: format!("R{i}.1"),
                footprint: format!("R{i}"),
                net: 0,
                pos: at,
                layers: LayerSet(1),
                obstacles: vec![],
                size: (1.0, 1.0),
            });
        }
        // a track of A next to the open pin, one of B next to the far pin
        for (net, y) in [(1, 6.0), (2, 41.0)] {
            b.obstacles.push(Obstacle {
                shape: Shape::Capsule {
                    a: pt(y - 6.0, y),
                    b: pt(y + 4.0, y),
                    r: 0.1,
                },
                layers: LayerSet(1),
                net: Some(net),
                kind: ObstacleKind::Track,
                hole: None,
                clearance: 0.2,
                pin: None,
                locked: false,
            });
        }
        let open = ["GND from R0.1".to_string()];
        assert_eq!(b.nets_near_pins(&open, 2.0), vec!["A".to_string(), "B".to_string()]);
        b.planes.push(Plane::new(0, 1, rect(0.0, 0.0, 50.0, 50.0)));
        assert_eq!(b.nets_near_pins(&open, 2.0), vec!["A".to_string()]);
        // a net left to the fill of its area goes to the fill next to the pin, as to a plane
        b.planes.clear();
        b.areas = Some(std::sync::Arc::new(crate::fill::AreaPlan {
            nets: vec![0],
            ..Default::default()
        }));
        assert_eq!(b.nets_near_pins(&open, 2.0), vec!["A".to_string()]);
        // and a net left to its fill does not give way itself
        b.areas = Some(std::sync::Arc::new(crate::fill::AreaPlan {
            nets: vec![0, 1],
            ..Default::default()
        }));
        assert!(b.nets_near_pins(&open, 2.0).is_empty());
    }
}
