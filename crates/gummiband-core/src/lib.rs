//! Gummiband core: geometry, board model and the topological router.

pub mod board;
pub mod check;
pub mod cow;
pub mod exit;
pub mod fill;
pub mod floes;
pub mod follow;
pub mod geom;
pub mod ground;
pub mod import;
mod improve;
pub mod index;
pub mod knobs;
pub mod legal;
pub mod matching;
pub mod math;
pub mod octo;
pub mod pairs;
pub mod passage;
pub mod patterns;
pub mod pivot;
pub mod prof;
pub mod realize;
pub mod refplane;
pub mod region;
pub mod relax;
pub mod route;
pub mod spread;
pub mod topo;
pub mod tune;
pub mod watch;

use std::collections::HashMap;

use rayon::prelude::*;

use board::{Board, NetId};
use realize::Geometry;
use route::{Router, RouterConfig};
use topo::{Substrate, SubstrateConfig};

/// Default portfolio size. Fixed and not the core count: the same input gives the same result
/// on every machine.
pub const DEFAULT_RUNS: usize = 4;

#[derive(Debug, Clone, Default)]
pub struct RunStats {
    pub seed: u64,
    pub fanout_first: bool,
    pub via_cost: f64,
    /// Weight of the layer directions in this run (see [`RouterConfig`]).
    pub layer_dirs: f64,
    /// Via pass of this run (see [`RouterConfig`]).
    pub via_pass: f64,
    /// Rounds of negotiation of this run (see [`RouterConfig`], 0 = plain).
    pub negotiate: usize,
    /// Generation of the evolutionary search (0 = initial portfolio).
    pub generation: usize,
    pub conns: usize,
    pub routed: usize,
    pub vias: usize,
    pub length: f64,
    pub unrouted: Vec<String>,
    /// For each unrouted connection the nets that run in its way.
    pub blocked: Vec<(String, Vec<String>)>,
    /// Clearance violations after the geometry step (None if not relaxed).
    pub violations: Option<usize>,
    /// Of those, the ones where copper of two nets touches or crosses (shorts).
    pub shorts: Option<usize>,
    /// mm the nets of the skew rules lack to their longest net, beyond what the rule allows
    /// (see [`skew_need`]).
    pub skew_need: f64,
}

/// Weight of a via in [`RunStats::cost`].
pub(crate) const VIA_WEIGHT: f64 = 2.0;
/// Weight of a mm of track in [`RunStats::cost`]: a via weighs 40 mm there.
pub(crate) const LENGTH_WEIGHT: f64 = 0.05;

impl RunStats {
    /// Lower is better: completion first, then vias, then length. One unrouted connection
    /// weighs as much as ten clearance violations (see the geometry stage).
    pub fn cost(&self) -> f64 {
        (self.conns - self.routed) as f64 * 1e4
            + self.vias as f64 * VIA_WEIGHT
            + self.length * LENGTH_WEIGHT
            + self.skew_need * skew_weight()
    }
}

/// Weight of a mm of [`RunStats::skew_need`]: a group of nets with a skew rule whose routes
/// differ a lot needs meanders the board may have no room for, so the search prefers routes of
/// similar length. 0.5 measured best on the DDR5 testbed (0.2 too weak, 1.0 the same as 0.5);
/// `GB_SKEW_WEIGHT` sets another one.
fn skew_weight() -> f64 {
    static W: std::sync::OnceLock<f64> = std::sync::OnceLock::new();
    *W.get_or_init(|| knobs::SKEW_WEIGHT.num())
}

/// What length tuning would have to add: per skew rule (not within pairs), for each net with
/// tracks, how much shorter than the longest net of the rule it is beyond the allowed skew. A
/// single long way round raises this for the whole group. Track lengths only, no vias.
pub fn skew_need(board: &Board, geo: &Geometry) -> f64 {
    if board.match_rules.is_empty() {
        return 0.0;
    }
    let mut len: HashMap<NetId, f64> = HashMap::new();
    for t in &geo.tracks {
        *len.entry(t.net).or_insert(0.0) += t.pts.windows(2).map(|w| w[0].dist(w[1])).sum::<f64>();
    }
    let mut need = 0.0;
    for r in &board.match_rules {
        if r.kind != board::MatchKind::Skew || r.within_pairs {
            continue;
        }
        let tol = r.value.max.unwrap_or(0.0);
        let ls: Vec<f64> = r.nets.iter().filter_map(|n| len.get(n).copied()).collect();
        let top = ls.iter().copied().fold(0.0, f64::max);
        need += ls.iter().map(|&l| (top - l - tol).max(0.0)).sum::<f64>();
    }
    need
}

/// Share of the differential pair track length that runs next to its partner on the same
/// layer, at most `near` mm away: (coupled mm, total mm).
pub fn pair_coupling(board: &Board, geo: &Geometry, near: f64) -> (f64, f64) {
    board.diff_pairs().into_iter().fold((0.0, 0.0), |(c, t), (a, b)| {
        let (x, y) = pair_coupling_of(geo, a, b, near);
        (c + x, t + y)
    })
}

/// [`pair_coupling`] of one pair `a`, `b`: (coupled mm, total mm of both nets).
pub fn pair_coupling_of(geo: &Geometry, a: NetId, b: NetId, near: f64) -> (f64, f64) {
    let (mut coupled, mut total) = (0.0, 0.0);
    for (x, y) in [(a, b), (b, a)] {
        for t in geo.tracks.iter().filter(|t| t.net == x) {
            for w in t.pts.windows(2) {
                let (l, mid) = (w[0].dist(w[1]), (w[0] + w[1]) * 0.5);
                total += l;
                let close = geo
                    .tracks
                    .iter()
                    .filter(|o| o.net == y && o.layer == t.layer)
                    .any(|o| o.pts.windows(2).any(|v| geom::point_seg_dist(mid, v[0], v[1]) < near));
                if close {
                    coupled += l;
                }
            }
        }
    }
    (coupled, total)
}

/// A stretch of a pair net that does not run beside its partner (see [`uncoupled_stretches`]).
#[derive(Debug, Clone, serde::Serialize)]
pub struct Uncoupled {
    pub net: NetId,
    pub layer: board::LayerId,
    /// Middle of the stretch and its length in mm.
    pub at: geom::Point,
    pub length: f64,
    /// Why, as far as the geometry tells: "partner on another layer", "partner farther away"
    /// (a breakout to the pins, or a way of its own), "something between" (copper, a pad or a
    /// via within [`pairs::ZIP_REACH`] that keeps the two apart).
    pub why: &'static str,
}

/// The stretches of the tracks of pair `a`, `b` that are not within `near` of the partner's
/// track on the same layer, longest first; pieces shorter than `min` are left out.
pub fn uncoupled_stretches(geo: &Geometry, a: NetId, b: NetId, near: f64, min: f64) -> Vec<Uncoupled> {
    const STEP: f64 = 0.1;
    let dist = |q: geom::Point, net: NetId, layer: Option<board::LayerId>| {
        geo.tracks
            .iter()
            .filter(|o| o.net == net && layer.is_none_or(|l| o.layer == l))
            .flat_map(|o| o.pts.windows(2).map(move |v| geom::point_seg_dist(q, v[0], v[1])))
            .fold(f64::INFINITY, f64::min)
    };
    let mut out = Vec::new();
    for (x, y) in [(a, b), (b, a)] {
        for t in geo.tracks.iter().filter(|t| t.net == x) {
            // (start, length, points) of the open stretch
            let mut run: Option<(f64, Vec<geom::Point>)> = None;
            let mut close_run = |run: &mut Option<(f64, Vec<geom::Point>)>| {
                if let Some((len, pts)) = run.take()
                    && len >= min
                {
                    let at = pts[pts.len() / 2];
                    let same = dist(at, y, Some(t.layer));
                    let why = if same <= pairs::ZIP_REACH {
                        "something between"
                    } else if dist(at, y, None) <= pairs::ZIP_REACH {
                        "partner on another layer"
                    } else {
                        "partner farther away"
                    };
                    out.push(Uncoupled {
                        net: x,
                        layer: t.layer,
                        at,
                        length: len,
                        why,
                    });
                }
            };
            for w in t.pts.windows(2) {
                let l = w[0].dist(w[1]);
                let k = (l / STEP).ceil().max(1.0) as usize;
                for i in 0..k {
                    let q = w[0].lerp(w[1], (i as f64 + 0.5) / k as f64);
                    if dist(q, y, Some(t.layer)) < near {
                        close_run(&mut run);
                    } else {
                        let r = run.get_or_insert((0.0, Vec::new()));
                        r.0 += l / k as f64;
                        r.1.push(q);
                    }
                }
            }
            close_run(&mut run);
        }
    }
    out.sort_by(|p, q| q.length.total_cmp(&p.length));
    out
}

/// Lower bound of the total track length: per net without plane the minimum spanning tree of
/// its pins times sqrt(3)/2 (no Steiner tree is shorter than that). Plane nets count zero.
pub fn length_lower_bound(board: &Board) -> f64 {
    let mut total = 0.0;
    for net in board.routable_nets() {
        let n = &board.nets[net as usize];
        if board.planes.iter().any(|p| p.net == net) {
            continue;
        }
        let pts: Vec<geom::Point> = n.pins.iter().map(|&p| board.pins[p].pos).collect();
        let mut in_tree = vec![false; pts.len()];
        let mut dist = vec![f64::INFINITY; pts.len()];
        dist[0] = 0.0;
        for _ in 0..pts.len() {
            let k = (0..pts.len())
                .filter(|&k| !in_tree[k])
                .min_by(|&a, &b| dist[a].total_cmp(&dist[b]))
                .unwrap();
            in_tree[k] = true;
            total += dist[k];
            for j in 0..pts.len() {
                if !in_tree[j] {
                    dist[j] = dist[j].min(pts[j].dist(pts[k]));
                }
            }
        }
    }
    total * 3f64.sqrt() / 2.0
}

pub struct RouteResult {
    pub geometry: Geometry,
    pub stats: RunStats,
    pub portfolio: Vec<RunStats>,
    /// The best candidate after every generation (label, geometry, relaxed), if requested.
    pub frames: Vec<(String, Geometry, bool)>,
    /// Footprints the router shifted (reference, offset in mm); the geometry belongs to the
    /// shifted board, see [`Board::with_offsets`].
    pub offsets: HashMap<String, geom::Point>,
    /// Results of the open end that are as complete and as clean as this one but differ in vias
    /// and length, for the user to choose.
    pub alternatives: Vec<(RunStats, Geometry)>,
}

/// A progress report of the search: the best candidate after a phase.
#[derive(Debug, Clone, serde::Serialize)]
pub struct Progress {
    /// "portfolio", "generation 2", "geometry", "polish",
    /// "exits given back", "placement round 1", "open end" ([`OPEN_END_PHASE`])
    pub phase: String,
    pub routed: usize,
    pub conns: usize,
    pub vias: usize,
    pub length: f64,
    /// Clearance violations (None before the geometry step).
    pub violations: Option<usize>,
    /// Where a search with generations stands (see [`Search`]).
    #[serde(flatten)]
    pub search: Search,
}

/// The phase a search reports when its open end begins.
pub const OPEN_END_PHASE: &str = "open end";

/// The state of the local search.
#[derive(Debug, Clone, Copy, Default, serde::Serialize)]
pub struct Search {
    /// Geometry generation (0 before them).
    pub generation: usize,
    /// Generations of the open end since the result last got noticeably better.
    pub stale: usize,
    /// Side branches of the open end that failed since then; each one is bolder.
    pub level: usize,
    /// As many as have to fail for the search to count as converged.
    pub top: usize,
    /// Even bold changes do not help any more: taking the result now loses little.
    pub converged: bool,
}

/// Receives progress reports (from the search thread).
#[derive(Clone)]
pub struct ProgressFn(pub std::sync::Arc<dyn Fn(&Progress) + Send + Sync>);

impl std::fmt::Debug for ProgressFn {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str("ProgressFn")
    }
}

#[derive(Debug, Clone)]
pub struct SearchConfig {
    /// Parallel runs per generation.
    pub population: usize,
    /// Generations of the evolutionary search after the initial portfolio (0 = portfolio only).
    pub generations: usize,
    /// Rounds of the local search (`improve.rs`).
    pub geometry_generations: usize,
    /// Keep the best candidate of every generation (for an animation).
    pub frames: bool,
    /// Called with the best candidate after every phase.
    pub progress: Option<ProgressFn>,
    /// Seed of the evolutionary search (default: GB_EVO_SEED, then a constant). The same seed
    /// gives the same result.
    pub seed: Option<u64>,
    /// After the search keep improving the result until this flag is set (`improve.rs`).
    pub open_end: Option<std::sync::Arc<std::sync::atomic::AtomicBool>>,
    /// Reserve in mm on top of the clearances that the finished copper gets where there is room
    /// (0 = off, the copper stays at the limit).
    pub air: f64,
    /// Tracks of the default net class push their neighbours aside and grow up to this width in
    /// mm where there is room (0 = off). A class with a target width of its own (`opt` of a
    /// track width rule) grows to that one instead, also with this off.
    pub prefer_width: f64,
    /// What a via is worth in mm of track when the open end judges its results
    /// ([`DEFAULT_OPEN_VIA_COST`]). Lower gives more vias and shorter tracks.
    pub open_via_cost: f64,
    /// Shown the search while it runs: one run of every generation as it lays its copper, one
    /// relaxation, and the best candidate after every phase ([`watch`]).
    pub watch: Option<watch::Watch>,
}

/// The via price of the open end in mm of track: half of what a via weighs in the search
/// before, since connections that may end on a track of their net would pay for fewer vias
/// with long ways.
pub const DEFAULT_OPEN_VIA_COST: f64 = 20.0;

impl SearchConfig {
    /// The seed the search runs with: the one given, else `GB_EVO_SEED`, else a constant.
    pub fn seed_used(&self) -> u64 {
        self.seed.or_else(|| knobs::EVO_SEED.get()).unwrap_or(0x5eed)
    }

    fn stopped(&self) -> bool {
        self.open_end
            .as_ref()
            .is_some_and(|f| f.load(std::sync::atomic::Ordering::Relaxed))
    }

    fn report(&self, phase: &str, c: &Candidate) {
        self.report_at(phase, c, Search::default());
    }

    fn report_at(&self, phase: &str, c: &Candidate, search: Search) {
        self.report_stats(phase, &c.stats, &c.geo, &c.hot, search);
    }

    /// Tells the front end the best candidate after `phase`: its numbers to the progress
    /// callback, its copper to the watch.
    fn report_stats(&self, phase: &str, s: &RunStats, geo: &Geometry, spots: &[geom::Point], search: Search) {
        if let Some(p) = &self.progress {
            (p.0)(&Progress {
                phase: phase.to_string(),
                routed: s.routed,
                conns: s.conns,
                vias: s.vias,
                length: s.length,
                violations: s.violations,
                search,
            });
        }
        if let Some(w) = &self.watch {
            let mut v = watch::View::of(watch::Stage::Best, phase, geo);
            v.spots = spots;
            v.routed = Some((s.routed, s.conns));
            v.violations = s.violations;
            w.show(&v);
        }
    }

    /// The watch for the glimpses of `phase`, for the lead of its runs.
    fn lead(&self, phase: &str) -> Option<watch::Watch> {
        self.watch.as_ref().map(|w| w.at(phase))
    }
}

/// Routing order genome: a key per connection, identified by (net, from pin). Lower routes first.
type Genome = HashMap<(NetId, usize), f64>;

#[derive(Clone)]
struct Candidate {
    stats: RunStats,
    geo: Geometry,
    /// Final connection order and the unrouted connections, for the next genome.
    order: Vec<(NetId, usize)>,
    failed: Vec<(NetId, usize)>,
    /// Nets with clearance violations, as the open end judges them.
    bad_nets: Vec<NetId>,
    /// Where the geometry step left clearance violations.
    hot: Vec<geom::Point>,
    /// The open end's measure of them, see `improve::judge`.
    flaw: f64,
    /// The configuration of this run.
    cfg: RouterConfig,
}

/// What a panic says, for the message of a lost run.
fn panic_text(e: &(dyn std::any::Any + Send)) -> String {
    e.downcast_ref::<&str>()
        .map(|s| s.to_string())
        .or_else(|| e.downcast_ref::<String>().cloned())
        .unwrap_or_default()
}

/// A candidate, and the router as its run left it (none for a lost run).
type Run<'a> = (Candidate, Option<Router<'a>>);

/// One run of the router with `cfg`, in the order of `genome` if there is one.
fn evaluate_kept<'a>(
    board: &'a Board,
    sub: &Substrate,
    cfg: RouterConfig,
    genome: Option<&Genome>,
    generation: usize,
) -> Run<'a> {
    prof::time(prof::Slot::Evaluate, || {
        // a run that trips over an inconsistency of its own topology is lost, not the search
        let run = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            evaluate_inner(board, sub, cfg.clone(), genome, generation)
        }));
        match run {
            Ok((c, r)) => (c, Some(r)),
            Err(e) => {
                eprintln!(
                    "run of seed {} in generation {generation} lost: {}",
                    cfg.seed,
                    panic_text(&*e)
                );
                (lost_run(board, sub, cfg, generation), None)
            }
        }
    })
}

/// The via pass of a winner from the router of its own run. A via pass routes the winner again
/// in its order with its configuration, and only the end of the run, which routes the
/// connections with vias again and keeps what has fewer, does something else: so it is that
/// end on a copy of the winner's router, without routing everything again.
fn via_pass_of<'a>(board: &'a Board, sub: &Substrate, r: &Router<'a>, cfg: RouterConfig, generation: usize) -> Run<'a> {
    prof::time(prof::Slot::Evaluate, || {
        let run = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            let mut r = r.clone();
            let routed = r.via_pass_on(cfg.via_pass);
            debug_hooks(board, &mut r);
            let geo = r.geometry();
            let c = candidate(board, &r, geo, routed, cfg.clone(), generation);
            (c, Some(r))
        }));
        run.unwrap_or_else(|e| {
            eprintln!(
                "run of seed {} in generation {generation} lost: {}",
                cfg.seed,
                panic_text(&*e)
            );
            (lost_run(board, sub, cfg, generation), None)
        })
    })
}

/// A run that did not finish counts as one that routed nothing.
fn lost_run(board: &Board, sub: &Substrate, cfg: RouterConfig, generation: usize) -> Candidate {
    let mut r = Router::new(board, sub, cfg.clone());
    r.plan();
    let order: Vec<(NetId, usize)> = r.conns.iter().map(|c| (c.net, c.from)).collect();
    let stats = RunStats {
        seed: cfg.seed,
        fanout_first: cfg.fanout_first,
        via_cost: cfg.via_cost,
        layer_dirs: cfg.layer_dirs,
        via_pass: cfg.via_pass,
        negotiate: cfg.negotiate,
        generation,
        conns: order.len(),
        routed: 0,
        vias: 0,
        length: 0.0,
        unrouted: order
            .iter()
            .map(|&(n, p)| format!("{} from {}", board.nets[n as usize].name, board.pins[p].name))
            .collect(),
        blocked: Vec::new(),
        violations: None,
        shorts: None,
        skew_need: 0.0,
    };
    Candidate {
        stats,
        geo: Geometry::default(),
        failed: order.clone(),
        order,
        bad_nets: Vec::new(),
        hot: Vec::new(),
        flaw: 0.0,
        cfg,
    }
}

fn evaluate_inner<'a>(
    board: &'a Board,
    sub: &Substrate,
    cfg: RouterConfig,
    genome: Option<&Genome>,
    generation: usize,
) -> (Candidate, Router<'a>) {
    let cfg_used = cfg.clone();
    let mut r = Router::new(board, sub, cfg.clone());
    r.plan();
    if let Some(g) = genome {
        r.reorder(|c| g.get(&(c.net, c.from)).copied().unwrap_or(f64::MAX));
    }
    let mut routed = r.run();
    if board.areas.is_some() {
        routed = r.area_pass();
    }
    debug_hooks(board, &mut r);
    let geo = r.geometry();
    // the run is over: what is done with its router later is not watched as this run
    r.cfg.watch = None;
    (candidate(board, &r, geo, routed, cfg_used, generation), r)
}

/// Count the connections of a run on its copper. The router counts a connection as routed once
/// it has segments, wherever they end: on kept copper of the net that leads nowhere, or on the
/// connection's own side of the net. The copper has the last word, as it has in the last check:
/// every piece of a net beyond its first that the run does not know as open is one connection
/// less. Otherwise such a run wins against one that really connects everything, and the
/// connection is found missing only when nothing can be done about it any more.
fn count_apart(board: &Board, r: &Router, geo: &Geometry, stats: &mut RunStats) {
    count_apart_of(board, r.conns.iter().map(|c| c.net).collect(), geo, stats);
}

/// [`count_apart`] for the nets given.
fn count_apart_of(board: &Board, mut nets: Vec<board::NetId>, geo: &Geometry, stats: &mut RunStats) {
    nets.sort_unstable();
    nets.dedup();
    nets.retain(|&n| !board.areas.as_ref().is_some_and(|a| a.holds(n)));
    // the end of a tap lies on its track only once it is snapped there
    let mut snapped;
    let geo = if geo.tracks.iter().any(|t| t.tap.is_some()) {
        snapped = geo.clone();
        relax::snap_taps(&mut snapped.tracks);
        &snapped
    } else {
        geo
    };
    for (net, pins) in legal::open_in_copper(board, geo, &nets) {
        let net_name = &board.nets[net as usize].name;
        let prefix = format!("{net_name} from ");
        let known = stats.unrouted.iter().filter(|u| u.starts_with(&prefix)).count();
        for &pin in pins.iter().skip(known) {
            let pin = if pin == usize::MAX {
                board.nets[net as usize].pins.first().copied().unwrap_or(0)
            } else {
                pin
            };
            let open = format!("{net_name} from {}", board.pins[pin].name);
            stats.blocked.push((open.clone(), Vec::new()));
            stats.unrouted.push(open);
            stats.routed = stats.routed.saturating_sub(1);
        }
    }
}

/// What a finished router run is worth, with `geo` as its geometry.
fn candidate(
    board: &Board,
    r: &Router,
    geo: Geometry,
    routed: usize,
    cfg: RouterConfig,
    generation: usize,
) -> Candidate {
    let length = geo
        .tracks
        .iter()
        .map(|t| t.pts.windows(2).map(|w| w[0].dist(w[1])).sum::<f64>())
        .sum();
    let unrouted_ids = r.unrouted();
    let unrouted = unrouted_ids
        .iter()
        .map(|&ci| {
            let c = &r.conns[ci];
            format!("{} from {}", board.nets[c.net as usize].name, board.pins[c.from].name)
        })
        .collect();
    // what is in the way of each unrouted connection, for the report
    let blocked = unrouted_ids
        .iter()
        .map(|&ci| {
            let c = &r.conns[ci];
            let mut nets: Vec<&str> = r
                .blockers(ci)
                .into_iter()
                .map(|v| board.nets[r.conns[v].net as usize].name.as_str())
                .collect();
            nets.sort_unstable();
            nets.dedup();
            let name = format!("{} from {}", board.nets[c.net as usize].name, board.pins[c.from].name);
            (name, nets.into_iter().map(str::to_string).collect())
        })
        .collect();
    let stats = RunStats {
        blocked,
        seed: cfg.seed,
        fanout_first: cfg.fanout_first,
        via_cost: cfg.via_cost,
        layer_dirs: cfg.layer_dirs,
        via_pass: cfg.via_pass,
        negotiate: cfg.negotiate,
        generation,
        // what the fill of an area joins stays in the count, see `Router::area_base`
        conns: r.conns.len() + r.area_base,
        routed: routed + r.area_base,
        vias: geo.vias.iter().filter(|v| v.drill > 0.0).count(),
        length,
        unrouted,
        violations: None,
        shorts: None,
        skew_need: skew_need(board, &geo),
    };
    let mut stats = stats;
    count_apart(board, r, &geo, &mut stats);
    Candidate {
        stats,
        geo,
        order: r.conns.iter().map(|c| (c.net, c.from)).collect(),
        failed: unrouted_ids
            .iter()
            .map(|&ci| (r.conns[ci].net, r.conns[ci].from))
            .collect(),
        bad_nets: Vec::new(),
        hot: Vec::new(),
        flaw: 0.0,
        // what is made from the configuration of a candidate later is not its lead again
        cfg: RouterConfig { watch: None, ..cfg },
    }
}

/// The winner of a search, for a measurement that wants its router again
/// ([`rebuild_router`], `examples/band_stage.rs`).
pub struct Winner {
    pub order: Vec<(NetId, usize)>,
    pub cfg: RouterConfig,
    /// After the geometry stage, before the finishing steps.
    pub before_finish: Geometry,
    pub finished: Geometry,
}

/// Set by a measurement: every search then leaves its winner in [`WINNERS`].
pub static KEEP_WINNERS: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);
pub static WINNERS: std::sync::Mutex<Vec<Winner>> = std::sync::Mutex::new(Vec::new());

/// The router of a winner again, from its order and configuration.
pub fn rebuild_router<'a>(board: &'a Board, sub: &Substrate, w: &Winner) -> Router<'a> {
    let identity: Genome = w.order.iter().enumerate().map(|(i, &k)| (k, i as f64)).collect();
    let mut r = Router::new(board, sub, w.cfg.clone());
    r.plan();
    r.reorder(|c| identity.get(&(c.net, c.from)).copied().unwrap_or(f64::MAX));
    r.run();
    r
}

/// Environment controlled debugging output of a finished router run.
fn debug_hooks(board: &Board, r: &mut Router) {
    if let Some(pin) = knobs::WHY.text() {
        // trace the search of the first unrouted connection from this pin
        if let Some(ci) = r
            .unrouted()
            .into_iter()
            .find(|&ci| board.pins[r.conns[ci].from].name == pin)
        {
            *r.trace.lock().unwrap() = Some(Vec::new());
            r.route_one(ci);
            let t = r.trace.lock().unwrap().take().unwrap_or_default();
            eprintln!("why {pin}: {} expansions", t.len());
            let _ = std::fs::write(
                "/tmp/gb-why.txt",
                t.iter()
                    .map(|(p, l)| format!("{} {} {}", p.x, p.y, l))
                    .collect::<Vec<_>>()
                    .join("\n"),
            );
        }
    }
    if knobs::log(knobs::Log::Validate) {
        let v = r.validate();
        eprintln!("validate: {} problems", v.len());
        for l in v.iter().take(15) {
            eprintln!("  {l}");
        }
    }
    if knobs::log(knobs::Log::Vias) {
        for l in r.debug_via_pairs() {
            eprintln!("{l}");
        }
        for l in r.debug_vias(12) {
            eprintln!("{l}");
        }
    }
    if knobs::log(knobs::Log::Corridors) {
        for l in r.debug_corridors(15) {
            eprintln!("{l}");
        }
    }
    if knobs::log(knobs::Log::Intersections) {
        for l in r.debug_intersections(12) {
            eprintln!("{l}");
        }
    }
}

/// Small deterministic random source (splitmix64).
struct Rng(u64);

impl Rng {
    fn next(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        z ^ (z >> 31)
    }
    fn unit(&mut self) -> f64 {
        (self.next() >> 11) as f64 / (1u64 << 53) as f64
    }
}

/// A mutant of the best candidate's order: failed connections move forward by a random
/// amount, a few random connections are shuffled locally.
fn mutate(best: &Candidate, rng: &mut Rng) -> Genome {
    let n = best.order.len().max(1) as f64;
    let mut g: Genome = best.order.iter().enumerate().map(|(i, &k)| (k, i as f64)).collect();
    for k in &best.failed {
        if let Some(v) = g.get_mut(k) {
            *v -= n * (0.2 + 0.8 * rng.unit());
        }
    }
    let shuffles = 1 + (rng.next() % (n as u64 / 20 + 2)) as usize;
    let keys: Vec<(NetId, usize)> = best.order.clone();
    if keys.is_empty() {
        return g;
    }
    for _ in 0..shuffles {
        let k = keys[(rng.next() % keys.len() as u64) as usize];
        if let Some(v) = g.get_mut(&k) {
            *v += (rng.unit() - 0.5) * n * 0.3;
        }
    }
    g
}

/// Give way radius of [`finish_nets`] in mm when nothing else is asked for: the same as the
/// plugin's *Finish selected nets*.
pub const DEFAULT_GIVE: f64 = 8.0;

/// One try of [`finish_nets`].
#[derive(Debug, Clone, PartialEq)]
pub struct GiveTry {
    /// Radius in mm around the pins of the open connections (0: the first try, nothing gave way).
    pub radius: f64,
    /// Nets that gave way.
    pub given: usize,
    /// Connections left open, and clearance violations.
    pub open: usize,
    pub violations: usize,
}

/// The try that [`finish_nets`] keeps.
pub struct Finished<T> {
    /// The board of the result: the nets asked for and those that gave way have connections,
    /// the others are copper.
    pub board: Board,
    pub sub: Substrate,
    pub res: RouteResult,
    /// What the route of that try returned besides.
    pub extra: T,
    /// The nets whose unlocked copper gave way: the result replaces it.
    pub given: std::collections::BTreeSet<String>,
    /// Every try in order, and the one kept.
    pub tries: Vec<GiveTry>,
    pub kept: usize,
}

/// Route only `nets` on a board with kept copper (all nets if it is empty); the rest stays. With
/// `shove` the unlocked tracks of the other nets are part of the topology and shift aside where a
/// new connection needs the room ([`Board::soften`]). If a connection of `nets` still finds no
/// way, the unlocked tracks of other nets near its pins give way and are routed again, within 2,
/// 4, 8 ... mm up to `give` (0: nothing gives way). The try with the fewest open connections,
/// then the fewest clearance violations is kept; on a tie the earlier one, it moves less. So
/// giving way can only help: a try that breaks a net that gave way loses against the one before.
///
/// `route` runs a try with the search it is given. With an open end in `search` and something
/// that may give way, the tries run without it and the one kept runs again open ended: the same
/// search first, so the open end goes on from where that try ended. A stop before that keeps the
/// try, and so does an open end that ends worse (a stop in its search part). With nothing to give
/// way the only try runs open ended right away.
pub fn finish_nets<T>(
    board: &Board,
    nets: &[String],
    shove: bool,
    give: f64,
    search: &SearchConfig,
    route: impl Fn(&Board, &SearchConfig) -> (Substrate, RouteResult, T),
) -> Finished<T> {
    let mut given = std::collections::BTreeSet::new();
    let mut radius = 0.0;
    let mut tries: Vec<GiveTry> = Vec::new();
    let mut kept: Option<Finished<T>> = None;
    let open_later = search.open_end.is_some() && give > 0.0;
    let without = SearchConfig {
        open_end: None,
        ..search.clone()
    };
    let try_search = if open_later { &without } else { search };
    let measure = |b: &Board, res: &RouteResult| (res.stats.unrouted.len(), check::check(b, &res.geometry).len());
    loop {
        let mut b = board.only_nets(nets, &given);
        if shove {
            b.soften(nets);
        }
        b.set_exits();
        let (sub, res, extra) = route(&b, try_search);
        let (open, violations) = measure(&b, &res);
        let t = GiveTry {
            radius,
            given: given.len(),
            open,
            violations,
        };
        // around what was asked for; a net that gave way must not widen the circle
        let asked: Vec<String> = res
            .stats
            .unrouted
            .iter()
            .filter(|u| nets.iter().any(|n| u.starts_with(&format!("{n} from "))))
            .cloned()
            .collect();
        let better = kept.as_ref().is_none_or(|k| {
            let best = &tries[k.kept];
            (t.open, t.violations) < (best.open, best.violations)
        });
        tries.push(t);
        if better {
            kept = Some(Finished {
                board: b,
                sub,
                res,
                extra,
                given: given.clone(),
                tries: Vec::new(),
                kept: tries.len() - 1,
            });
        }
        if asked.is_empty() || give <= 0.0 {
            break;
        }
        // the circle grows until it takes in nets that can give way: a net without two pins
        // could not be routed again
        let before = given.len();
        while given.len() == before && radius < give {
            radius = (radius * 2.0).max(2.0).min(give);
            given.extend(board.nets_near_pins(&asked, radius).into_iter().filter(|n| {
                !nets.contains(n)
                    && board
                        .net_id(n)
                        .is_some_and(|id| board.nets[id as usize].pins.len() >= 2)
            }));
        }
        if given.len() == before {
            break;
        }
    }
    let mut k = kept.expect("one try at least");
    if open_later && !search.stopped() {
        let (sub, res, extra) = route(&k.board, search);
        let best = &tries[k.kept];
        if measure(&k.board, &res) <= (best.open, best.violations) {
            (k.sub, k.res, k.extra) = (sub, res, extra);
        }
    }
    k.tries = tries;
    k
}

/// Route a board (see [`route_fixed`]). With movable parts and clearance problems left, parts
/// next to the problems are shifted and the whole search runs again on the shifted board, for
/// a few placement rounds; the best result over all rounds wins. At the end the layer changes
/// of current paths get the vias they need ([`relax::stitch_vias`]; `GB_STITCH=0`: off).
pub fn route_board(
    board: &Board,
    sub_cfg: &SubstrateConfig,
    base: &RouterConfig,
    search: &SearchConfig,
) -> (Substrate, RouteResult) {
    let (sub, mut res) = place_and_route(board, sub_cfg, base, search);
    let moved;
    let b = if res.offsets.is_empty() {
        board
    } else {
        moved = board.with_offsets(&res.offsets);
        &moved
    };
    // a layer change of a current path was one via with the room of all its vias up to here
    // (`RouterConfig::via_room`): now it gets them, in every geometry that leaves this function
    let set = relax::set_clusters(b, &mut res.geometry);
    if set > 0 {
        eprintln!("current paths: {set} vias set in the room their layer changes kept");
    }
    res.stats.vias += set;
    for (stats, geo) in &mut res.alternatives {
        stats.vias += relax::set_clusters(b, geo);
    }
    for (_, geo, _) in &mut res.frames {
        relax::set_clusters(b, geo);
    }
    if knobs::STITCH.on() {
        // nothing moves any more; what makes a new clearance problem is not kept
        let mut geo = res.geometry.clone();
        let added = relax::stitch_vias(b, &mut geo);
        if added > 0 {
            let clearances = |g: &Geometry| check::check(b, g).iter().filter(|v| !v.is_width()).count();
            if clearances(&geo) <= clearances(&res.geometry) {
                eprintln!("current paths: {added} vias added next to their layer changes");
                res.geometry = geo;
                res.stats.vias += added;
            }
        }
    }
    (sub, res)
}

/// What a placement round is judged on: connections routed, the cost, the places of the
/// clearance problems, the pins of the open connections, and the problems a new search would
/// have to solve.
struct PlaceScore {
    routed: usize,
    cost: f64,
    spots: Vec<geom::Point>,
    open: Vec<geom::Point>,
    problems: usize,
    /// The clearance problems with their nets, for [`floes::forces`].
    squeezed: Vec<floes::Squeeze>,
    /// The length of the copper as it lies.
    length: f64,
}

impl PlaceScore {
    fn of(b: &Board, r: &RouteResult) -> PlaceScore {
        // on the pads as the last steps of the search saw them (`exit::release_unused`)
        let free = exit::release_unused(b, &r.geometry);
        let v = check::check(free.as_ref().unwrap_or(b), &r.geometry);
        let shorts = v.iter().filter(|x| x.actual <= 0.0).count();
        // the length of the copper as it lies: a round that keeps the topology changes nothing
        // else, and the search and the round have to be measured alike
        let length: f64 = r
            .geometry
            .tracks
            .iter()
            .map(|t| t.pts.windows(2).map(|w| w[0].dist(w[1])).sum::<f64>())
            .sum();
        let cost = r.stats.cost()
            + (length - r.stats.length) * LENGTH_WEIGHT
            + v.len() as f64 * 1000.0
            + shorts as f64 * 5000.0;
        PlaceScore {
            routed: r.stats.routed,
            cost,
            // one squeezed place is one problem, however many pieces of copper the check names
            problems: check::spots(&v).len() + r.stats.unrouted.len(),
            spots: v.iter().map(|x| x.at).collect(),
            open: open_pins(b, &r.stats.unrouted),
            // a track too narrow for its current is no question of room between parts
            squeezed: v
                .iter()
                .filter(|x| !x.is_width())
                .map(|x| floes::Squeeze { at: x.at, nets: x.nets })
                .collect(),
            length,
        }
    }

    /// The places that ask for room: clearance problems, and the pins of open connections,
    /// where the parts around may step aside to let a track out.
    fn hot(&self) -> Vec<geom::Point> {
        self.spots.iter().chain(&self.open).copied().collect()
    }

    fn better_than(&self, o: &PlaceScore) -> bool {
        self.routed > o.routed || (self.routed == o.routed && self.cost < o.cost - 1e-6)
    }
}

/// One placement round for room with the topology kept ([`floes`]): the clearance spots and
/// open pins of `best` push the parts as `push` says, from the placement `offsets`, and they
/// drift in small steps while the copper follows. Returns where the parts were meant to go, the result as far as they got, and
/// its score. None if no part has a reason to move.
#[allow(clippy::too_many_arguments)]
fn drift_round(
    board: &Board,
    sub_cfg: &SubstrateConfig,
    base: &RouterConfig,
    fl: &[floes::Floe],
    push: &floes::Push,
    offsets: &HashMap<String, geom::Point>,
    best: &RouteResult,
    score: &PlaceScore,
    name: &str,
    watch: Option<&watch::Watch>,
) -> Option<(HashMap<String, geom::Point>, RouteResult, PlaceScore)> {
    let cur = board.with_offsets(offsets);
    let forces = floes::forces(&cur, fl, &best.geometry, &score.squeezed, &score.open);
    let next = floes::targets(board, &cur, fl, offsets, &forces, push)?;
    let t0 = std::time::Instant::now();
    let d = floes::drift(
        board,
        fl,
        offsets,
        &next,
        &best.geometry,
        &score.hot(),
        push.reach,
        sub_cfg,
        &relax::RelaxConfig {
            // a spot that asks for room needs the copper settled to go away
            iterations: knobs::FLOE_IT.num(),
            // as the search relaxed it, but for the vias on planes: with `via_edge` the tracks
            // would leave the pads another way than they do, and the first step would be
            // judged on that
            via_planes: true,
            ..Default::default()
        },
        &mut |g, at| {
            if let Some(w) = watch {
                w.set_moved(at);
                w.show(&watch::View::of(watch::Stage::Best, name, g));
            }
        },
    );
    let moved = board.with_offsets(&d.offsets);
    let mut geometry = d.geo;
    // the relaxation of the steps drew every track taut on its own again: the pairs close up
    // once more, as at the end of the search
    if base.pair_pull > 0.0 && knobs::ZIP.on() && d.steps > 0 {
        pairs::zip(&moved, &mut geometry);
    }
    let mut quick = RouteResult {
        geometry,
        stats: best.stats.clone(),
        portfolio: Vec::new(),
        frames: Vec::new(),
        offsets: d.offsets.clone(),
        alternatives: Vec::new(),
    };
    let qs = PlaceScore::of(&moved, &quick);
    quick.stats.length = qs.length;
    eprintln!(
        "{name}: {} parts drifted up to {:.2} mm in {} of {} steps ({} shoved through copper, {} stopped short), {} problems (best {}), {:.0} mm (best {:.0}), {:.1} s",
        d.moved,
        d.longest,
        d.steps,
        d.planned,
        d.shoved.len(),
        d.stuck.len(),
        qs.problems,
        score.problems,
        qs.length,
        score.length,
        t0.elapsed().as_secs_f64()
    );
    if knobs::FLOE_LOG.on() {
        eprintln!(
            "  cost {:.2} (best {:.2}), {} findings (best {})",
            qs.cost,
            score.cost,
            qs.spots.len(),
            score.spots.len()
        );
        for (part, why) in &d.stuck {
            eprintln!("  {part} stopped: {why}");
        }
    }
    Some((next, quick, qs))
}

/// What [`drift_with_bands`] reached: the offsets of the parts, the board and substrate with
/// them, and the copper there.
struct BandDrift {
    offsets: HashMap<String, geom::Point>,
    board: Board,
    sub: Substrate,
    geo: Geometry,
}

/// The parts of `board` drift on the relaxed copper `geo` of a search ([`floes`]): the tracks
/// that bend around a part and those that pull at it move it, in rounds, until a round makes
/// the copper less than 1 % shorter (`GB_FLOE_GAIN`). The topology is kept and no round may leave more
/// findings than the copper came with. This runs before the finishing steps of the search: the
/// finished copper is no fixed point of the relaxation, and a step on it could not be judged.
/// `seen` gets the round and the copper after every step. None if nothing moved.
fn drift_with_bands(
    board: &Board,
    sub_cfg: &SubstrateConfig,
    geo: &Geometry,
    seen: &mut dyn FnMut(usize, &Geometry, &HashMap<String, geom::Point>),
) -> Option<BandDrift> {
    let fl = floes::floes(board);
    let push = floes::Push::of(board);
    if push.band_step <= 0.0 || fl.is_empty() {
        return None;
    }
    let cfg = relax::RelaxConfig {
        iterations: knobs::FLOE_BAND_IT.num(),
        via_planes: true,
        ..Default::default()
    };
    let count = |b: &Board, g: &Geometry| {
        let free = exit::release_unused(b, g);
        let v = check::check(free.as_ref().unwrap_or(b), g);
        // a problem inside one part moves with it, and its pieces are no measure
        let n = v.iter().filter(|x| !floes::own_affair(b, x.at, x.nets)).count();
        (n, v.iter().filter(|x| x.actual <= 0.0).count())
    };
    let length = |g: &Geometry| -> f64 {
        g.tracks
            .iter()
            .map(|t| t.pts.windows(2).map(|w| w[0].dist(w[1])).sum::<f64>())
            .sum()
    };
    let before = count(board, geo);
    let mut len = length(geo);
    let mut offsets: HashMap<String, geom::Point> = HashMap::new();
    let mut g = geo.clone();
    // a part goes `max_step` per round at most: a long reach gets the rounds to use it, and
    // the rounds end anyway when one gains little
    let rounds = knobs::FLOE_ROUNDS
        .num::<usize>()
        .max((push.reach / push.max_step.max(1e-9)).ceil() as usize);
    // and whoever gives the parts a long way wants them to take it: the gain that is worth
    // another round shrinks with the reach beyond 2 mm
    let worth = knobs::FLOE_GAIN.num::<f64>() * (2.0 / push.reach.max(1e-9)).min(1.0);
    for round in 1..=rounds {
        let t0 = std::time::Instant::now();
        let cur = board.with_offsets(&offsets);
        let forces = floes::forces(&cur, &fl, &g, &[], &[]);
        let Some(next) = floes::targets(board, &cur, &fl, &offsets, &forces, &push) else {
            break;
        };
        let d = floes::drift(
            board,
            &fl,
            &offsets,
            &next,
            &g,
            &[],
            push.reach,
            sub_cfg,
            &cfg,
            &mut |g, at| seen(round, g, at),
        );
        let moved = board.with_offsets(&d.offsets);
        let (l, c) = (length(&d.geo), count(&moved, &d.geo));
        eprintln!(
            "drift round {round}: {} parts drifted up to {:.2} mm in {} of {} steps ({} shoved through copper, {} stopped short), {} findings (before {}), {:.0} mm (before {:.0}), {:.1} s",
            d.moved,
            d.longest,
            d.steps,
            d.planned,
            d.shoved.len(),
            d.stuck.len(),
            c.0,
            before.0,
            l,
            len,
            t0.elapsed().as_secs_f64()
        );
        if knobs::FLOE_LOG.on() {
            for (part, why) in &d.stuck {
                eprintln!("  {part} stopped: {why}");
            }
        }
        if d.steps == 0 || c.0 > before.0 || c.1 > before.1 || l >= len {
            break;
        }
        let gained = 1.0 - l / len.max(1e-9);
        offsets = d.offsets;
        g = d.geo;
        len = l;
        if gained < worth {
            break;
        }
    }
    if offsets.values().all(|o| o.len() < 1e-9) {
        return None;
    }
    let moved = board.with_offsets(&offsets);
    let sub = Substrate::build(&moved, sub_cfg);
    Some(BandDrift {
        offsets,
        board: moved,
        sub,
        geo: g,
    })
}

/// [`route_board`] up to the vias of the current paths.
///
/// With movable parts the copper pushes them ([`floes`]). Where the board lets its parts drift
/// (`Board::drift`), the search itself has moved them on its relaxed copper already
/// ([`drift_with_bands`]). Here the rounds for room follow, on the finished copper and with
/// the topology kept: the places with a clearance problem and the pins of open connections
/// push the parts around them away, the parts drift in small steps and shove each other along,
/// and a round that makes the board better is kept. A round that solves nothing may route the
/// board anew on the shifted parts (`GB_PLACE_SEARCHES` times, and only for a handful of
/// problems on a board where a search is cheap); after that the spots push twice as hard, once.
fn place_and_route(
    board: &Board,
    sub_cfg: &SubstrateConfig,
    base: &RouterConfig,
    search: &SearchConfig,
) -> (Substrate, RouteResult) {
    let (sub, res) = route_fixed(board, sub_cfg, base, search);
    if board.movable.is_empty() || search.geometry_generations == 0 {
        return (sub, res);
    }
    let rounds: usize = knobs::PLACE_ROUNDS.num();
    let mut searches: i32 = knobs::PLACE_SEARCHES.num();
    let fl = floes::floes(board);
    let push = floes::Push::of(board);
    // the search may have let the parts drift already (`drift_with_bands`)
    let mut offsets: HashMap<String, geom::Point> = res.offsets.clone();
    let mut best_score = PlaceScore::of(&board.with_offsets(&offsets), &res);
    let mut best = (sub, res);
    // GB_PLACE_AFTER_STOP: an open end that was stopped still gets the rounds that keep the
    // topology
    let after_stop = search.open_end.is_some() && knobs::PLACE_AFTER_STOP.on();
    let halted = || search.stopped() && !after_stop;
    // the watch draws the parts where the copper of its views lies
    let show_parts = |at: &HashMap<String, geom::Point>| {
        if let Some(w) = &search.watch {
            w.set_moved(at);
        }
    };
    show_parts(&offsets);
    if let Some(w) = &search.watch {
        // of two searches the one that counts is not always the one shown last
        w.show(&watch::View::of(watch::Stage::Best, "search", &best.1.geometry));
    }
    let report = |name: &str, best: &(Substrate, RouteResult), score: &PlaceScore| {
        show_parts(&best.1.offsets);
        let mut st = best.1.stats.clone();
        st.violations = Some(score.spots.len());
        search.report_stats(name, &st, &best.1.geometry, &score.hot(), Search::default());
    };
    // how hard the spots push: doubled after a round that reached nothing
    let mut gain = 1.0;
    let mut round = 0;
    while round < rounds && !best_score.hot().is_empty() && !halted() {
        round += 1;
        let name = format!("placement round {round}");
        let room = floes::Push {
            press_step: push.press_step * gain,
            band_step: 0.0,
            ..push.clone()
        };
        let Some((next, quick, qs)) = drift_round(
            board,
            sub_cfg,
            base,
            &fl,
            &room,
            &offsets,
            &best.1,
            &best_score,
            &name,
            search.watch.as_ref(),
        ) else {
            break;
        };
        // the steps showed the parts on their way: back to where the best result has them
        show_parts(&offsets);
        if qs.better_than(&best_score) {
            // a round that solved nothing only made the copper a little shorter: it is kept,
            // and the spots that are left push harder next time
            let solved = qs.problems < best_score.problems;
            offsets = quick.offsets.clone();
            best = (Substrate::build(&board.with_offsets(&offsets), sub_cfg), quick);
            best_score = qs;
            report(&name, &best, &best_score);
            if solved {
                gain = 1.0;
                continue;
            }
        }
        // a full new search pays off only for a handful of local problems, and only on boards
        // where a search is not expensive; otherwise the drift above is all there is.
        // By board size and not by the clock: the result must not depend on the machine.
        if searches > 0 && best_score.problems <= 20 && best.1.stats.conns <= 400 && !search.stopped() {
            searches -= 1;
            // the parts stay where the round put them: a drift in that search would start
            // from there and not from the file
            let mut moved = board.with_offsets(&next);
            moved.drift = false;
            show_parts(&next);
            let (sub, mut res) = route_fixed(&moved, sub_cfg, base, search);
            res.offsets = next.clone();
            show_parts(&offsets);
            let sc = PlaceScore::of(&moved, &res);
            eprintln!(
                "{name}: routed anew on the shifted parts, {}/{} routed, {} problems (best {})",
                res.stats.routed, res.stats.conns, sc.problems, best_score.problems
            );
            // the next round starts from the best result, with its placement: the drift moves
            // the copper of that result and needs the offsets it was routed with
            if sc.better_than(&best_score) {
                offsets = next;
                best_score = sc;
                best = (sub, res);
                gain = 1.0;
                report(&name, &best, &best_score);
                continue;
            }
        }
        if gain >= 2.0 {
            break;
        }
        gain *= 2.0;
    }
    best
}

/// Cost of a relaxed candidate. A short is much worse than a clearance a little too small: it
/// weighs six violations.
fn full_cost(c: &Candidate) -> f64 {
    c.stats.cost() + c.stats.violations.unwrap_or(0) as f64 * 1000.0 + c.stats.shorts.unwrap_or(0) as f64 * 5000.0
}

/// Cost of a relaxed candidate that the local search goes on from: a finding is worth a via, a
/// short six.
fn start_cost(c: &Candidate) -> f64 {
    let findings = c.stats.violations.unwrap_or(0) + 5 * c.stats.shorts.unwrap_or(0);
    c.stats.cost() + findings as f64 * VIA_WEIGHT
}

/// Rounds of the negotiation of the runs that negotiate on their own.
pub const AUTO_NEGOTIATE: usize = 20;

/// The via price of a run that negotiates, as a factor on the one of a plain run. The plain run
/// lays every connection once and at a high price leaves many open; a negotiation comes back to
/// them, so it can ask for a via what it is worth in the result.
const NEGOTIATED_VIA: f64 = 3.0;

/// One full search on a fixed placement: build the substrate once, run a portfolio of router
/// configurations in parallel, then improve the best routing order in generations of mutants
/// (completion first, then vias, then length). The winner is relaxed into its final geometry.
pub fn route_fixed(
    board: &Board,
    sub_cfg: &SubstrateConfig,
    base: &RouterConfig,
    search: &SearchConfig,
) -> (Substrate, RouteResult) {
    let mut with_patterns;
    let base = if base.patterns.is_none() && (base.share_fanouts || base.decaps_first || base.row_moves > 0.0) {
        with_patterns = base.clone();
        with_patterns.patterns = Some(std::sync::Arc::new(patterns::find(board)));
        &with_patterns
    } else {
        base
    };
    let sub = Substrate::build(board, sub_cfg);
    let pop = search.population.max(1);
    // Runs that negotiate and plain ones side by side: the first complete the dense boards and
    // need far fewer vias, the plain ones take a fraction of their time and win where there are
    // more connections than room. A soft copper board does not negotiate, its router cannot.
    let mixed = base.negotiate == 0 && knobs::AUTO_NEGOTIATE.on() && board.soft.chains.is_empty();
    // a via into an area is the short way there, and a high price would talk the pads out of it
    let dear = board.areas.is_none();
    let configs: Vec<RouterConfig> = (0..pop)
        .map(|i| {
            let negotiate = if mixed && i % 4 != 3 {
                AUTO_NEGOTIATE
            } else {
                base.negotiate
            };
            // the via cost is part of the search: spread it around the configured value
            let spread = [1.0, 1.0, 0.6, 1.6, 0.8, 1.3][(i / 2) % 6];
            RouterConfig {
                seed: i as u64,
                fanout_first: i % 2 == 0,
                negotiate,
                via_cost: base.via_cost * spread * if dear && negotiate > 0 { NEGOTIATED_VIA } else { 1.0 },
                // the via pass comes later, on the finalists alone
                via_pass: 0.0,
                // and so are the layer directions: every third run uses them, if there is a
                // choice of layers
                layer_dirs: if (i % 3 == 2 || knobs::DIRS_ALL.on()) && board.routing_layers().iter().count() > 1 {
                    base.layer_dirs
                } else {
                    0.0
                },
                watch: if i == 0 { search.lead("portfolio") } else { None },
                ..base.clone()
            }
        })
        .collect();
    let mut frames: Vec<(String, Geometry, bool)> = Vec::new();
    let label = |c: &Candidate, what: &str| {
        format!(
            "{what}: {}/{} routed, {} vias, {:.0} mm{}",
            c.stats.routed,
            c.stats.conns,
            c.stats.vias,
            c.stats.length,
            c.stats
                .violations
                .map(|v| format!(", {v} violations"))
                .unwrap_or_default()
        )
    };
    // the best few candidates go through the geometry step at the end, with their routers
    let keep: usize = knobs::FINALISTS.num::<usize>().max(1);
    let rank = |v: &mut Vec<Run>| {
        v.sort_by(|a, b| a.0.stats.cost().total_cmp(&b.0.stats.cost()));
        v.truncate(keep);
    };
    let mut finalists: Vec<Run> = configs
        .into_par_iter()
        .with_max_len(1)
        .map(|cfg| evaluate_kept(board, &sub, cfg, None, 0))
        .collect();
    let mut portfolio: Vec<RunStats> = finalists.iter().map(|c| c.0.stats.clone()).collect();
    rank(&mut finalists);
    search.report("portfolio", &finalists[0].0);
    if search.frames {
        let best = &finalists[0].0;
        frames.push((label(best, "portfolio"), best.geo.clone(), false));
    }
    let mut rng = Rng(search.seed_used());
    // The fill of an area is no part of the topology the local search works on, so a board with
    // areas does without it and gets as many generations of whole boards more.
    let (generations, rounds) = if board.areas.is_some() {
        (search.generations + search.geometry_generations, 0)
    } else {
        (search.generations, search.geometry_generations)
    };
    for generation in 1..=generations {
        let best = &finalists[0].0;
        // for the last connections; vias and length are the work of the local search, where
        // there is one
        if best.failed.is_empty() && (rounds > 0 || generation > 2) {
            break;
        }
        let before = best.stats.routed;
        let genomes: Vec<Genome> = (0..pop).map(|_| mutate(best, &mut rng)).collect();
        let cfg = RouterConfig {
            seed: 0,
            ..best.cfg.clone()
        };
        let lead = search.lead(&format!("generation {generation}"));
        let next: Vec<Run> = genomes
            .par_iter()
            .with_max_len(1)
            .enumerate()
            .map(|(i, g)| {
                let cfg = RouterConfig {
                    watch: lead.clone().filter(|_| i == 0),
                    ..cfg.clone()
                };
                evaluate_kept(board, &sub, cfg, Some(g), generation)
            })
            .collect();
        portfolio.extend(next.iter().map(|c| c.0.stats.clone()));
        finalists.extend(next);
        rank(&mut finalists);
        let best = &finalists[0].0;
        search.report(&format!("generation {generation}"), best);
        if search.frames {
            frames.push((
                label(best, &format!("generation {generation}")),
                best.geo.clone(),
                false,
            ));
        }
        if rounds > 0 && best.stats.routed == before {
            // more connections than this order search can place
            break;
        }
    }
    if knobs::NO_RELAX.on() {
        let best = finalists.swap_remove(0).0;
        return (
            sub,
            RouteResult {
                geometry: best.geo,
                stats: best.stats,
                portfolio,
                frames,
                offsets: HashMap::new(),
                alternatives: Vec::new(),
            },
        );
    }
    let full_relax = relax::RelaxConfig::default();
    // A candidate is judged on the board its finishing steps will see: an exit piece that none
    // of its tracks took is no copper there (`exit::release_unused`). On the board of the search
    // a track pressed against such a piece counts as a violation that is gone in the end, and
    // two pads that only their unused pieces join count as connected. Both differ from
    // candidate to candidate, and a choice by them is a choice by what will not be there.
    let judge = |c: &mut Candidate, geo: &Geometry| -> Vec<check::Violation> {
        let free = exit::release_unused(board, geo);
        let seen = free.as_ref().unwrap_or(board);
        if free.is_some() {
            count_apart_of(seen, c.order.iter().map(|o| o.0).collect(), geo, &mut c.stats);
        }
        prof::time(prof::Slot::Check, || check::check(seen, geo))
    };
    let geo_eval_with = |mut c: Candidate, cfg: &relax::RelaxConfig| -> Candidate {
        relax::relax(board, &sub, &mut c.geo, cfg);
        let geo = std::mem::take(&mut c.geo);
        let v = judge(&mut c, &geo);
        c.geo = geo;
        c.stats.violations = Some(v.len());
        c.stats.shorts = Some(v.iter().filter(|x| x.actual <= 0.0).count());
        c.hot = v.iter().map(|x| x.at).collect();
        c
    };
    let polish = relax::RelaxConfig {
        tension: 0.0,
        ..full_relax.clone()
    };
    // a few clearance spots are often left that more rounds without tension resolve
    let polished = |c: Candidate, lead: Option<watch::Watch>| -> Candidate {
        if c.stats.violations.unwrap_or(0) == 0 || knobs::NO_POLISH.on() {
            return c;
        }
        let cfg = relax::RelaxConfig {
            watch: lead,
            ..polish.clone()
        };
        let p = geo_eval_with(c.clone(), &cfg);
        if full_cost(&p) < full_cost(&c) { p } else { c }
    };
    // The finalists of the best completion: first the via pass on the router of the run, then
    // their geometry.
    let top = finalists[0].0.stats.routed;
    finalists.retain(|c| c.0.stats.routed == top);
    let lead = search.lead("geometry");
    let mut judged: Vec<Run> = finalists
        .into_par_iter()
        .with_max_len(1)
        .enumerate()
        .map(|(i, (mut c, mut router))| {
            if base.via_pass > 0.0
                && c.stats.vias > 0
                && let Some(r) = &router
            {
                let cfg = RouterConfig {
                    via_pass: base.via_pass,
                    ..c.cfg.clone()
                };
                let (fewer, passed) = via_pass_of(board, &sub, r, cfg, c.stats.generation);
                if fewer.stats.routed >= c.stats.routed && fewer.stats.vias < c.stats.vias {
                    (c, router) = (fewer, passed);
                }
            }
            let cfg = relax::RelaxConfig {
                watch: lead.clone().filter(|_| i == 0),
                ..full_relax.clone()
            };
            (geo_eval_with(c, &cfg), router)
        })
        .collect();
    portfolio.extend(judged.iter().map(|c| c.0.stats.clone()));
    let open = search.open_end.is_some();
    let goes_on = (rounds > 0 || open) && judged[0].1.is_some();
    // the local search resolves most findings within a round, and takes long over vias and length
    let price = |c: &Candidate| if goes_on { start_cost(c) } else { full_cost(c) };
    judged.sort_by(|a, b| price(&a.0).total_cmp(&price(&b.0)));
    // The runners-up. The numbers of the choice are taken before the finishing steps, and
    // those take away nine tenths of the findings of one candidate and a fifth of another's.
    // So the best few are finished as well, and the finished results decide (below).
    let mut rivals: Vec<Candidate> = judged.split_off(1).into_iter().map(|c| c.0).collect();
    rivals.truncate(knobs::RIVALS.num());
    let (mut best, mut router) = judged.pop().unwrap();
    search.report("geometry", &best);
    if search.frames {
        frames.push((label(&best, "geometry"), best.geo.clone(), true));
    }
    // The local search: small parts of the copper are laid again, many at a time, and what is
    // better stays. It goes on from the topology and the relaxed copper of the winner.
    let mut others = Vec::new();
    if (rounds > 0 || open)
        && best.stats.conns > 0
        && let Some(r) = router.take()
    {
        (best, others) = improve::run(board, &sub, search, best, r, rounds, &mut rng, &mut |c, generation| {
            if search.frames {
                frames.push((label(c, &format!("generation {generation}")), c.geo.clone(), true));
            }
        });
    } else {
        best = polished(best, search.lead("polish"));
        search.report("polish", &best);
    }
    // a class of its own grows only to the target its rules give it, and the width of a pair
    // is its impedance
    let pairs: Vec<NetId> = board.diff_pairs().into_iter().flat_map(|(a, b)| [a, b]).collect();
    let target = |n: NetId| board.target_width(n, search.prefer_width, &pairs);
    let grows = (0..board.nets.len() as NetId).any(|n| target(n) > 0.0);
    // room first: these steps relax again
    let prepare = |board: &Board, sub: &Substrate, mut best: Candidate, report: bool| -> Candidate {
        if search.air > 0.0 {
            if let Some(c) = improve::give_air(board, sub, &best, search.air) {
                best = c;
                if report {
                    search.report("air", &best);
                }
            }
        }
        if grows {
            if let Some(c) = improve::make_room(board, sub, &best, target, search.air / 2.0) {
                best = c;
                if report {
                    search.report("room", &best);
                }
            }
        }
        best
    };
    // the steps on the finished copper, with the arcs around pivots before them or without
    let tail = |board: &Board, sub: &Substrate, mut best: Candidate, arcs: bool| -> Candidate {
        // the last form of the tracks: arcs around their pivots and tangent lines
        if arcs {
            relax::pivot_pass(board, sub, &mut best.geo);
        }
        // tracks as wide as the surroundings allow; a net that gets a new violation by it falls back
        let plain = best.geo.clone();
        let known: std::collections::HashSet<(NetId, Option<NetId>)> =
            check::check(board, &plain).iter().map(|v| v.nets).collect();
        relax::widen_necks(board, sub, &mut best.geo);
        for _ in 0..4 {
            let bad: Vec<NetId> = check::check(board, &best.geo)
                .iter()
                .filter(|v| !known.contains(&v.nets))
                .flat_map(|v| [Some(v.nets.0), v.nets.1])
                .flatten()
                .collect();
            if bad.is_empty() {
                break;
            }
            for (t, p) in best
                .geo
                .tracks
                .iter_mut()
                .zip(&plain.tracks)
                .filter(|(t, _)| bad.contains(&t.net))
            {
                if board.class_of(t.net).min_width.is_some() {
                    // a cut piece out of the zone may not be narrow: the track as it was
                    *t = p.clone();
                } else {
                    let neck = t.neck_w;
                    t.fitted.iter_mut().for_each(|f| f.1 = neck);
                }
            }
        }
        // the known pairs above may have got more spots; the open end does not give back what it won
        if open && check::check(board, &best.geo).len() > check::check(board, &plain).len() {
            best.geo = plain;
        }
        if grows {
            let plain = best.geo.clone();
            relax::prefer_width(board, sub, &mut best.geo, target, search.air / 2.0);
            if check::check(board, &best.geo).len() > check::check(board, &plain).len() {
                best.geo = plain;
            }
        }
        // the pairs the search pulled together close up to their gap where nothing is between
        if base.pair_pull > 0.0 && knobs::ZIP.on() {
            let zipped = pairs::zip(board, &mut best.geo);
            if knobs::log(knobs::Log::Zip) {
                eprintln!("zip {zipped:?}");
            }
        }
        if knobs::TAPER.on()
            && let Some(g) = improve::taper_spots(board, &best.geo)
        {
            best.geo = g;
        }
        best
    };
    // An exit piece that no track of the winner took is no copper. From here on the pads are
    // without those pieces, so the steps below see the room as it is. A track that the search
    // left too near to such a piece was pressed against copper that is not there: the nets of
    // those spots get the rounds without tension of the polish to use the room, while the rest
    // of the board sleeps and moves only where they push. The alternatives of the open end keep
    // the board of the search.
    // Before that the parts drift on the relaxed copper of the winner (`drift_with_bands`), and
    // the winner goes on with the board as the drift left it. The runners-up and the
    // alternatives stay on the placement of the search; the open end, whose alternatives must
    // lie on the same parts as its result, does without the drift.
    let whole = board;
    // the watch draws the parts where the copper of its views lies: where they lay when this
    // search began, and from there by what the drift adds
    let entry = search.watch.as_ref().map(|w| w.moved());
    let show_parts = |at: Option<&HashMap<String, geom::Point>>| {
        if let (Some(w), Some(entry)) = (&search.watch, &entry) {
            let mut all = entry.clone();
            for (r, d) in at.into_iter().flatten() {
                let e = all.entry(r.clone()).or_default();
                *e = *e + *d;
            }
            w.set_moved(&all);
        }
    };
    let drifted = (!open && board.drift && !board.movable.is_empty() && search.geometry_generations > 0)
        .then(|| {
            // every step of the parts to the watch
            let mut shown = best.clone();
            drift_with_bands(board, sub_cfg, &best.geo, &mut |round, g, at| {
                if search.watch.is_some() {
                    show_parts(Some(at));
                    shown.geo = g.clone();
                    search.report(&format!("drift round {round}"), &shown);
                }
            })
        })
        .flatten();
    show_parts(drifted.as_ref().map(|d| &d.offsets));
    if let Some(d) = &drifted {
        best.geo = d.geo.clone();
        let free = exit::release_unused(&d.board, &best.geo);
        let v = check::check(free.as_ref().unwrap_or(&d.board), &best.geo);
        best.stats.violations = Some(v.len());
        best.stats.shorts = Some(v.iter().filter(|x| x.actual <= 0.0).count());
        best.stats.length = best
            .geo
            .tracks
            .iter()
            .map(|t| t.pts.windows(2).map(|w| w[0].dist(w[1])).sum::<f64>())
            .sum();
        best.hot = v.iter().map(|x| x.at).collect();
        search.report("drift", &best);
    }
    let mut on_drift = drifted.is_some();
    let (board, win_sub) = drifted.as_ref().map_or((whole, &sub), |d| (&d.board, &d.sub));
    let released = exit::release_unused(board, &best.geo).map(|free| {
        let sub = Substrate::build(&free, sub_cfg);
        (free, sub)
    });
    if let Some((free, free_sub)) = &released {
        let before = check::check(free, &best.geo);
        let pressed: Vec<NetId> = check::check(board, &best.geo)
            .iter()
            .filter(|v| {
                !before
                    .iter()
                    .any(|w| w.nets == v.nets && w.at == v.at && w.actual == v.actual)
            })
            .flat_map(|v| [Some(v.nets.0), v.nets.1])
            .flatten()
            .collect();
        if !pressed.is_empty() {
            let polish = relax::RelaxConfig {
                tension: 0.0,
                ..full_relax.clone()
            };
            let mut g = best.geo.clone();
            g.tracks.iter_mut().for_each(|t| t.resting = !pressed.contains(&t.net));
            g.vias.iter_mut().for_each(|v| v.resting = !pressed.contains(&v.net));
            relax::relax(free, free_sub, &mut g, &polish);
            g.tracks
                .iter_mut()
                .zip(&best.geo.tracks)
                .for_each(|(t, o)| t.resting = o.resting);
            g.vias
                .iter_mut()
                .zip(&best.geo.vias)
                .for_each(|(v, o)| v.resting = o.resting);
            let after = check::check(free, &g).len();
            if after < before.len() {
                best.geo = g;
                best.stats.violations = Some(after);
                search.report("exits given back", &best);
            }
        }
    }
    let board = released.as_ref().map_or(board, |r| &r.0);
    let free_sub = released.as_ref().map_or(win_sub, |r| &r.1);
    let kept = KEEP_WINNERS
        .load(std::sync::atomic::Ordering::Relaxed)
        .then(|| (best.order.clone(), best.cfg.clone(), best.geo.clone()));
    // tracks with a clearance problem at their pad go back onto the middle of their fine pitch
    // pad, one by one, where that leaves fewer problems
    let exits = |board: &Board, mut best: Candidate| -> (Candidate, usize, usize) {
        let mut now = check::check(board, &best.geo);
        let mut straightened = 0;
        for ti in 0..best.geo.tracks.len() {
            let t = &best.geo.tracks[ti];
            let (Some(&first), Some(&last)) = (t.pts.first(), t.pts.last()) else {
                continue;
            };
            let near = |v: &check::Violation| {
                (v.nets.0 == t.net || v.nets.1 == Some(t.net)) && (v.at.dist(first) < 1.5 || v.at.dist(last) < 1.5)
            };
            if !now.iter().any(near) {
                continue;
            }
            let mut g = best.geo.clone();
            if relax::straighten_exits(board, &mut g, Some(ti)) > 0 {
                let after = check::check(board, &g);
                if after.len() < now.len() {
                    best.stats.violations = Some(after.len());
                    best.geo = g;
                    now = after;
                    straightened += 1;
                }
            }
        }
        let left = now.len();
        (best, straightened, left)
    };
    // The arcs around pivots are judged at the very end. The steps after them start from other
    // copper and each keeps what its own check likes, so the end with the arcs is not bound by
    // the end without them. Where it has more clearance findings, more spots or more width
    // findings, the copper without the arcs is finished instead and gets the pass last, where
    // nothing follows it and its own check bounds it.
    let score = |board: &Board, g: &Geometry| -> [usize; 3] {
        let all = check::check(board, g);
        let clear: Vec<check::Violation> = all.iter().filter(|v| !v.is_width()).cloned().collect();
        [clear.len(), check::spots(&clear).len(), all.len() - clear.len()]
    };
    let finish = |board: &Board, sub: &Substrate, best: Candidate, winner: bool| -> Candidate {
        let best = prepare(board, sub, best, winner);
        let last = |c: Candidate, arcs: bool| -> (Candidate, usize, usize) {
            let c = tail(board, sub, c, arcs);
            if winner { exits(board, c) } else { (c, 0, 0) }
        };
        let (best, straightened, left) = if !knobs::PIVOT_ARCS.on() {
            last(best, false)
        } else {
            let with = last(best.clone(), true);
            let a = score(board, &with.0.geo);
            if a == [0; 3] {
                with
            } else {
                let mut plain = last(best, false);
                let b = score(board, &plain.0.geo);
                if a.iter().zip(&b).all(|(a, b)| a <= b) {
                    with
                } else {
                    pivot::LAST_INSTEAD.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                    relax::pivot_pass(board, sub, &mut plain.0.geo);
                    plain
                }
            }
        };
        if straightened > 0 {
            eprintln!("pad exits: {straightened} tracks back on the middle of their pads, {left} violations left");
        }
        best
    };
    let best = finish(board, free_sub, best, true);
    // The finished runners-up against the finished winner, each on its own board without its
    // unused exit pieces: open connections on the copper first, then the findings of the check.
    // The open end has made its own choice among its mutants and keeps it.
    let finished = |b: &Board, mut c: Candidate| -> (Candidate, (usize, f64)) {
        count_apart_of(b, c.order.iter().map(|o| o.0).collect(), &c.geo, &mut c.stats);
        let v = check::check(b, &c.geo);
        let shorts = v.iter().filter(|x| x.actual <= 0.0).count();
        c.stats.violations = Some(v.len());
        c.stats.shorts = Some(shorts);
        let open = c.stats.conns.saturating_sub(c.stats.routed);
        (c, (open, (v.len() + 5 * shorts) as f64))
    };
    let (mut best, mut best_key) = finished(board, best);
    if !open {
        for rival in std::mem::take(&mut rivals) {
            if best_key == (0, 0.0) {
                break;
            }
            let polished = polished(rival, None);
            let own = exit::release_unused(whole, &polished.geo).map(|free| {
                let sub = Substrate::build(&free, sub_cfg);
                (free, sub)
            });
            let (b, s) = own.as_ref().map_or((whole, &sub), |r| (&r.0, &r.1));
            let (c, key) = finished(b, finish(b, s, polished, true));
            if key < best_key {
                best = c;
                best_key = key;
                on_drift = false;
                show_parts(None);
                search.report("runner-up", &best);
            }
        }
    }
    if let Some((order, cfg, before_finish)) = kept {
        WINNERS.lock().unwrap().push(Winner {
            order,
            cfg,
            before_finish,
            finished: best.geo.clone(),
        });
    }
    let alternatives = others
        .into_iter()
        .map(|c| {
            let c = finish(whole, &sub, c, false);
            (c.stats, c.geo)
        })
        .collect();
    // the next search starts with the parts where this one found them
    show_parts(None);
    let (sub, offsets) = match drifted {
        Some(d) if on_drift => (d.sub, d.offsets),
        _ => (sub, HashMap::new()),
    };
    (
        sub,
        RouteResult {
            geometry: best.geo,
            stats: best.stats,
            portfolio,
            frames,
            offsets,
            alternatives,
        },
    )
}

/// The geometry of `geo` (routed on `from`) with every track end and via that sits on a pad
/// moved along with that pad's footprint on `to` (same board, other offsets).
pub(crate) fn follow_parts(from: &Board, to: &Board, geo: &Geometry) -> Geometry {
    // the moved pad under p (its obstacles on `from`) and where p goes with it
    let pad_at = |p: geom::Point, net: NetId| -> Option<(&[usize], geom::Point)> {
        from.pins.iter().zip(&to.pins).find_map(|(a, b)| {
            (a.net == net
                && a.pos.dist(b.pos) >= 1e-9
                && a.obstacles
                    .iter()
                    .any(|&o| from.obstacles[o].shape.dist_to_point(p) < 1e-6))
            .then(|| (a.obstacles.as_slice(), p + (b.pos - a.pos)))
        })
    };
    let on = |obs: &[usize], p: geom::Point| obs.iter().any(|&o| from.obstacles[o].shape.dist_to_point(p) < 1e-6);
    let shift = |p: geom::Point, net: NetId| pad_at(p, net).map_or(p, |x| x.1);
    let mut g = geo.clone();
    for t in &mut g.tracks {
        // neck zones go with the part they belong to
        for nk in &mut t.necks {
            if let Some((a, b)) = from
                .pins
                .iter()
                .zip(&to.pins)
                .find(|(a, b)| a.pos.dist(b.pos) > 1e-9 && nk.contains(a.pos))
            {
                let d = b.pos - a.pos;
                *nk = geom::Rect {
                    min: nk.min + d,
                    max: nk.max + d,
                };
            }
        }
        let n = t.pts.len();
        if n == 0 {
            continue;
        }
        let (pa, pb) = (pad_at(t.pts[0], t.net), pad_at(t.pts[n - 1], t.net));
        let da = pa.map_or(geom::Point::default(), |x| x.1 - t.pts[0]);
        let db = pb.map_or(geom::Point::default(), |x| x.1 - t.pts[n - 1]);
        if da.len() + db.len() == 0.0 {
            continue;
        }
        let pts = t.pts.clone();
        let mut at = vec![0.0; n];
        for i in 1..n {
            at[i] = at[i - 1] + pts[i].dist(pts[i - 1]);
        }
        let len = at[n - 1].max(1e-9);
        // the part of the track on the pad moves with the pad as a whole: a narrow pad holds a
        // track as wide as itself only on its middle line
        let a0 = pa.map_or(0.0, |(obs, _)| {
            (0..n).take_while(|&i| on(obs, pts[i])).last().map_or(0.0, |i| at[i])
        });
        let b0 = pb.map_or(len, |(obs, _)| {
            (0..n)
                .rev()
                .take_while(|&i| on(obs, pts[i]))
                .last()
                .map_or(len, |i| at[i])
        });
        let (a0, b0) = if a0 < b0 { (a0, b0) } else { (0.0, len) };
        // spread the rest of the end moves along the track so that it does not kink at the pad
        let reach = (b0 - a0).min(1.0).max(1e-9);
        let fade = |x: f64| if x <= 0.0 { 1.0 } else { (1.0 - x / reach).max(0.0) };
        for i in 0..n {
            t.pts[i] = pts[i] + da * fade(at[i] - a0) + db * fade(b0 - at[i]);
        }
        t.elems.clear();
    }
    for v in &mut g.vias {
        v.at = shift(v.at, v.net);
    }
    g
}

/// The pins open connections start from (`unrouted` as [`RunStats`] names them), on `b`.
fn open_pins(b: &Board, unrouted: &[String]) -> Vec<geom::Point> {
    unrouted
        .iter()
        .filter_map(|u| u.rsplit_once(" from ").map(|x| x.1))
        .filter_map(|pin| b.pins.iter().find(|p| p.name == pin).map(|p| p.pos))
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A run that says it routed everything while its copper leaves the net in two pieces has
    /// one connection less; one that knows the connection open is not counted twice, and
    /// copper that joins the pins leaves the count alone.
    #[test]
    fn a_run_is_counted_on_its_copper() {
        let b = topo::tests::two_pad_board();
        let sub = Substrate::build(&b, &SubstrateConfig::default());
        let mut r = Router::new(&b, &sub, RouterConfig::default());
        r.plan();
        let all = || RunStats {
            conns: 1,
            routed: 1,
            ..Default::default()
        };
        let apart = Geometry {
            tracks: Vec::new(),
            vias: Vec::new(),
        };
        let mut st = all();
        count_apart(&b, &r, &apart, &mut st);
        assert_eq!((st.routed, st.unrouted.len()), (0, 1), "{:?}", st.unrouted);
        count_apart(&b, &r, &apart, &mut st);
        assert_eq!((st.routed, st.unrouted.len()), (0, 1), "counted once");
        let mut joined = apart.clone();
        let mut t = check::tests::line((2.0, 5.0), (8.0, 5.0), 0);
        t.width = 0.2;
        t.neck_w = 0.2;
        joined.tracks.push(t);
        let mut st = all();
        count_apart(&b, &r, &joined, &mut st);
        assert_eq!((st.routed, st.unrouted.len()), (1, 0), "{:?}", st.unrouted);
    }
    use crate::geom::pt;

    /// The track that ends on P1 pulls it towards its other end: the part drifts within its
    /// reach, the copper gets shorter and stays clean. Without drift nothing moves.
    #[test]
    fn the_bands_let_a_part_drift() {
        let (mut b, geo) = floes::tests::board();
        let cfg = SubstrateConfig::default();
        assert!(drift_with_bands(&b, &cfg, &geo, &mut |_, _, _| {}).is_none());
        b.drift = true;
        let length = |g: &Geometry| -> f64 {
            g.tracks
                .iter()
                .map(|t| t.pts.windows(2).map(|w| w[0].dist(w[1])).sum::<f64>())
                .sum()
        };
        let d = drift_with_bands(&b, &cfg, &geo, &mut |_, _, _| {}).expect("the part drifts");
        let p1 = d.offsets["P1"];
        assert!(p1.x < -0.2 && p1.len() <= b.move_reach + 1e-9, "{p1:?}");
        assert!(length(&d.geo) < length(&geo) - 0.2);
        assert!(check::check(&d.board, &d.geo).len() <= check::check(&b, &geo).len());
    }

    /// A part moves sideways: the piece of its track on the pad goes along as a whole and stays
    /// on the middle line of the pad, only the rest of the track bends.
    #[test]
    fn the_track_on_a_moved_pad_stays_on_its_middle() {
        let from = crate::topo::tests::two_pad_board();
        let mut to = from.clone();
        to.pins[0].pos = to.pins[0].pos + pt(0.0, -0.05);
        let mut t = crate::check::tests::line((2.0, 5.0), (8.0, 5.0), 0);
        t.pts = (0..=60).map(|i| pt(2.0 + 0.1 * i as f64, 5.0)).collect();
        let geo = Geometry {
            tracks: vec![t],
            vias: Vec::new(),
        };
        let g = follow_parts(&from, &to, &geo);
        let pts = &g.tracks[0].pts;
        // the pad reaches to x 2.5
        for p in pts.iter().filter(|p| p.x <= 2.5 + 1e-9) {
            assert!((p.y - 4.95).abs() < 1e-9, "{p:?}");
        }
        assert!(pts.iter().all(|p| p.y <= 5.0 + 1e-12 && p.y >= 4.95 - 1e-12));
        assert!((pts[30].y - 5.0).abs() < 1e-9, "the far part stays: {:?}", pts[30]);
        assert!((pts[60].y - 5.0).abs() < 1e-9);
    }
}
