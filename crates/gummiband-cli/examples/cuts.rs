//! Do the clearance spots of a routed board lie where the search let more tracks through a
//! cut than fit? Routes the board, builds the router of the winner again and lists the mesh
//! edges over capacity and the second diagonals of triangle pairs that overflow
//! (`Router::flip_cuts_over`), then says for every spot of the own check, after the geometry
//! stage and on the finished copper, whether such a cut lies at it.
//! Usage: cuts BOARD [--seed N] [--runs N] [--generations N] [--geometry-generations N] [--list]
use std::path::Path;
use std::sync::atomic::Ordering;

use gummiband_app::{Hooks, RouteOptions, route_file};
use gummiband_core::check::{self, Violation};
use gummiband_core::geom::Point;
use gummiband_core::realize::Geometry;

type Cut = (usize, Point, f64, f64, Vec<u32>, bool);

fn main() -> anyhow::Result<()> {
    let args: Vec<String> = std::env::args().collect();
    let flag = |name: &str| {
        args.iter()
            .position(|a| a == name)
            .and_then(|i| args.get(i + 1).cloned())
    };
    let list = args.iter().any(|a| a == "--list");
    let d = RouteOptions::default();
    let opts = RouteOptions {
        seed: flag("--seed").map(|s| s.parse()).transpose()?,
        runs: flag("--runs").map(|s| s.parse()).transpose()?.or(d.runs),
        generations: flag("--generations").map(|s| s.parse()).transpose()?.or(d.generations),
        geometry_generations: flag("--geometry-generations")
            .map(|s| s.parse())
            .transpose()?
            .or(d.geometry_generations),
        move_parts: Some(false),
        ..d
    };
    let board = Path::new(&args[1]);
    let name = board.file_stem().unwrap().to_string_lossy().to_string();
    let scratch = std::env::temp_dir().join(format!("cuts-{}-{name}.kicad_pcb", std::process::id()));
    gummiband_core::KEEP_WINNERS.store(true, Ordering::Relaxed);
    let outcome = route_file(board, &scratch, &opts, &Hooks::default())?;
    let routed = &outcome.routed;
    let b = &routed.board;
    let fin = &routed.res.geometry;
    let winners = std::mem::take(&mut *gummiband_core::WINNERS.lock().unwrap());
    let same = |a: &Geometry, b: &Geometry| {
        a.tracks.len() == b.tracks.len() && a.tracks.iter().zip(&b.tracks).all(|(x, y)| x.pts == y.pts)
    };
    let w = winners
        .iter()
        .rev()
        .find(|w| same(&w.finished, fin))
        .or(winners.last())
        .expect("a search ran");
    let matched = same(&w.finished, fin);
    let r = gummiband_core::rebuild_router(b, &routed.sub, w);
    let first = r.geometry();
    let rebuilt = first.tracks.len() == w.before_finish.tracks.len() && first.vias.len() == w.before_finish.vias.len();
    let flips: Vec<Cut> = r.flip_cuts_over();
    let edges: Vec<Cut> = r.edges_over();
    let net = |n: u32| b.nets[n as usize].name.clone();
    println!(
        "{name}: {}/{} routed, winner matched {matched}, rebuilt {rebuilt}; {} mesh edges over, {} second diagonals over ({} with an end of an own net)",
        routed.res.stats.routed,
        routed.res.stats.conns,
        edges.len(),
        flips.len(),
        flips.iter().filter(|c| c.5).count()
    );
    for (stage, geo) in [("after the geometry stage", &w.before_finish), ("finished", fin)] {
        let v: Vec<Violation> = check::check(&routed.board.without_exits(), geo)
            .into_iter()
            .filter(|v| !v.is_width())
            .collect();
        let v = if stage == "finished" {
            routed.violations.iter().filter(|v| !v.is_width()).cloned().collect()
        } else {
            v
        };
        let spots = check::spots(&v);
        let mut count = [0usize; 4];
        for s in &spots {
            let at = |cuts: &[Cut], own: bool| {
                cuts.iter()
                    .filter(|c| c.5 == own && c.1.dist(s.at) < 0.8)
                    .filter(|c| c.4.contains(&s.nets.0) || s.nets.1.is_some_and(|n| c.4.contains(&n)))
                    .map(|c| c.2)
                    .fold(None, |a: Option<f64>, x| Some(a.map_or(x, |a| a.max(x))))
            };
            let (k, over) = if let Some(o) = at(&flips, false) {
                (0, o)
            } else if let Some(o) = at(&edges, false) {
                (1, o)
            } else if let Some(o) = at(&flips, true) {
                (2, o)
            } else {
                (3, 0.0)
            };
            count[k] += 1;
            if list {
                println!(
                    "    {:.3},{:.3} {} ~ {} missing {:.1} um: {} (over by {:.1} um)",
                    s.at.x,
                    s.at.y,
                    net(s.nets.0),
                    s.nets.1.map_or("-".into(), net),
                    s.missing * 1e3,
                    [
                        "second diagonal",
                        "mesh edge",
                        "second diagonal at own copper",
                        "no cut"
                    ][k],
                    over * 1e3
                );
            }
        }
        println!(
            "  {stage}: {} pieces at {} spots; at a second diagonal over {}, at a mesh edge over {}, at a diagonal with own copper {}, at no cut {}",
            v.len(),
            spots.len(),
            count[0],
            count[1],
            count[2],
            count[3]
        );
    }
    if list {
        for (what, cuts) in [("edge", &edges), ("diagonal", &flips)] {
            for c in cuts.iter() {
                let nets: Vec<String> = c.4.iter().map(|&n| net(n)).collect();
                println!(
                    "    {what} L{} {:.3},{:.3} len {:.3} over {:.1} um own {} {nets:?}",
                    c.0,
                    c.1.x,
                    c.1.y,
                    c.3,
                    c.2 * 1e3,
                    c.5
                );
            }
        }
    }
    let _ = std::fs::remove_file(&scratch);
    Ok(())
}
