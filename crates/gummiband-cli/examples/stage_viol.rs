//! Where do the clearance findings of a relaxed candidate come from?
//! Usage: stage_viol BOARD [--settle N] [--list]
//! One unrelaxed routing from a small search (GB_NO_RELAX), then the relaxation without the
//! shortcuts (the chains as the rounds leave them), with further settle rounds, and with the
//! shortcuts. The spots of the own check per stage, and which of them the shortcuts made.

use gummiband_core::check::{self, Violation};
use gummiband_core::relax::{RelaxConfig, relax};
use gummiband_core::route::RouterConfig;
use gummiband_core::topo::SubstrateConfig;
use gummiband_core::{SearchConfig, route_board};

fn show(board: &gummiband_core::board::Board, name: &str, v: &[Violation], list: bool) {
    let clr: Vec<&Violation> = v.iter().filter(|x| !x.is_current() && !x.is_width()).collect();
    let mut kinds = std::collections::BTreeMap::<String, usize>::new();
    for x in &clr {
        *kinds
            .entry(x.what.split(' ').next().unwrap_or("").to_string())
            .or_default() += 1;
    }
    let hist = [0.002, 0.005, 0.01, 0.03, 0.1, f64::INFINITY]
        .iter()
        .scan(0.0, |lo, &hi| {
            let n = clr
                .iter()
                .filter(|x| (*lo..hi).contains(&(x.required - x.actual)))
                .count();
            *lo = hi;
            Some(n)
        })
        .collect::<Vec<_>>();
    let own: Vec<Violation> = clr.iter().map(|x| (*x).clone()).collect();
    println!(
        "{name}: {} pieces at {} spots, {kinds:?}, missing <2 <5 <10 <30 <100 more um: {hist:?}",
        clr.len(),
        check::spots(&own).len()
    );
    if list {
        for x in &clr {
            let n = |n: Option<u32>| n.map_or("-".to_string(), |n| board.nets[n as usize].name.clone());
            println!(
                "    {:<14} {:>6.1} um short at {:.3},{:.3}  {} ~ {}",
                x.what.split(' ').next().unwrap_or(""),
                (x.required - x.actual) * 1e3,
                x.at.x,
                x.at.y,
                n(Some(x.nets.0)),
                n(x.nets.1)
            );
        }
    }
}

fn main() -> anyhow::Result<()> {
    unsafe { std::env::set_var("GB_NO_RELAX", "1") };
    let args: Vec<String> = std::env::args().collect();
    let list = args.iter().any(|a| a == "--list");
    let settle: usize = args
        .iter()
        .position(|a| a == "--settle")
        .and_then(|i| args.get(i + 1)?.parse().ok())
        .unwrap_or(400);
    let kb = gummiband_kicad::read_board(std::path::Path::new(&args[1]), &Default::default())?;
    let search = SearchConfig {
        population: 4,
        generations: 1,
        geometry_generations: 0,
        frames: false,
        watch: None,
        progress: None,
        seed: None,
        open_end: None,
        air: 0.0,
        prefer_width: 0.0,
        open_via_cost: gummiband_core::DEFAULT_OPEN_VIA_COST,
    };
    let (sub, res) = route_board(
        &kb.board,
        &SubstrateConfig::default(),
        &RouterConfig::default(),
        &search,
    );
    println!(
        "routed {}/{}, {} vias",
        res.stats.routed,
        res.stats.conns,
        res.geometry.vias.len()
    );
    let d = RelaxConfig::default();
    for (name, cfg) in [
        (
            "chains",
            RelaxConfig {
                taut: false,
                ..d.clone()
            },
        ),
        (
            "chains settled",
            RelaxConfig {
                taut: false,
                settle,
                ..d.clone()
            },
        ),
        (
            "taut",
            RelaxConfig {
                taut: true,
                ..d.clone()
            },
        ),
        (
            "taut settled",
            RelaxConfig {
                taut: true,
                settle,
                ..d.clone()
            },
        ),
    ] {
        let mut g = res.geometry.clone();
        relax(&kb.board, &sub, &mut g, &cfg);
        show(&kb.board, name, &check::check(&kb.board, &g), list);
    }
    Ok(())
}
