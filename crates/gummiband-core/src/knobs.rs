//! Every environment variable the router reads, in one table, with the accessors the code uses.
//!
//! The variables are for development and measurements: logs, switches that turn a default
//! behaviour off for a comparison, and knobs of experiments. They are no stable interface and
//! may change or go with any commit. `docs/ENVIRONMENT.md` is printed from this table (see
//! [`markdown`]); a test keeps the two the same.
//!
//! A variable is read once, the first time its accessor is called, and stays as it was for the
//! life of the process: the reads are cheap in hot paths, and a run cannot change under its own
//! feet. A program that sets a variable for itself (`examples/relax_bench.rs`) has to do so
//! before the first route. Nothing else in the core, kicad and place crates reads the
//! environment; variables that are not the router's own (`HOME`, KiCad's path variables) go
//! through [`foreign`], which does not cache.

use std::str::FromStr;
use std::sync::OnceLock;

/// What a variable is for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Kind {
    /// Output for the developer on stderr or into a file; the routed board stays the same.
    Log,
    /// Turns off (or back on) a behaviour that is on by default, for comparisons.
    Switch,
    /// A knob of an experiment or a measurement: a constant under test, an idea that is off by
    /// default, a seed or a limit for a benchmark.
    Experiment,
}

impl Kind {
    pub fn name(self) -> &'static str {
        match self {
            Kind::Log => "log",
            Kind::Switch => "switch",
            Kind::Experiment => "experiment",
        }
    }
}

/// How the value of a variable is understood. The rules differ from variable to variable for
/// historical reasons; each keeps the one it always had.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Read {
    /// On when the variable is set, to any value (also `0` or the empty string).
    Set,
    /// On unless the variable is exactly `0`; on when unset.
    NotZero,
    /// A number; the default of the table holds when the variable is unset or does not parse.
    Num,
    /// A value the reading code interprets (a name, a path, a list, a number whose default
    /// depends on the run).
    Value,
}

impl Read {
    /// The rule in words, for the documentation.
    pub fn words(self) -> &'static str {
        match self {
            Read::Set => "set to anything",
            Read::NotZero => "`0` turns it off",
            Read::Num => "number",
            Read::Value => "value",
        }
    }
}

/// One environment variable.
#[derive(Debug)]
pub struct Knob {
    pub name: &'static str,
    pub kind: Kind,
    pub read: Read,
    /// The state without the variable, in words or as the number that then holds.
    pub default: &'static str,
    /// One line on what it does.
    pub doc: &'static str,
    cell: OnceLock<Option<String>>,
}

/// Whether a flag is on for this value of its variable.
fn flag(read: Read, raw: Option<&str>) -> bool {
    match read {
        Read::Set => raw.is_some(),
        Read::NotZero => raw != Some("0"),
        Read::Num | Read::Value => unreachable!("not a flag"),
    }
}

impl Knob {
    const fn new(name: &'static str, kind: Kind, read: Read, default: &'static str, doc: &'static str) -> Knob {
        Knob {
            name,
            kind,
            read,
            default,
            doc,
            cell: OnceLock::new(),
        }
    }

    /// The value as the process was started with it; a value that is not Unicode counts as unset.
    pub fn text(&'static self) -> Option<&'static str> {
        self.cell.get_or_init(|| std::env::var(self.name).ok()).as_deref()
    }

    /// For a flag ([`Read::Set`], [`Read::NotZero`]): whether it is on.
    pub fn on(&'static self) -> bool {
        flag(self.read, self.text())
    }

    /// The value as a number, if the variable is set and parses as one.
    pub fn get<T: FromStr>(&'static self) -> Option<T> {
        self.text().and_then(|v| v.parse().ok())
    }

    /// For a number with a fixed default ([`Read::Num`]): the value, or the default of the table.
    pub fn num<T: FromStr>(&'static self) -> T {
        debug_assert_eq!(self.read, Read::Num, "{}", self.name);
        self.get().unwrap_or_else(|| {
            self.default
                .parse()
                .unwrap_or_else(|_| panic!("the default of {} is no number of this type", self.name))
        })
    }
}

/// A variable that is not the router's own (`HOME`, `APPDATA`, a path variable of KiCad named in
/// a library table). Read from the environment at every call.
pub fn foreign(name: &str) -> Option<String> {
    std::env::var(name).ok()
}

/// A topic of `GB_LOG`: one kind of debug output on stderr.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Log {
    Open,
    Pair,
    Tune,
    Neg,
    Zip,
    Plane,
    Octo,
    Vias,
    Corridors,
    Intersections,
    Timing,
    Validate,
    ValidateEach,
    Areas,
    Current,
}

/// A topic of `GB_LOG` with its name in the list.
#[derive(Debug)]
pub struct Topic {
    pub log: Log,
    pub name: &'static str,
    /// The variable that switched this output on before 2026-11-10, without its `GB_`: a search
    /// of the sources for variable names finds only the ones that are read.
    pub was: &'static str,
    pub doc: &'static str,
}

/// The topics of `GB_LOG`, in the order of the documentation.
pub static TOPICS: &[Topic] = &[
    Topic {
        log: Log::Open,
        name: "open",
        was: "OPEN_LOG",
        doc: "The open end: one line per generation, side branches, merges, the rounds that make room.",
    },
    Topic {
        log: Log::Pair,
        name: "pair",
        was: "PAIR_LOG",
        doc: "Differential pairs: breakouts, joints, and joins of the two tracks that found no short way.",
    },
    Topic {
        log: Log::Tune,
        name: "tune",
        was: "TUNE_LOG",
        doc: "Length tuning: the rounds that make room for the meanders.",
    },
    Topic {
        log: Log::Neg,
        name: "neg",
        was: "NEG_LOG",
        doc: "Negotiated routing: conflicts and open connections round by round.",
    },
    Topic {
        log: Log::Zip,
        name: "zip",
        was: "ZIP_LOG",
        doc: "What closing up the pairs at the end (`pairs::zip`) did.",
    },
    Topic {
        log: Log::Plane,
        name: "plane",
        was: "PLANE_LOG",
        doc: "The open end says when a new via would leave the plane of its net.",
    },
    Topic {
        log: Log::Octo,
        name: "octo",
        was: "OCTO_DEBUG",
        doc: "`--angles 45`: the pieces that stay at their angle, and what is in their way.",
    },
    Topic {
        log: Log::Vias,
        name: "vias",
        was: "DEBUG_VIAS",
        doc: "After a router run: via pairs and vias of the topology.",
    },
    Topic {
        log: Log::Corridors,
        name: "corridors",
        was: "DEBUG_CORRIDOR",
        doc: "After a router run: corridors of the topology.",
    },
    Topic {
        log: Log::Intersections,
        name: "intersections",
        was: "DEBUG_X",
        doc: "After a router run: intersections in the topology.",
    },
    Topic {
        log: Log::Timing,
        name: "timing",
        was: "TIMING",
        doc: "Cumulative phase timers and work counters at the end of a route, and the split of each relaxation.",
    },
    Topic {
        log: Log::Validate,
        name: "validate",
        was: "VALIDATE",
        doc: "After a router run: check the inner state of the router and print the problems.",
    },
    Topic {
        log: Log::ValidateEach,
        name: "validate-each",
        was: "VALIDATE_EACH",
        doc: "Check the inner state after every routed connection and print the one that broke it (slow).",
    },
    Topic {
        log: Log::Areas,
        name: "areas",
        was: "",
        doc: "`areas fill`, in the last check: every track of a net left to its fill with its two ends and whether each is held, and the track ends that are taken back.",
    },
    Topic {
        log: Log::Current,
        name: "current",
        was: "",
        doc: "The layer changes of current paths that kept the room of their vias: per via whether it got them, and what was in the way where it did not.",
    },
];

/// The topics a value of `GB_LOG` turns on, as a bit per [`Log`], and the names it has that are
/// no topic. Topics are separated by commas; `all` is every topic.
fn topics_of(raw: &str) -> (u32, Vec<&str>) {
    let mut mask = 0;
    let mut unknown = Vec::new();
    for w in raw.split(',').map(str::trim).filter(|w| !w.is_empty()) {
        if w == "all" {
            mask |= TOPICS.iter().fold(0, |m, t| m | 1 << t.log as u32);
        } else if let Some(t) = TOPICS.iter().find(|t| t.name == w) {
            mask |= 1 << t.log as u32;
        } else {
            unknown.push(w);
        }
    }
    (mask, unknown)
}

/// Whether `GB_LOG` asks for this topic. A name in the list that is no topic gets one warning
/// on stderr.
pub fn log(topic: Log) -> bool {
    static MASK: OnceLock<u32> = OnceLock::new();
    let mask = *MASK.get_or_init(|| {
        let (mask, unknown) = topics_of(LOG.text().unwrap_or_default());
        if !unknown.is_empty() {
            let names: Vec<&str> = TOPICS.iter().map(|t| t.name).collect();
            eprintln!(
                "warning: GB_LOG: no topic {} (topics: {}, all)",
                unknown.join(", "),
                names.join(", ")
            );
        }
        mask
    });
    mask & (1 << topic as u32) != 0
}

macro_rules! knobs {
    ($($id:ident = $name:literal, $kind:ident, $read:ident, $default:literal, $doc:literal;)*) => {
        $(
            #[doc = $doc]
            pub static $id: Knob = Knob::new($name, Kind::$kind, Read::$read, $default, $doc);
        )*
        /// All variables, in the order of the documentation.
        pub static TABLE: &[&Knob] = &[$(&$id),*];
    };
}

knobs! {
    // logs
    LOG = "GB_LOG", Log, Value, "none",
        "Comma separated topics of debug output on stderr, see the list of topics; `all` turns every topic on.";
    WHY = "GB_WHY", Log, Value, "unset",
        "A pin name (`U1.3`): trace the search of the first open connection from this pin into `/tmp/gb-why.txt`; `--svg` draws it.";
    MUTANT_LOG = "GB_MUTANT_LOG", Log, Value, "unset",
        "A file path: the open end writes one line of JSON per mutant (why it ended, what it changed).";
    NEAR = "GB_NEAR", Log, Value, "unset",
        "CLI `route`: `x,y[,radius]` in mm lists the tracks with a vertex near this point.";
    VIOL = "GB_VIOL", Log, Set, "off",
        "CLI `route`: histograms of how much clearance the violations miss, and a sample of the severe ones.";

    // switches for behaviour that is on by default
    AUTO_NEGOTIATE = "GB_AUTO_NEGOTIATE", Switch, NotZero, "on",
        "A plain search that leaves at most 15 % of the connections open starts a negotiated search on its own.";
    TAPER = "GB_TAPER", Switch, NotZero, "on",
        "The last step tapers a track at a spot that misses its clearance by a little.";
    EXITS = "GB_EXITS", Switch, NotZero, "on",
        "A track leaves a pad in a tight row by a fixed straight piece on the middle line of the pad (`exit.rs`).";
    EXIT_INWARD = "GB_EXIT_INWARD", Experiment, NotZero, "on",
        "Pads in a tight row get an exit under the part too, where there is room (off: outwards only).";
    EXIT_RAIL = "GB_EXIT_RAIL", Experiment, Num, "0.15",
        "How far beyond its exit point a track stays on the middle line of its pad, in mm (0: it may turn at the exit point).";
    STITCH = "GB_STITCH", Switch, NotZero, "on",
        "Layer changes of current paths get the vias that carry their current (`relax::stitch_vias`).";
    PIVOT_ARCS = "GB_PIVOT_ARCS", Switch, NotZero, "on",
        "The finished copper gets its last form from its pivots (`relax::pivot_pass`): one arc around each pad corner, via or bundle a track bends around, with the radius of what lies between, and tangent lines. A track keeps the corners the shortcuts gave it where such an arc or line comes too close, and where the own check finds something new.";
    SPREAD = "GB_SPREAD", Switch, NotZero, "on",
        "Where the own check finds tracks too near to something and the passage has room for them, the tracks through it are laid again as one group (`spread::spread`): from one side outwards with the clearance and 2 um, lines and arcs, taken only if the check then finds nothing new.";
    LOCAL_RULES = "GB_LOCAL_RULES", Switch, NotZero, "on",
        "Clearance and via rules of a courtyard hold for the search and the geometry steps, not only for the check.";
    VIA_WALLS = "GB_VIA_WALLS", Switch, Set, "off",
        "Experiment. In the relaxation a via never comes to rest inside the clearance of a fixed thing (a pad, a hole, kept copper, a keepout): the pushes of the tracks on its other side add up over their pieces and would hold it a few micrometres inside. Where two fixed things leave it no room, it rests between them as before.";
    ZIP = "GB_ZIP", Switch, NotZero, "on",
        "Pairs the search pulled together close up to their gap at the end (`pairs::zip`).";
    GOAL_CHECK = "GB_GOAL_CHECK", Switch, NotZero, "on",
        "A search asks early whether its goal is shut in. The results are the same without, only slower.";
    CUTS = "GB_CUTS", Switch, NotZero, "on",
        "The search counts the tracks across the second diagonal of two triangles as it counts them on an edge, where both ends of that cut are fixed copper: two tracks do not go through a gap between two pads that has room for one.";
    BANDIT = "GB_BANDIT", Switch, NotZero, "on",
        "Open end, combination A: the via price of a move is drawn by what has won on this board (Thompson sampling).";
    AIM_COST = "GB_AIM_COST", Switch, Num, "0.25",
        "Open end, combination A: this share of the moves aims at an expensive routed connection; `0` turns it off.";
    PRUNE = "GB_PRUNE", Switch, NotZero, "on",
        "Open end, combination A: a mutant that cannot beat its parent is dropped before its relaxation.";
    REF_COST = "GB_REF_COST", Switch, Num, "0.5",
        "Price per mm of a signal track over no copper of the plane next to its layer, and per 2 mm for a split of that plane (`0` turns it off).";
    OWN_VIA = "GB_OWN_VIA", Switch, Num, "inf",
        "A plane fan-out ends on a via of its own, not on the via or the fan-out track of another pin of its net (`inf`); a number lets it share a via at that factor of the via cost, `0` as before.";
    PLANE_HOLD = "GB_PLANE_HOLD", Switch, NotZero, "on",
        "Open end: a new via that reaches the plane of its net stays in it when it is moved.";
    NO_RELAX = "GB_NO_RELAX", Switch, Set, "off",
        "The search returns its best topology without the geometry stage (for `examples/relax_bench.rs`).";
    NO_AREA_REPAIR = "GB_NO_AREA_REPAIR", Switch, Set, "off",
        "`areas fill`: what the last check finds open of the nets left to their fill is not laid again on the finished copper.";
    NO_AREA_FALLBACK = "GB_NO_AREA_FALLBACK", Switch, Set, "off",
        "`areas fill`: a board whose route leaves a connection open is not routed a second time with every net as tracks.";
    NO_VIA_ROOM = "GB_NO_VIA_ROOM", Switch, Set, "off",
        "A layer change on a current path does not keep the room of all its vias from the moment the search sets it: the vias after the first are set after the relaxation where room is left, as before.";
    NO_POLISH = "GB_NO_POLISH", Switch, Set, "off",
        "Skips the polish relaxation of a winner that has clearance spots left.";
    NO_DISC = "GB_NO_DISC", Switch, Set, "off",
        "The first line of a track comes from the funnel through its portals, with a share of the slack, instead of the band pulled taut against the discs around the vertices of its triangles.";
    NO_ARCS = "GB_NO_ARCS", Switch, Set, "off",
        "Tracks are realised as polylines, without arcs around the corners.";
    BAND = "GB_BAND", Experiment, Set, "off",
        "The band of a track takes the radius of the stack where the track lies next to the vertex it bends around, and where a wrap has no tangent, leaves its portal or its triangles, that wrap alone becomes a corner; today such a track loses all its arcs.";
    NO_TUNE_ROOM = "GB_NO_TUNE_ROOM", Switch, Set, "off",
        "CLI `route`: length tuning does not make room for its meanders first.";

    // seeds, limits and knobs of experiments
    EVO_SEED = "GB_EVO_SEED", Experiment, Value, "0x5eed",
        "Seed of the search when the caller gives none (`route --seed`). Search changes are judged over several seeds with it.";
    GPU = "GB_GPU", Experiment, Set, "off",
        "Relaxation rounds on the GPU; needs a binary built with the `gpu` feature.";
    OPEN_GENERATIONS = "GB_OPEN_GENERATIONS", Experiment, Value, "no limit",
        "Benchmarks: the open end stops by itself after this many generations.";
    OPEN_POP = "GB_OPEN_POP", Experiment, Value, "the size of the portfolio",
        "Open end: mutants per generation.";
    LOCAL_IT = "GB_LOCAL_IT", Experiment, Num, "160",
        "Open end: relaxation rounds of a mutant.";
    TIGHTEN = "GB_TIGHTEN", Experiment, Num, "24",
        "Open end: every this many generations the whole board is cleaned and relaxed, also what no move touched.";
    BRANCH_AFTER = "GB_BRANCH_AFTER", Experiment, Num, "24",
        "Open end: generations without a gain before a side branch starts.";
    BRANCH_LIFE = "GB_BRANCH_LIFE", Experiment, Num, "32",
        "Open end: generations a side branch gets.";
    BOLD_AIM = "GB_BOLD_AIM", Experiment, Num, "0.8",
        "Open end: share of the bold moves that aim at an open connection while there is one.";
    VIA_PRICE = "GB_VIA_PRICE", Experiment, Set, "off",
        "Open end idea: the via price of a move reaches up to what a via is worth in the cost of the result.";
    MERGE = "GB_MERGE", Experiment, Set, "off",
        "Open end idea: all mutants of a generation that win in places apart from each other count.";
    SPOT_FADE = "GB_SPOT_FADE", Experiment, Set, "off",
        "Open end idea: a clearance spot that many moves failed to clear gets fewer moves.";
    WINDOW = "GB_WINDOW", Experiment, Num, "0",
        "Open end idea: a mutant relaxes only the copper within this many mm of its new copper (0: the whole board).";
    AIR_IT = "GB_AIR_IT", Experiment, Num, "120",
        "Relaxation rounds of the steps that give copper air or make room (`--air`, room for tuning).";
    ROOM_ROUNDS = "GB_ROOM_ROUNDS", Experiment, Num, "6",
        "Rounds of making room for meanders before length tuning.";
    GEO_SCREEN = "GB_GEO_SCREEN", Experiment, Value, "off",
        "`k`: a geometry generation relaxes all candidates briefly and only the best k fully.";
    FINALISTS = "GB_FINALISTS", Experiment, Num, "24",
        "How many candidates of the search go on to the geometry stage.";
    FULL = "GB_FULL", Experiment, Num, "6",
        "How many finalists get the full relaxation after the short one.";
    RIVALS = "GB_RIVALS", Experiment, Num, "2",
        "How many runners-up of the geometry stage are finished next to the winner; the best finished result is the route (0: the winner alone).";
    DIRS_ALL = "GB_DIRS_ALL", Experiment, Set, "off",
        "Every run of the portfolio uses the preferred layer directions, not every third.";
    BALLS = "GB_BALLS", Experiment, Num, "0",
        "The connections of the balls of a ball field go before the other signal connections, ring by ring: 1 the innermost ring first, 2 the outermost first (0: off).";
    PAIR_VIA = "GB_PAIR_VIA", Experiment, Num, "0",
        "With `--pairs pull`: a via of a pair net costs this many vias more, and as much again 2 mm or more from where its partner changes layers (0: off).";
    PLACE_ROUNDS = "GB_PLACE_ROUNDS", Experiment, Num, "6",
        "Rounds in which the spots that ask for room push the movable parts (`--move-parts`).";
    PLACE_SEARCHES = "GB_PLACE_SEARCHES", Experiment, Num, "2",
        "How many of those rounds may route the board anew on the shifted parts.";
    FLOE_IT = "GB_FLOE_IT", Experiment, Num, "400",
        "Relaxation rounds after each step of the parts in a placement round (`--move-parts`).";
    FLOE_BAND_IT = "GB_FLOE_BAND_IT", Experiment, Num, "120",
        "Relaxation rounds after each step of the parts while they drift in the search (`--move-parts` with drift).";
    FLOE_ROUNDS = "GB_FLOE_ROUNDS", Experiment, Num, "6",
        "Rounds in which the tracks push and pull the movable parts before the copper is finished (`--move-parts` with drift).";
    FLOE_GAIN = "GB_FLOE_GAIN", Experiment, Num, "0.01",
        "A round of the drift is worth another one when it made the copper shorter by this share (less with a reach of more than 2 mm, in proportion).";
    FLOE_LOG = "GB_FLOE_LOG", Log, Set, "off",
        "Print why each part stopped short in a round of `--move-parts`.";
    FLOE_BAND = "GB_FLOE_BAND", Experiment, Num, "0.25",
        "mm a part drifts per round for the force of one track wrapped around it or pulling at it (`--move-parts` with drift).";
    PLACE_AFTER_STOP = "GB_PLACE_AFTER_STOP", Experiment, Set, "off",
        "An open end that was stopped still gets the placement rounds.";
    NEG_ONLY = "GB_NEG_ONLY", Experiment, Set, "off",
        "With `--negotiate`: only the negotiated search, without the plain one to compare with.";
    NEG_GROWTH = "GB_NEG_GROWTH", Experiment, Num, "1.5",
        "Negotiated routing: factor by which the prices of overflow and crossing grow per round.";
    NEG_HISTORY = "GB_NEG_HISTORY", Experiment, Num, "1.0",
        "Negotiated routing: how much a conflict that stays adds to the lasting price of its edge.";
    NEG_OVERFLOW = "GB_NEG_OVERFLOW", Experiment, Num, "2.0",
        "Negotiated routing: starting price per mm of overflow of an edge.";
    NEG_CROSSING = "GB_NEG_CROSSING", Experiment, Num, "1.5",
        "Negotiated routing: starting price per crossed track of another net.";
    NEG_TIGHT = "GB_NEG_TIGHT", Experiment, Num, "3.0",
        "Negotiated routing: price of a crossing that leaves an edge no room at all.";
    NEG_RESERVE = "GB_NEG_RESERVE", Experiment, Num, "0.05",
        "Negotiated routing: room in mm per gap on an edge from which on a crossing is free.";
    NEG_VIA = "GB_NEG_VIA", Experiment, Num, "0",
        "Negotiated routing: a new via costs at least this many crossings at the price of the round (0: the plain via price).";
    NEG_VIA_CAP = "GB_NEG_VIA_CAP", Experiment, Num, "3",
        "Negotiated routing: the most that GB_NEG_VIA raises the price of a via, as a multiple of the plain via price.";
    BACK_COST = "GB_BACK_COST", Experiment, Num, "0",
        "Extra cost per mm of track on the back layer of a board with more than one routing layer (0: off).";
    MAXEXP = "GB_MAXEXP", Experiment, Num, "400000",
        "Most expansions of one search for a connection.";
    RIPUP = "GB_RIPUP", Experiment, Num, "3",
        "Rip-up passes of a router run.";
    RIPUP_CUT = "GB_RIPUP_CUT", Experiment, Set, "off",
        "The rip-up of a router run takes out what the open connection runs into on its way through everything, and takes the state back where that costs a connection.";
    ESCAPE = "GB_ESCAPE", Experiment, Num, "0",
        "Extra cost in mm for passing right next to a pad of another net that still waits for its route.";
    DIRS_INNER = "GB_DIRS_INNER", Experiment, Set, "off",
        "The layer directions hold on the inner routing layers only (the first inner one horizontal, then in turn); the outer layers have none.";
    OUTER_COST = "GB_OUTER_COST", Experiment, Num, "0",
        "Extra price per mm of track on the two outer layers of a board with inner routing layers, so that they are for break-outs and short ways (0: off).";
    FIELD_VIA = "GB_FIELD_VIA", Experiment, Num, "0",
        "A via inside a ball field costs this many vias more for a net with no deep ball there: the rings that can leave on their layer (the outer one, and the second where a track passes between two balls) keep the ways out of the field open (0: off).";
    FIELD_PLAN = "GB_FIELD_PLAN", Experiment, Set, "off",
        "With `GB_FIELD_VIA`: one plan per ball field where no track passes between two vias next to each other. Every deep ball gets a dog-bone place for its via so that as few vias as can be stand next to each other, and pays the price anywhere else in the field.";
    FIELD_HOLD = "GB_FIELD_HOLD", Experiment, Num, "0",
        "With `GB_FIELD_PLAN` and `GB_DOG_VERTS`: the planned place of a net with at most this many pins counts as the via it is kept for on every layer before that via stands, so no track of another net runs across it (0: off).";
    DOG_HOLD = "GB_DOG_HOLD", Experiment, Set, "off",
        "Relaxation: a via that stands on a dog-bone place of a ball field stays there.";
    FLIP_VIAS = "GB_FLIP_VIAS", Experiment, Set, "off",
        "The second diagonal of two triangles counts as a cut at a via in a ball field too, against another such via or fixed copper: the room between two vias next to each other, which no edge of the mesh spans.";
    DOG_VERTS = "GB_DOG_VERTS", Experiment, Set, "off",
        "The dog-bone places of a ball field are vertices of every mesh from the start, so that the room between two vias next to each other is an edge of the mesh.";
    SEARCH_MARGIN = "GB_SEARCH_MARGIN", Experiment, Num, "0.01",
        "Search: room a track or via asks for beyond its clearance, in mm.";
    AREA_ESCAPE = "GB_AREA_ESCAPE", Experiment, Num, "2",
        "`areas fill`: extra cost in mm for passing right next to a pad of a net left to the fill of its area, while the other nets are laid.";
    AREA_SLACK = "GB_AREA_SLACK", Experiment, Num, "0.035",
        "`areas fill`: added to every clearance of the fill when the model runs inside the search, in mm; more of it and the search counts on wider strips of fill only.";
    SHARE_KIND = "GB_SHARE_KIND", Experiment, Value, "all kinds",
        "`--patterns shares`: only the shares of this kind (`neighbours` or `decap`).";
    SKEW_WEIGHT = "GB_SKEW_WEIGHT", Experiment, Num, "0.5",
        "Weight of a mm of skew need in the cost of a candidate.";
    REFINE = "GB_REFINE", Experiment, Num, "0.6",
        "Triangulation: long obstacle sides get a vertex every this many mm.";
    FEET = "GB_FEET", Experiment, Num, "0",
        "Triangulation: a corner within this many mm of a side of other copper puts a vertex at its foot on that side (0: none).";
    ROUND_EXACT = "GB_ROUND_EXACT", Experiment, Set, "off",
        "Search: room next to round copper is measured from the circle, not from the corners of the polygon around it.";
    RELAX_IT = "GB_RELAX_IT", Experiment, Num, "400",
        "Rounds of a full relaxation.";
    RELAX_SETTLE = "GB_RELAX_SETTLE", Experiment, Num, "0",
        "Relaxation: up to this many further rounds that only resolve clearances, until nothing moves.";
    SPACING = "GB_SPACING", Experiment, Num, "0.05",
        "Relaxation: distance of the points on a track in mm.";
    COARSE = "GB_COARSE", Experiment, Value, "twice the spacing, at least 0.1",
        "Relaxation: distance of the points in mm while the bands still move a lot.";
    SHIFT = "GB_SHIFT", Experiment, Value, "unset",
        "CLI `route`, debugging: `R8:0.3,0;C4:0,-0.2` routes the board with these parts shifted by mm.";
    CC_GAP = "GB_CC_GAP", Experiment, Value, "the gap of `place`",
        "CLI `route --clear-corridors`: gap between the parts placed again, in mm.";
    CC_HALO = "GB_CC_HALO", Experiment, Value, "the halo of `place`",
        "CLI `route --clear-corridors`: halo around the parts placed again, in mm.";
    CC_ESCAPE = "GB_CC_ESCAPE", Experiment, Value, "off",
        "CLI `route --clear-corridors`: a number above 0 turns the escape halo on.";
    CC_SEMANTIC = "GB_CC_SEMANTIC", Experiment, Value, "off",
        "CLI `route --clear-corridors`: a number above 0 turns the semantic placement on.";
    CC_LEASH = "GB_CC_LEASH", Experiment, Value, "1.5",
        "CLI `route --clear-corridors`: how far ICs and connectors in a band may move, in mm.";
}

/// `docs/ENVIRONMENT.md`, printed from the tables of this module
/// (`cargo run -p gummiband-core --example environment > docs/ENVIRONMENT.md`).
pub fn markdown() -> String {
    use std::fmt::Write as _;
    let mut s = String::from(INTRO);
    let rows = |s: &mut String, kind: Kind| {
        s.push_str("| Variable | Value | Without it | What it does |\n| --- | --- | --- | --- |\n");
        for k in TABLE.iter().filter(|k| k.kind == kind) {
            let _ = writeln!(s, "| `{}` | {} | {} | {} |", k.name, k.read.words(), k.default, k.doc);
        }
    };
    s.push_str("\n## Logs\n\nOutput for the developer; the routed board stays the same.\n\n");
    rows(&mut s, Kind::Log);
    s.push_str(
        "\n### Topics of `GB_LOG`\n\n\
         `GB_LOG=open,timing` turns on the topics it names, separated by commas; `all` is every \
         topic. The output goes to stderr. A name that is no topic gets a warning. The variables \
         of the last column did the same before 2026-11-10 and are gone.\n\n\
         | Topic | Output | Replaces |\n| --- | --- | --- |\n",
    );
    for t in TOPICS {
        let was = if t.was.is_empty() {
            String::new()
        } else {
            format!("`GB_{}`", t.was)
        };
        let _ = writeln!(s, "| `{}` | {} | {was} |", t.name, t.doc);
    }
    s.push_str(
        "\n## Switches\n\n\
         Each turns off a behaviour that is on by default (or, for the `GB_NO_*` names, a step of \
         the run), to compare a run with and without it. DECISIONS.md promises the switches of the \
         open end and of the freedoms a board leaves.\n\n",
    );
    rows(&mut s, Kind::Switch);
    s.push_str(
        "\n## Experiments and measurements\n\n\
         Seeds and limits for benchmarks, constants under test, and ideas that are off by default; \
         `docs/MILESTONES.md` has the measurements. A number that does not parse counts as unset.\n\n",
    );
    rows(&mut s, Kind::Experiment);
    s.push_str(OTHERS);
    s
}

const INTRO: &str = "\
# Environment variables

<!-- Printed from the table in crates/gummiband-core/src/knobs.rs, do not edit by hand:
     cargo run -p gummiband-core --example environment > docs/ENVIRONMENT.md
     A test of gummiband-core fails when the two differ. -->

The router reads the `GB_*` variables below. They are for development and measurements, not a
stable interface: they are not part of the options of the CLI, the MCP server or the plugin, and
any of them may change or go with any commit. For normal work use the options
([command line](guide/cli.md), [MCP server](MCP.md)).

- They act in every program that routes: the `gummiband` CLI, the MCP server and, through the
  CLI it starts, the KiCad plugin. A variable set in the environment of an MCP client or of KiCad
  reaches the router unseen, so keep them out of such environments.
- With none of them set the router gives the same files byte for byte (`bench/hashes.sh`).
- A variable is read once per process, when it is first needed.
- Each keeps the way its value is read: *set to anything* means that also `0` or an empty value
  turns it on; *`0` turns it off* means that every other value, and no value, leaves it on.
- The table lives in `gummiband_core::knobs`, with the accessors the code uses; no other code
  reads a `GB_` variable.
";

const OTHERS: &str = "
## Other variables

Not the router's own, and read where they are needed:

| Variable | Read by | What for |
| --- | --- | --- |
| `RAYON_NUM_THREADS` | CLI, MCP server | Number of threads (CLI: the default of `--threads`; MCP server: 4 without it). The result does not depend on it. |
| `GUMMIBAND_KICAD_CLI`, `GUMMIBAND_RSVG_CONVERT` | MCP server | Paths of `kicad-cli` and `rsvg-convert`, before `PATH` and the usual install places. |
| `GUMMIBAND_WATCH` | MCP server | A port or an address: serve the viewer of the routes of the session there from the start (the tool `watch` does the same on request), see [MCP.md](MCP.md#watch). |
| `KICAD10_FOOTPRINT_DIR` ... `KICAD7_FOOTPRINT_DIR`, `KICAD_FOOTPRINT_DIR` | kicad crate | Footprint libraries, when a board is created from a netlist. |
| any `${NAME}` in an `fp-lib-table` | kicad crate | KiCad's path variables in library tables. |
| `HOME`, `APPDATA` | kicad crate | KiCad's global library table and a Flatpak install. |
";

#[cfg(test)]
mod tests {
    use super::*;

    /// The Rust sources of the workspace: (path, text).
    fn sources() -> Vec<(std::path::PathBuf, String)> {
        fn walk(dir: &std::path::Path, out: &mut Vec<(std::path::PathBuf, String)>) {
            for e in std::fs::read_dir(dir).unwrap().flatten() {
                let p = e.path();
                if p.is_dir() {
                    if p.file_name().is_none_or(|n| n != "target") {
                        walk(&p, out);
                    }
                } else if p.extension().is_some_and(|x| x == "rs") {
                    let text = std::fs::read_to_string(&p).unwrap();
                    out.push((p, text));
                }
            }
        }
        let crates = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).parent().unwrap();
        let mut out = Vec::new();
        walk(crates, &mut out);
        assert!(out.len() > 20);
        out
    }

    #[test]
    fn the_documentation_is_the_table() {
        let doc = include_str!("../../../docs/ENVIRONMENT.md");
        assert!(
            doc == markdown(),
            "docs/ENVIRONMENT.md is not what the table prints, write it again:\n\
             cargo run -p gummiband-core --example environment > docs/ENVIRONMENT.md"
        );
        for k in TABLE {
            assert!(doc.contains(&format!("| `{}` |", k.name)), "{}", k.name);
        }
    }

    #[test]
    fn every_variable_in_the_code_is_in_the_table() {
        for (path, text) in sources() {
            if path.ends_with("gummiband-core/src/knobs.rs") {
                continue;
            }
            for (i, _) in text.match_indices("\"GB_") {
                let name: String = text[i + 1..]
                    .chars()
                    .take_while(|c| c.is_ascii_uppercase() || c.is_ascii_digit() || *c == '_')
                    .collect();
                // a name the library table test of the kicad crate makes up
                if name == "GB_SURELY_UNSET_VAR" || !text[i + 1 + name.len()..].starts_with('"') {
                    continue;
                }
                assert!(
                    TABLE.iter().any(|k| k.name == name),
                    "{}: {name} is not in the table of knobs.rs",
                    path.display()
                );
            }
        }
    }

    #[test]
    fn only_this_module_reads_the_environment() {
        let needle = ["env::", "var"].concat();
        for (path, text) in sources() {
            let p = path.to_string_lossy().replace('\\', "/");
            let ours = ["gummiband-core/", "gummiband-kicad/", "gummiband-place/"]
                .iter()
                .any(|c| p.contains(c));
            // the binary of the place crate may read what a program reads
            if !ours || p.ends_with("gummiband-core/src/knobs.rs") || p.ends_with("gummiband-place/src/main.rs") {
                continue;
            }
            assert!(!text.contains(&needle), "{p} reads the environment, use crate::knobs");
        }
    }

    #[test]
    fn flags_keep_their_rules() {
        let on = |read, raw: Option<&str>| flag(read, raw);
        // (rule, unset, "", "0", "1", "x")
        for (read, want) in [
            (Read::Set, [false, true, true, true, true]),
            (Read::NotZero, [true, true, false, true, true]),
        ] {
            let got = [None, Some(""), Some("0"), Some("1"), Some("x")].map(|raw| on(read, raw));
            assert_eq!(got, want, "{read:?}");
        }
    }

    #[test]
    fn log_topics() {
        let bit = |l: Log| 1u32 << l as u32;
        assert_eq!(topics_of(""), (0, vec![]));
        assert_eq!(topics_of("open"), (bit(Log::Open), vec![]));
        assert_eq!(
            topics_of(" pair, timing ,"),
            (bit(Log::Pair) | bit(Log::Timing), vec![])
        );
        assert_eq!(
            topics_of("validate-each,1,Open"),
            (bit(Log::ValidateEach), vec!["1", "Open"])
        );
        let all = topics_of("all").0;
        assert_eq!(all.count_ones() as usize, TOPICS.len());
        // every topic has its own bit and a name of its own
        for (i, t) in TOPICS.iter().enumerate() {
            assert_eq!(t.log as usize, i, "{}", t.name);
            assert_eq!(topics_of(t.name), (bit(t.log), vec![]));
        }
    }

    #[test]
    fn the_table_is_sound() {
        let mut names: Vec<&str> = TABLE.iter().map(|k| k.name).collect();
        names.sort_unstable();
        let n = names.len();
        names.dedup();
        assert_eq!(names.len(), n, "a variable is in the table twice");
        for k in TABLE {
            assert!(k.name.starts_with("GB_"), "{}", k.name);
            assert!(!k.doc.is_empty() && !k.doc.contains('|'), "{}", k.name);
            if k.read == Read::Num {
                assert!(k.default.parse::<f64>().is_ok(), "{}: default {}", k.name, k.default);
            }
        }
    }
}
