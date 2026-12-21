"""Locate and run the ``gummiband`` command line router."""

from __future__ import annotations

import json
import os
import re
import shutil
import subprocess
import random
import tempfile
import threading
from dataclasses import MISSING, dataclass, fields, replace
from pathlib import Path
from typing import Callable, List, Mapping, Optional, Sequence, Tuple

from . import table

PLUGIN_DIR = Path(__file__).resolve().parent.parent
SETTINGS_FILE = PLUGIN_DIR / "settings.json"
ENV_VAR = "GUMMIBAND_BIN"
SEED_MAX = 2_000_000_000

# KiCad started from the macOS Finder gets a minimal PATH; look in the usual places too.
EXTRA_DIRS = ("~/.cargo/bin", "/opt/homebrew/bin", "/usr/local/bin")


class RunnerError(RuntimeError):
    pass


# The scopes that keep all copper of the board and add to it.
KEEP_ALL = ("finish", "reroute")
# What the dialog shows as preset when the values are none of the router's presets.
CUSTOM = "custom"


@dataclass
class RouteOptions:
    # what of the copper on the board stays, the router's --scope: "fresh", "keep_locked",
    # "finish" or "reroute"
    scope: str = "keep_locked"
    # with the scopes "finish" and "reroute": the nets to lay (finish without nets lays
    # everything that is open)
    nets: Optional[List[str]] = None
    runs: int = 4  # fixed, so that results do not depend on the machine
    via_cost: float = 3.0
    # rounds of the local search after the drafts (0 = fastest)
    geometry_generations: int = 3
    # folder for one image per generation and an animated evolution.gif (None = no images)
    frames_dir: Optional[str] = None
    # whether the dialog asks for the animation; frames_dir is what the router gets
    animate: bool = False
    # let the route shift parts (the router's default); the plugin takes the
    # moves over
    move_parts: bool = True
    # with move_parts: the tracks also push and pull the parts where nothing is wrong
    drift: bool = False
    fixed: Optional[List[str]] = None  # references that never move
    # try this many placements from the netlist, each routed; the best one is kept
    placements: int = 0
    # the router's JSON report; the plugin reads the placement from it
    report: Optional[str] = None
    # open KiCad's Edit Teardrops after the run: the API cannot set them on vias and pads
    teardrops: bool = False
    # the defaults of the advanced options are those of the command line
    generations: int = 0
    via_pitch: float = 0.5
    layer_dirs: float = 0.5
    via_pass: float = 4.0
    negotiate: int = 0
    threads: int = 0  # 0 = all cores
    plane_layers: Optional[List[str]] = None
    # nets with a zone on a routed layer are left to its fill (--areas fill)
    areas_fill: bool = False
    # with areas_fill: nets that get a pour on the outer layers after the route (--pour)
    pour: Optional[List[str]] = None
    net_widths: Optional[str] = None  # JSON file
    net_priorities: Optional[str] = None  # JSON file
    # how the two nets of a differential pair are laid, the router's --pairs: "off", "pull"
    # or "band"
    pairs: str = "off"
    # weight of the pull, 0 = the router's: 1 with "pull", none with "band", where a weight
    # pulls the pairs that get no wide track
    pair_pull: float = 0.0
    pair_skew: float = 0.1
    pair_zdiff: float = 0.0  # 0 = keep the track widths of the net class
    # keep improving after the normal search until the user accepts the result
    until_stop: bool = True
    # what a via is worth in mm of track while improving, the router's --open-via-cost
    open_via_cost: float = 20.0
    prefer_width: float = 0.0  # tracks of the default class grow up to this where there is room
    gpu: bool = False  # sets GB_GPU for the router, needs a binary built with the gpu feature
    # turn the result into conventional 45 degree routing as a last step
    angles_45: bool = False
    # seed of the search, 0 = the router's fixed seed
    seed: int = 0
    # first seed of the placements to try; moves on after every run
    placement_seed: int = 1
    # routing order hints (--patterns), all off: none wins on every board
    hint_groups: bool = False
    group_order: str = "long"  # "long" or "short"
    hint_pairs: bool = False
    hint_decaps: bool = False
    hint_rows: bool = False
    hint_shares: bool = False
    # place the parts in the way of a bus again before routing
    clear_corridors: bool = False
    # with pairs "band": every pair recognised by name, vias side by side as a capsule, single
    # tracks into the pads
    pair_all: bool = False
    via_pairs: bool = False
    breakouts: bool = False
    # reserve over the clearances with the open end, the router's default there
    air: float = 0.03


@dataclass
class PlaceOptions:
    # which parts move: "unlocked", "all", "outside" or "selected"
    scope: str = "unlocked"
    # the references of the scope "selected"
    only: Optional[List[str]] = None
    # references that stay in any case
    fixed: Optional[List[str]] = None
    starts: int = 1  # the crossings hardly predict the routed result: change the seed instead
    gap: float = 0.3
    halo: float = 0.3
    semantic: bool = False  # sheets, IC clusters, converters and current paths
    corridors: bool = False  # free bands for the buses between two parts
    escape_halo: bool = False  # room per side from the pins instead of the halo
    leash: float = 0.0  # parts with 4 or more pads stay this close to where they sit, 0 = free
    two_sided: bool = False  # each side its own room, small SMD parts may change sides
    back_cost: float = 6.0  # with two_sided: what a part on the back costs, in mm of wire
    back_max_pads: int = 8  # with two_sided: parts with more pads keep their side
    # the defaults of the advanced options are those of the command line
    seed: int = 1
    iters: int = 3_000_000
    margin: float = 0.5
    free: Optional[List[str]] = None  # references released although they count as mechanical
    threads: int = 0  # 0 = all cores
    plane_layers: Optional[List[str]] = None


# Options the dialogs remember in settings.json. What only makes sense on one board (references,
# layer names, net files) starts empty every time.
ROUTE_SAVED = ("scope", "runs", "via_cost", "geometry_generations", "animate", "move_parts", "drift", "placements",
               "teardrops", "generations", "via_pitch", "layer_dirs", "via_pass", "negotiate", "threads", "pairs", "pair_pull",
               "pair_skew", "pair_zdiff", "until_stop", "open_via_cost", "prefer_width", "gpu",
               "angles_45", "seed", "placement_seed", "hint_groups", "group_order", "hint_pairs",
               "hint_decaps", "hint_rows", "hint_shares", "clear_corridors", "pair_all",
               "via_pairs", "breakouts", "air", "areas_fill")
PLACE_SAVED = ("starts", "gap", "halo", "seed", "iters", "margin", "threads", "semantic",
               "corridors", "escape_halo", "leash", "two_sided", "back_cost", "back_max_pads")

# Options of the command line that are left out at their default value.
ROUTE_FLAGS = (("generations", "--generations"), ("via_pitch", "--via-pitch"),
               ("layer_dirs", "--layer-dirs"), ("via_pass", "--via-pass"),
               ("negotiate", "--negotiate"), ("prefer_width", "--prefer-width"))
PAIR_FLAGS = (("pair_skew", "--pair-skew"), ("pair_zdiff", "--pair-zdiff"))
PAIR_SWITCHES = (("pair_all", "--pair-all"), ("via_pairs", "--via-pairs"),
                 ("breakouts", "--breakouts"))
PLACE_FLAGS = (("seed", "--seed"), ("iters", "--iters"), ("margin", "--margin"),
               ("leash", "--leash"), ("back_cost", "--back-cost"), ("back_max_pads", "--back-max-pads"))
PLACE_SIDE_FLAGS = ("back_cost", "back_max_pads")  # only with two_sided
PLACE_SWITCHES = (("semantic", "--semantic"), ("corridors", "--corridors"),
                  ("escape_halo", "--escape-halo"), ("two_sided", "--two-sided"))
GROUP_ORDERS = ("long", "short")


def load_settings(path: Path = SETTINGS_FILE) -> dict:
    try:
        with open(path, encoding="utf-8") as f:
            data = json.load(f)
    except FileNotFoundError:
        return {}
    except (OSError, ValueError) as e:
        raise RunnerError(f"cannot read {path}: {e}") from e
    if not isinstance(data, dict):
        raise RunnerError(f"{path}: expected a JSON object")
    return data


def _default(cls, name: str):
    return next(f.default for f in fields(cls) if f.name == name and f.default is not MISSING)


# What the presets set before the local search (2026-12-21), as runs, generations and geometry
# generations.
OLD_PRESETS = {(14, 3, 3): "standard", (14, 3, 0): "quick", (4, 1, 0): "draft"}


def renamed(stored: dict) -> dict:
    """Route settings of an earlier version in the names of today, as the router maps its old
    switches: "keep_locked" was a switch and is a scope, "pairs" was the switch for the wide
    track and the pull was on whenever its weight was above 0. The numbers a preset had then are
    those it has now: they were remembered, not chosen."""
    out = dict(stored)
    if "scope" not in out and isinstance(out.get("keep_locked"), bool):
        out["scope"] = "keep_locked" if out["keep_locked"] else "fresh"
    if isinstance(out.get("pairs"), bool):
        pull = out.get("pair_pull")
        pulls = type(pull) in (int, float) and pull > 0
        out["pairs"] = "band" if out["pairs"] else "pull" if pulls else "off"
    effort = ("runs", "generations", "geometry_generations")
    preset = OLD_PRESETS.get(tuple(out.get(name) for name in effort))
    if preset:
        out.update({name: int(table.PRESETS[preset][name]) for name in effort})
    return out


# The words a remembered choice may have. A scope that needs the nets of one board (finish,
# reroute) is not remembered: the next dialog starts with the plugin's default.
SAVED_WORDS = {"scope": ("fresh", "keep_locked"), "pairs": table.words("pairs"),
               "group_order": ("long", "short")}


def load_options(cls, section: str, saved: tuple, path: Path = SETTINGS_FILE) -> dict:
    """The values of ``saved`` that the dialog of ``cls`` stored under ``section``, as keyword
    arguments. Unknown keys, values of another type, words a choice does not have and an
    unreadable file are ignored: a bad setting must not keep the dialog from opening."""
    try:
        stored = load_settings(path).get(section)
    except RunnerError:
        return {}
    if not isinstance(stored, dict):
        return {}
    if cls is RouteOptions:
        stored = renamed(stored)
    out = {}
    for name in saved:
        value = stored.get(name)
        kind = type(_default(cls, name))
        if kind is float and type(value) is int:
            value = float(value)
        if type(value) is not kind:
            continue
        if cls is RouteOptions and name in SAVED_WORDS and value not in SAVED_WORDS[name]:
            continue
        out[name] = value
    return out


def save_options(section: str, opts, saved: tuple, path: Path = SETTINGS_FILE) -> bool:
    """Store the values of ``saved`` under ``section`` of the settings file and leave the rest
    of it alone. A file that cannot be read or written stays as it is: losing the remembered
    values is no reason to stop a run."""
    try:
        data = load_settings(path)
    except RunnerError:
        return False
    data[section] = {name: getattr(opts, name) for name in saved}
    try:
        with tempfile.NamedTemporaryFile("w", encoding="utf-8", dir=path.parent, suffix=".tmp",
                                         delete=False) as f:
            json.dump(data, f, indent=4)
            f.write("\n")
        os.replace(f.name, path)
    except OSError:
        return False
    return True


def _executable(p: str) -> Optional[str]:
    p = os.path.expanduser(p)
    if os.path.isfile(p) and os.access(p, os.X_OK):
        return p
    return None


def find_binary(env: Mapping[str, str] = os.environ, settings_path: Path = SETTINGS_FILE,
                extra_dirs=EXTRA_DIRS) -> str:
    """$GUMMIBAND_BIN, then "gummiband_bin" in settings.json, then PATH (and a few usual
    install directories)."""
    tried = []
    v = env.get(ENV_VAR)
    if v:
        found = _executable(v)
        if found:
            return found
        tried.append(f"${ENV_VAR}={v} (not an executable file)")
    s = load_settings(settings_path).get("gummiband_bin")
    if s:
        found = _executable(str(s))
        if found:
            return found
        tried.append(f"{settings_path}: gummiband_bin={s} (not an executable file)")
    found = shutil.which("gummiband", path=env.get("PATH", os.defpath))
    if found:
        return found
    for d in extra_dirs:
        found = _executable(os.path.join(os.path.expanduser(d), "gummiband"))
        if found:
            return found
    tried.append("PATH and " + ", ".join(extra_dirs))
    raise RunnerError(
        "gummiband binary not found. Set GUMMIBAND_BIN, or put "
        f'{{"gummiband_bin": "/path/to/gummiband"}} into {settings_path}.\nTried: '
        + "; ".join(tried))


def _changed(opts, flags: tuple) -> List[str]:
    """The flags whose option differs from its default."""
    cmd: List[str] = []
    for name, flag in flags:
        value = getattr(opts, name)
        if value != _default(type(opts), name):
            cmd += [flag, repr(value) if isinstance(value, float) else str(value)]
    return cmd


def _switches(opts, switches: tuple) -> List[str]:
    return [flag for name, flag in switches if getattr(opts, name)]


def patterns(opts: RouteOptions) -> Optional[str]:
    """The value of ``--patterns`` for the hints that are on, or None."""
    hints = []
    if opts.hint_groups:
        order = opts.group_order if opts.group_order in GROUP_ORDERS else "long"
        hints.append("groups" if order == "long" else f"groups-{order}")
    hints += [name for name in ("pairs", "decaps", "shares") if getattr(opts, "hint_" + name)]
    if opts.hint_rows and open_ended(opts):
        hints.append("rows")
    return ",".join(hints) or None


def keeps_all(opts: RouteOptions) -> bool:
    """Whether the copper of the board stays and the router adds to it (scope finish and
    reroute): no parts move there, and no placement is tried."""
    return opts.scope in KEEP_ALL


def open_ended(opts: RouteOptions) -> bool:
    """Whether the run goes on until the user accepts it: not with the wide tracks of pairs, and
    not with nets left to the fill of their area."""
    return opts.until_stop and opts.pairs != "band" and not opts.areas_fill


def preset_values(name: str) -> dict:
    """What a preset of the router sets, in the fields of the dialog. The router's open end has
    a time budget; in the plugin it goes on until the user accepts the result."""
    sets = table.PRESETS[name]
    return {"runs": int(sets["runs"]), "generations": int(sets["generations"]),
            "geometry_generations": int(sets["geometry_generations"]),
            "until_stop": sets["open_end_seconds"] > 0}


def preset_of(values) -> str:
    """The preset whose values these are (options, or the values of a dialog), or "custom"."""
    get = values.get if isinstance(values, dict) else lambda name: getattr(values, name)
    for name in table.PRESETS:
        if all(get(field) == value for field, value in preset_values(name).items()):
            return name
    return CUSTOM


def with_preset(opts: RouteOptions, name: str) -> RouteOptions:
    """The options with the values of a preset."""
    return replace(opts, **preset_values(name))


def settled(opts: RouteOptions) -> RouteOptions:
    """The options as they run: what the scope switches off is off. Where the copper of the
    board stays (finish, reroute) no parts move and no placement is tried; elsewhere the nets
    are not narrowed, because a run of single nets there would take the copper of all others
    away."""
    if keeps_all(opts):
        return replace(opts, move_parts=False, placements=0, clear_corridors=False)
    return replace(opts, nets=None)


def problem(opts: RouteOptions) -> Optional[str]:
    """What keeps these options from running, in the words of the dialog, or None. The router
    refuses the same, in the words of the command line."""
    if opts.scope == "reroute" and not opts.nets:
        return ("Laying nets again needs the nets: name them in the dialog, or select a track, "
                "via or pad of each before you open it.")
    return None


def _global_flags(opts) -> List[str]:
    cmd: List[str] = []
    if opts.threads > 0:
        cmd += ["--threads", str(int(opts.threads))]
    if opts.plane_layers:
        cmd += ["--plane-layers", ",".join(opts.plane_layers)]
    return cmd


def build_command(binary: str, board: Path, output: Path, opts: RouteOptions) -> List[str]:
    cmd = [binary, "route", str(board), "-o", str(output), "--progress", "--scope", opts.scope]
    # single nets on kept copper: the tracks of other nets shift aside and give way, the
    # router's defaults there
    if keeps_all(opts) and opts.nets:
        cmd += ["--nets", ",".join(opts.nets)]
    # always passed, so that 0 stays 0 whatever the default of the router is
    cmd += ["--runs", str(int(opts.runs)), "--via-cost", repr(float(opts.via_cost)),
            "--geometry-generations", str(int(opts.geometry_generations))]
    cmd += _changed(opts, ROUTE_FLAGS)
    if opts.seed:
        cmd += ["--seed", str(int(opts.seed))]
    # placements route the whole board: not where its copper stays
    placements = 0 if keeps_all(opts) else int(opts.placements)
    if placements:
        cmd += ["--placements", str(placements), "--placement-seed", str(int(opts.placement_seed))]
    hints = patterns(opts)
    if hints:
        cmd += ["--patterns", hints]
    # the corridors are cleared by placing parts: not where the copper of the board stays
    if opts.clear_corridors and not keeps_all(opts):
        cmd.append("--clear-corridors")
    # parts move by default where the board is laid anew; where its copper stays they stay
    if not opts.move_parts and not keeps_all(opts):
        cmd.append("--no-move-parts")
    elif opts.drift and not keeps_all(opts):
        cmd.append("--drift")
    if ((opts.move_parts and not keeps_all(opts)) or placements) and opts.fixed:
        cmd += ["--fixed", ",".join(opts.fixed)]
    if opts.pairs != "off":
        cmd += ["--pairs", opts.pairs]
        if opts.pair_pull > 0:
            cmd += ["--pair-pull", repr(float(opts.pair_pull))]
        # the sub-options of the wide track
        if opts.pairs == "band":
            cmd += _changed(opts, PAIR_FLAGS) + _switches(opts, PAIR_SWITCHES)
    if opts.net_widths:
        cmd += ["--net-widths", str(opts.net_widths)]
    if opts.net_priorities:
        cmd += ["--net-priorities", str(opts.net_priorities)]
    if opts.angles_45:
        cmd += ["--angles", "45"]
    # where the copper of the board stays, single nets are laid as tracks; the fill of an area
    # is for a route of the whole board
    if opts.areas_fill and not keeps_all(opts):
        cmd += ["--areas", "fill"]
        for net in opts.pour or []:
            cmd += ["--pour", net]
    if open_ended(opts):
        cmd += ["--until-stop", "--open-via-cost", repr(float(opts.open_via_cost))]
        if opts.air != _default(RouteOptions, "air"):
            cmd += ["--air", repr(float(opts.air))]
    if opts.frames_dir:
        cmd += ["--frames", str(opts.frames_dir)]
    if opts.report:
        cmd += ["--report", str(opts.report)]
    return cmd + _global_flags(opts)


def build_angles_command(binary: str, board: Path, output: Path, nets: Sequence[str] = (),
                         opts: Optional[RouteOptions] = None) -> List[str]:
    """``gummiband angles45``: the unlocked tracks of ``board`` (of ``nets``, or all) on the 45
    degree grid, without routing again. ``opts`` gives the global flags (threads, planes)."""
    cmd = [binary, "angles45", str(board), "-o", str(output)]
    if nets:
        cmd += ["--nets", ",".join(nets)]
    return cmd + _global_flags(opts or RouteOptions())


def angles_line(stdout: str) -> Optional[str]:
    """The summary line of ``gummiband angles45``."""
    m = re.search(r"^45 degrees: .*$", stdout, re.M)
    return m.group(0) if m else None


def build_place_command(binary: str, board: Path, output: Path, report: Path,
                        opts: PlaceOptions) -> List[str]:
    cmd = [binary, "place", str(board), "-o", str(output), "--report", str(report),
           "--starts", str(int(opts.starts)), "--gap", repr(float(opts.gap)),
           "--halo", repr(float(opts.halo))]
    if opts.scope == "selected":
        cmd += ["--only", ",".join(opts.only or [])]
    elif opts.scope == "outside":
        cmd.append("--outside")
    elif opts.scope == "all":
        cmd.append("--all-unlocked")
    if opts.fixed:
        cmd += ["--fixed", ",".join(opts.fixed)]
    if opts.free:
        cmd += ["--free", ",".join(opts.free)]
    flags = tuple(f for f in PLACE_FLAGS if opts.two_sided or f[0] not in PLACE_SIDE_FLAGS)
    return (cmd + _changed(opts, flags) + _switches(opts, PLACE_SWITCHES)
            + _global_flags(opts))


def next_placement_seed(opts: RouteOptions) -> RouteOptions:
    """The options to remember after a run: with placements to try, the next run starts after
    the seeds this one used, so that it tries placements it has not seen."""
    if not opts.placements:
        return opts
    seed = int(opts.placement_seed) + int(opts.placements)
    return replace(opts, placement_seed=seed if seed <= SEED_MAX else 1)


def random_seed() -> int:
    """A new seed for the "New" buttons of the dialogs."""
    return random.randint(1, 999_999)


def parse_nets(text: str) -> List[str]:
    """Net names from a text field: separated by commas, as ``--nets`` takes them. A name may
    hold spaces."""
    return [n.strip() for n in text.split(",") if n.strip()]


def parse_references(text: str) -> List[str]:
    """References from a text field: separated by commas or spaces."""
    return [r for r in re.split(r"[,\s]+", text.strip()) if r]


def tool_env(env: Mapping[str, str] = os.environ, extra_dirs=EXTRA_DIRS) -> dict:
    """The environment for the router: PATH extended by the usual install directories, so
    that it finds rsvg-convert and magick for the animation when KiCad was started from the
    Finder."""
    out = dict(env)
    parts = [p for p in out.get("PATH", os.defpath).split(os.pathsep) if p]
    for d in extra_dirs:
        d = os.path.expanduser(d)
        if d not in parts:
            parts.append(d)
    out["PATH"] = os.pathsep.join(parts)
    return out


@dataclass
class RouteResult:
    cmd: List[str]
    returncode: int
    stdout: str
    stderr: str

    def best_line(self) -> Optional[str]:
        m = re.search(r"^best: .*$", self.stdout, re.M)
        return m.group(0) if m else None

    def unrouted(self) -> List[str]:
        return re.findall(r"^\s*unrouted: (.*)$", self.stdout, re.M)

    def gpu_missing(self) -> bool:
        return re.search(r"^warning: GB_GPU", self.stdout, re.M) is not None

    def animation(self) -> Optional[str]:
        m = re.search(r"^frames: \d+ images, animation (.*)$", self.stdout, re.M)
        return m.group(1).strip() if m else None

    def alternatives(self) -> List[Tuple[str, str]]:
        """(file, summary) of the results the open end leaves to choose from."""
        return re.findall(r"^alternative: (.*): (\d+/\d+ routed.*)$", self.stdout, re.M)

    def placement_seed(self) -> Optional[int]:
        """The seed of the placement that won ``--placements``."""
        m = re.search(r"^best placement: seed (\d+)", self.stdout, re.M)
        return int(m.group(1)) if m else None

    def cleared_corridors(self) -> List[str]:
        """The parts ``--clear-corridors`` placed again."""
        m = re.search(r"^corridors: \d+ parts in the way get new positions: (.*)$", self.stdout,
                      re.M)
        return m.group(1).split() if m else []

    def violations(self) -> Optional[int]:
        m = re.search(r"^clearance check: (\d+) violations", self.stdout, re.M)
        return int(m.group(1)) if m else None


def parse_progress(line: str) -> Optional[dict]:
    """The JSON of a ``progress {...}`` line of the router, or None."""
    if not line.startswith("progress "):
        return None
    try:
        p = json.loads(line[len("progress "):])
    except ValueError:
        return None
    return p if isinstance(p, dict) else None


def progress_text(p: Optional[dict]) -> str:
    """One line for a progress dialog, e.g. "geometry generation 2: 347/348 routed, 261 vias,
    2585 mm, 3 clearance violations"."""
    if not p:
        return "Routing..."
    text = (f"{p.get('phase', '')}: {p.get('routed', 0)}/{p.get('conns', 0)} routed, "
            f"{p.get('vias', 0)} vias, {p.get('length', 0):.0f} mm")
    if p.get("violations") is not None:
        text += f", {p['violations']} clearance violations"
    return text


def converged(p: Optional[dict]) -> bool:
    """The open end has found its level, see ``--until-stop``."""
    return bool(p) and bool(p.get("converged"))


def run_route(cmd: List[str], output: Path, cwd: Optional[Path] = None,
              keep_going: Optional[Callable[[Optional[dict]], bool]] = None,
              accept: Optional[Callable[[], bool]] = None, gpu: bool = False) -> RouteResult:
    """Run the router and wait for it. ``keep_going(progress)`` is polled about ten times a
    second while the router runs, with the latest progress report (see ``parse_progress``);
    returning False kills the router. With ``--until-stop`` the router runs until ``accept()``
    returns True, then it finishes its best result. ``gpu`` sets ``GB_GPU`` for the router."""
    try:
        proc = subprocess.Popen(cmd, cwd=cwd, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                stderr=subprocess.PIPE, text=True, errors="replace",
                                env=dict(tool_env(), GB_GPU="1") if gpu else tool_env())
    except OSError as e:
        raise RunnerError(f"cannot start {cmd[0]}: {e}") from e
    out: dict = {"stdout": [], "progress": None}

    def read_stdout():
        for line in proc.stdout:
            p = parse_progress(line)
            if p is not None:
                out["progress"] = p
            else:
                out["stdout"].append(line)

    def read_stderr():
        out["stderr"] = proc.stderr.read()

    readers = [threading.Thread(target=f, daemon=True) for f in (read_stdout, read_stderr)]
    for t in readers:
        t.start()
    cancelled = False
    accepted = False
    while proc.poll() is None:
        readers[0].join(0.1)
        if keep_going is not None and not cancelled and not keep_going(out["progress"]):
            cancelled = True
            proc.kill()
        if accept is not None and not accepted and accept():
            accepted = True
            try:
                proc.stdin.close()  # the router reads this as the end of the run
            except OSError:
                pass
    for t in readers:
        t.join()
    proc.wait()
    if cancelled:
        raise RouteCancelled("routing cancelled")
    res = RouteResult(cmd, proc.returncode, "".join(out["stdout"]), out.get("stderr", ""))
    if res.returncode != 0 or not output.is_file():
        why = (f"exit code {res.returncode}" if res.returncode != 0
               else f"no output file {output}")
        raise RouteFailed(res, why)
    return res


class RouteCancelled(RunnerError):
    pass


class RouteFailed(RunnerError):
    def __init__(self, result: RouteResult, why: str):
        self.result = result
        super().__init__(
            f"gummiband failed ({why}).\n\nCommand: {' '.join(result.cmd)}\n\n"
            f"stdout:\n{tail(result.stdout)}\n\nstderr:\n{tail(result.stderr)}")


def tail(text: str, lines: int = 40) -> str:
    rows = text.rstrip().splitlines()
    if len(rows) <= lines:
        return "\n".join(rows) or "(empty)"
    return "...\n" + "\n".join(rows[-lines:])
