"""Command construction for the launcher window. No Tk here, so it is testable.

Mirrors the Makefile: scenarios run inside the ``spoofing`` compose service,
the simulator is the ``carla-sim`` service. A flag is only emitted when its
value differs from the scenario's own argparse default, so the shown command
stays short and cannot drift from the code when a default changes.
"""
from __future__ import annotations

import json
import os
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
COMPOSE = ["docker", "compose", "-f", "docker/docker-compose.yml"]
HEADLESS_COMPOSE = COMPOSE + ["-f", "docker/docker-compose.headless.yml"]

MODES = ("mock", "carla")
RUNS = ("both", "honest", "spoofed")
MAPS = ("Town01", "Town10HD")


@dataclass(frozen=True)
class Param:
    flag: str
    label_key: str
    kind: str = "float"            # float | int | bool | choice | text
    default: object = None
    choices: Tuple[str, ...] = ()
    carla_only: bool = False

    @property
    def key(self) -> str:
        return self.flag.lstrip("-").replace("-", "_")


@dataclass(frozen=True)
class Scenario:
    key: str
    title_key: str
    desc_key: str
    command: Tuple[str, ...]       # what to run inside the spoofing container
    out_dir: str                   # relative to the repo root
    sim_map: Optional[str]         # map the live simulator must be on
    params: Tuple[Param, ...]
    has_run: bool = True
    supports_survey: bool = False


_DRONE_FLAGS = (
    Param("--no-fly-drone", "p.no_fly_drone", "bool", False, carla_only=True),
    Param("--keep-vehicles", "p.keep_vehicles", "bool", False, carla_only=True),
)

SCENARIOS: Tuple[Scenario, ...] = (
    Scenario(
        key="do_not_pass",
        title_key="sc.do_not_pass.title",
        desc_key="sc.do_not_pass.desc",
        command=("python", "-m", "carla_spoofing.scenarios.do_not_pass_spoofing"),
        out_dir="out/do_not_pass", sim_map="Town01",
        params=(
            Param("--ego-back", "p.ego_back", "float", 55.0),
            Param("--lead-ahead", "p.lead_ahead", "float", 30.0),
            Param("--oncoming-ahead", "p.oncoming_ahead", "float", 110.0),
            Param("--lead-speed", "p.lead_speed", "float", 18.0),
            Param("--oncoming-speed", "p.oncoming_speed", "float", 35.0),
            Param("--drone-back", "p.drone_back.do_not_pass", "float", -2.5,
                  carla_only=True),
            Param("--duration", "p.duration", "float", 60.0),
            Param("--rate", "p.rate", "float", 1.0),
            Param("--crash-hold", "p.crash_hold", "float", 3.0),
            Param("--linger", "p.linger", "float", 7.0,
                  carla_only=True),
        ) + _DRONE_FLAGS,
    ),
    Scenario(
        key="left_turn",
        title_key="sc.left_turn.title",
        desc_key="sc.left_turn.desc",
        command=("python", "-m", "carla_spoofing.scenarios.left_turn_spoofing"),
        out_dir="out/left_turn", sim_map="Town10HD", supports_survey=True,
        params=(
            Param("--ego-back", "p.ego_back", "float", 80.0),
            Param("--stop-line", "p.stop_line", "float", 6.0),
            Param("--crossing-speed", "p.crossing_speed", "float", 35.0),
            Param("--drone-back", "p.drone_back.left_turn", "float", 28.0, carla_only=True),
            Param("--drone-side", "p.drone_side", "float", 6.0, carla_only=True),
            Param("--drone-height", "p.drone_height", "float", 20.0, carla_only=True),
            Param("--duration", "p.duration", "float", 60.0),
            Param("--rate", "p.rate", "float", 1.0),
            Param("--crash-hold", "p.crash_hold", "float", 3.0),
            Param("--linger", "p.linger", "float", 4.0,
                  carla_only=True),
            Param("--live-lights", "p.live_lights", "bool", False, carla_only=True),
            Param("--allow-map-reload", "p.allow_map_reload", "bool", False, carla_only=True),
        ) + _DRONE_FLAGS,
    ),
    Scenario(
        key="vru_warning",
        title_key="sc.vru_warning.title",
        desc_key="sc.vru_warning.desc",
        command=("python", "-m", "carla_spoofing.scenarios.intersection_vru_spoofing"),
        out_dir="out/vru_warning", sim_map=None,
        params=(
            Param("--ego-back", "p.ego_back", "float", 45.0),
            Param("--ego-speed", "p.ego_speed", "float", 30.0),
            Param("--pedestrian-speed", "p.pedestrian_speed", "float", 4.5),
            Param("--cyclist-speed", "p.cyclist_speed", "float", 14.0),
            Param("--drone-back", "p.drone_back.vru_warning", "float", 10.0,
                  carla_only=True),
            Param("--drone-height", "p.drone_height", "float", 10.0,
                  carla_only=True),
            Param("--duration", "p.duration", "float", 30.0),
            Param("--rate", "p.rate", "float", 1.0),
            Param("--crash-hold", "p.crash_hold", "float", 3.0),
            Param("--linger", "p.linger", "float", 7.0,
                  carla_only=True),
        ) + _DRONE_FLAGS,
    ),
    Scenario(
        key="spoof",
        title_key="sc.spoof.title",
        desc_key="sc.spoof.desc",
        command=("carla-spoof",),
        out_dir="out", sim_map=None, has_run=False,
        params=(
            Param("--attack", "p.attack", "choice", "fake_object",
                  choices=("fake_object", "remove_object", "camera", "none")),
            Param("--duration", "p.duration_spoof", "float", 60.0),
            Param("--rate", "p.rate_spoof", "float", 1.0),
            Param("--fake-x", "p.fake_x", "float", 15.0),
            Param("--fake-y", "p.fake_y", "float", 0.0),
            Param("--fake-class", "p.fake_class", "text", "car"),
            Param("--remove-x", "p.remove_x", "float", None),
            Param("--remove-y", "p.remove_y", "float", 0.0),
            Param("--max-senders", "p.max_senders", "int", 0),
        ),
    ),
)


def scenario_by_key(key: str) -> Scenario:
    for s in SCENARIOS:
        if s.key == key:
            return s
    raise KeyError(key)


class ParamError(ValueError):
    """A form field holds something its type cannot parse; the GUI words it."""

    def __init__(self, label_key: str, kind: str, text: str):
        super().__init__(f"{label_key}: expected {kind}, got {text!r}")
        self.label_key = label_key
        self.kind = kind
        self.text = text


def _fmt(value) -> str:
    if isinstance(value, float) and value == int(value):
        return str(int(value))
    return str(value)


def _same(kind: str, text: str, default) -> bool:
    if default is None:
        return text == ""
    if kind in ("float", "int"):
        try:
            return float(text) == float(default)
        except ValueError:
            return False
    return text == str(default)


def collect_args(params: Tuple[Param, ...], values: Dict[str, object],
                 mode: str) -> List[str]:
    """Turn form values into CLI flags. Raises ValueError naming the bad field."""
    out: List[str] = []
    for p in params:
        if p.carla_only and mode != "carla":
            continue
        raw = values.get(p.key, p.default)
        if p.kind == "bool":
            if raw:
                out.append(p.flag)
            continue
        text = "" if raw is None else str(raw).strip()
        if p.kind in ("float", "int") and text != "":
            try:
                float(text) if p.kind == "float" else int(text)
            except ValueError:
                raise ParamError(p.label_key, p.kind, text) from None
        if _same(p.kind, text, p.default) or text == "":
            continue
        out += [p.flag, text]
    return out


def build_scenario_command(sc: Scenario, mode: str, run: str,
                           values: Dict[str, object], survey: bool = False
                           ) -> Tuple[List[str], Dict[str, str]]:
    """(argv, extra env) to run a scenario, relative to ROOT."""
    if mode not in MODES:
        raise ValueError(f"invalid mode: {mode}")
    argv = COMPOSE + ["run", "--rm", "--no-deps", "spoofing", *sc.command,
                      "--mode", mode]
    if mode == "carla":
        argv += ["--host", "carla-sim", "--port", "2000"]
    if survey:
        if not sc.supports_survey or mode != "carla":
            raise ValueError("--survey exists only for Left Turn in carla mode")
        argv += ["--survey"]
    else:
        if sc.has_run:
            if run not in RUNS:
                raise ValueError(f"invalid run: {run}")
            argv += ["--run", run]
        argv += collect_args(sc.params, values, mode)
    argv += ["--out", "/workspace/" + sc.out_dir]
    env = {"MAP": sc.sim_map} if (sc.sim_map == "Town10HD" and mode == "carla") else {}
    return argv, env


def sim_up_command(map_name: str, headless: bool, spawn_traffic: bool
                   ) -> Tuple[List[str], Dict[str, str]]:
    if map_name not in MAPS:
        raise ValueError(f"invalid map: {map_name}")
    env = {"MAP": map_name, "SPAWN_TRAFFIC": "1" if spawn_traffic else "0"}
    if headless:
        return HEADLESS_COMPOSE + ["up", "carla-sim"], env
    return ["bash", "scripts/run_sim_gui.sh"], env


def sim_down_command() -> List[str]:
    return COMPOSE + ["down"]


def sim_logs_command() -> List[str]:
    return COMPOSE + ["logs", "--tail", "200", "-f", "carla-sim"]


def doctor_command() -> List[str]:
    return ["bash", "scripts/doctor.sh"]


def shell_preview(argv: List[str], env: Dict[str, str]) -> str:
    import shlex
    prefix = "".join(f"{k}={shlex.quote(v)} " for k, v in env.items())
    return prefix + " ".join(shlex.quote(a) for a in argv)


@dataclass
class Verdict:
    ok: bool
    reason: str = ""               # "missing" | "unreadable" when not ok
    detail: str = ""
    rows: List[Tuple[str, str]] = field(default_factory=list)
    headline: List[Tuple[str, bool]] = field(default_factory=list)
    mode: str = ""
    map: str = ""
    written_at: str = ""
    evidence_valid: Optional[bool] = None
    evidence_problems: List[str] = field(default_factory=list)


def load_verdict(out_dir: str) -> Verdict:
    """Read <out_dir>/comparison.json; never raises."""
    path = os.path.join(ROOT, out_dir, "comparison.json")
    if not os.path.isfile(path):
        return Verdict(False, "missing")
    try:
        with open(path, encoding="utf-8") as f:
            data = json.load(f)
        verdict = data.get("verdict") or {}
    except (OSError, ValueError, AttributeError) as e:
        return Verdict(False, "unreadable", f"{path}: {e}")
    rows = [(k, _fmt(v)) for k, v in verdict.items()]
    headline = [(k, bool(v)) for k, v in verdict.items()
                if k.startswith("attack_caused_")]
    return Verdict(
        True, rows=rows, headline=headline,
        mode=str(data.get("mode", "")), map=str(data.get("map", "")),
        written_at=str(data.get("written_at", "")),
        evidence_valid=data.get("evidence_valid"),
        evidence_problems=list(data.get("evidence_problems") or []),
    )
