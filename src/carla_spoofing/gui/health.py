"""Installation checks and install steps for the Setup tab. No Tk here.

Checks mirror scripts/doctor.sh, plus what the install scripts really need
(wget/unzip/curl) and whether the Docker image exists. Results carry language
neutral data (``detail``) and i18n keys (``hint_key``); the window words them.
All system access goes through ``Env`` so the logic is testable with a fake.
"""
from __future__ import annotations

import os
import re
import shlex
import shutil
import socket
import subprocess
from dataclasses import dataclass
from typing import Callable, Dict, List, Optional, Sequence, Tuple

from . import commands as C

OK, WARN, FAIL, SKIP = "ok", "warn", "fail", "skip"

ZIP_REL = "vendor/CarlaAir-v0.1.7.zip"
DIR_REL = "vendor/CarlaAir-v0.1.7"
ZIP_BYTES = 6846384047
BINARY_REL = DIR_REL + "/CarlaUE4/Binaries/Linux/CarlaUE4-Linux-Shipping"
LAUNCHER_REL = DIR_REL + "/CarlaAir.sh"
IMAGE = "carla-spoofing:0.1.0"
MIN_FREE_GB = 25
SELFTEST_OUT = "out/_selftest"
APT_TOOLS = ("git", "make", "wget", "unzip", "curl")

# What `wget` prints per 50 KB when stdout is not a terminal: useless in a console.
WGET_PROGRESS_LINE = re.compile(r"^\s*\d+[KMG]\s[.\s]+\d+%")


@dataclass(frozen=True)
class Result:
    id: str
    status: str
    detail: str = ""        # language-neutral: a version, a path, a size...
    hint_key: str = ""      # i18n key explaining what to do (when not ok)
    hint_fields: Tuple[Tuple[str, str], ...] = ()
    fix: str = ""           # install step that resolves it, if the panel has one


class Env:
    """The real system. Tests substitute a fake with the same methods."""

    def __init__(self, root: str = C.ROOT):
        self.root = root

    def environ(self, name: str) -> str:
        return os.environ.get(name, "")

    def which(self, name: str) -> Optional[str]:
        return shutil.which(name)

    def run(self, argv: Sequence[str], timeout: float = 30.0) -> Tuple[int, str]:
        try:
            p = subprocess.run(list(argv), cwd=self.root, capture_output=True,
                               text=True, errors="replace", timeout=timeout)
            return p.returncode, (p.stdout + p.stderr).strip()
        except FileNotFoundError as e:
            return 127, str(e)
        except subprocess.TimeoutExpired:
            return 124, "timeout"

    def path(self, rel: str) -> str:
        return os.path.join(self.root, rel)

    def exists(self, rel: str) -> bool:
        return os.path.exists(self.path(rel))

    def size(self, rel: str) -> int:
        try:
            return os.path.getsize(self.path(rel))
        except OSError:
            return -1

    def read_text(self, path: str) -> str:
        try:
            with open(path, encoding="utf-8", errors="replace") as f:
                return f.read()
        except OSError:
            return ""

    def free_gb(self) -> int:
        st = os.statvfs(self.root)
        return int(st.f_bavail * st.f_frsize // 1024 ** 3)

    def port_open(self, host: str, port: int) -> bool:
        try:
            with socket.create_connection((host, port), timeout=0.5):
                return True
        except OSError:
            return False

    def remove_tree(self, rel: str) -> None:
        shutil.rmtree(self.path(rel), ignore_errors=True)


def human_bytes(n: float) -> str:
    return f"{n / 1024 ** 3:.2f} GB" if n >= 1024 ** 3 else f"{n / 1024 ** 2:.0f} MB"


def _last_line(text: str) -> str:
    lines = [ln for ln in text.splitlines() if ln.strip()]
    return lines[-1].strip() if lines else ""


# ------------------------------------------------------------------ quick checks

def check_git(env: Env) -> Result:
    path = env.which("git")
    if path:
        return Result("git", OK, path)
    return Result("git", FAIL, hint_key="hint.apt", hint_fields=(("packages", "git"),),
                  fix="apt")


def check_make(env: Env) -> Result:
    path = env.which("make")
    if path:
        return Result("make", OK, path)
    return Result("make", FAIL, hint_key="hint.apt", hint_fields=(("packages", "make"),),
                  fix="apt")


def check_tools(env: Env) -> Result:
    missing = [t for t in ("wget", "unzip", "curl") if not env.which(t)]
    if not missing:
        return Result("tools", OK, "wget, unzip, curl")
    return Result("tools", FAIL, ", ".join(missing), "hint.apt",
                  (("packages", " ".join(missing)),), fix="apt")


def _docker_state(env: Env) -> Tuple[str, str]:
    """("missing"|"permission"|"daemon"|"ok", server version or message)."""
    if not env.which("docker"):
        return "missing", ""
    rc, out = env.run(["docker", "info", "--format", "{{.ServerVersion}}"])
    if rc == 0:
        return "ok", out.strip()
    return ("permission" if "permission denied" in out.lower() else "daemon"), out


def check_docker(env: Env) -> Result:
    state, info = _docker_state(env)
    if state == "ok":
        return Result("docker", OK, info)
    return Result("docker", FAIL, "", f"hint.docker_{state}")


def check_compose(env: Env) -> Result:
    if not env.which("docker"):
        return Result("compose", SKIP)
    rc, out = env.run(["docker", "compose", "version", "--short"])
    if rc == 0:
        return Result("compose", OK, out.strip())
    return Result("compose", FAIL, "", "hint.compose")


def check_nvidia_driver(env: Env) -> Result:
    if env.which("nvidia-smi"):
        rc, out = env.run(["nvidia-smi", "--query-gpu=name", "--format=csv,noheader"])
        if rc == 0 and out.strip():
            return Result("nvidia_driver", OK, out.splitlines()[0].strip())
    return Result("nvidia_driver", FAIL, "", "hint.nvidia_driver")


def check_toolkit(env: Env) -> Result:
    state, _ = _docker_state(env)
    if state == "ok":
        rc, out = env.run(["docker", "info", "--format", "{{json .Runtimes}}"])
        if rc == 0 and "nvidia" in out:
            return Result("toolkit", OK, "nvidia runtime")
    if env.which("nvidia-ctk"):
        if '"nvidia"' in env.read_text("/etc/docker/daemon.json"):
            return Result("toolkit", OK, "nvidia-ctk")
        return Result("toolkit", WARN, "nvidia-ctk", "hint.toolkit_unconfigured",
                      fix="toolkit")
    return Result("toolkit", WARN, "", "hint.install_button", fix="toolkit")


def check_disk(env: Env) -> Result:
    free = env.free_gb()
    if free >= MIN_FREE_GB:
        return Result("disk", OK, f"{free} GB")
    return Result("disk", WARN, f"{free} GB", "hint.disk")


def check_display(env: Env) -> Result:
    display = env.environ("DISPLAY")
    if display and env.exists("/tmp/.X11-unix") and env.which("xhost"):
        return Result("display", OK, display)
    return Result("display", WARN, display, "hint.display")


def _extracted(env: Env) -> bool:
    return env.exists(LAUNCHER_REL) and env.exists(BINARY_REL)


def check_download(env: Env) -> Result:
    if _extracted(env):
        return Result("download", OK, DIR_REL)
    size = env.size(ZIP_REL)
    if size == ZIP_BYTES:
        return Result("download", OK, human_bytes(size))
    if size > 0:
        return Result("download", WARN, f"{human_bytes(size)} / {human_bytes(ZIP_BYTES)}",
                      "hint.download_partial", fix="download")
    return Result("download", WARN, "", "hint.install_button", fix="download")


def check_extract(env: Env) -> Result:
    if _extracted(env):
        return Result("extract", OK, DIR_REL)
    return Result("extract", WARN, "", "hint.install_button", fix="extract")


def check_image(env: Env) -> Result:
    if _docker_state(env)[0] != "ok":
        return Result("image", SKIP, "", "hint.need_docker")
    rc, out = env.run(["docker", "image", "inspect", IMAGE, "--format", "{{.Id}}"])
    if rc == 0:
        return Result("image", OK, f"{IMAGE}  ({out.strip()[7:19]})")
    return Result("image", WARN, "", "hint.install_button", fix="build")


QUICK: Tuple[Tuple[str, Callable[[Env], Result]], ...] = (
    ("git", check_git), ("make", check_make), ("tools", check_tools),
    ("docker", check_docker), ("compose", check_compose),
    ("nvidia_driver", check_nvidia_driver), ("toolkit", check_toolkit),
    ("disk", check_disk), ("display", check_display),
    ("download", check_download), ("extract", check_extract), ("image", check_image),
)


def run_quick(env: Env, emit: Callable[[Result], None]) -> List[Result]:
    out = []
    for check_id, fn in QUICK:
        try:
            result = fn(env)
        except Exception as e:      # a broken probe must not hide the others
            result = Result(check_id, FAIL, f"{type(e).__name__}: {e}")
        out.append(result)
        emit(result)
    return out


# ------------------------------------------------------------------ functional checks

def _in_container(*cmd: str) -> List[str]:
    return C.COMPOSE + ["run", "--rm", "--no-deps", "-T", "spoofing", *cmd]


def deep_gpu_container(env: Env) -> Result:
    rc, out = env.run(["docker", "run", "--rm", "--gpus", "all", "--entrypoint",
                       "nvidia-smi", IMAGE, "--query-gpu=name", "--format=csv,noheader"],
                      timeout=180)
    if rc == 0 and out.strip():
        return Result("gpu_container", OK, _last_line(out))
    return Result("gpu_container", FAIL, _last_line(out), "hint.gpu_container")


def deep_container_python(env: Env) -> Result:
    code = "import carla, airsim, numpy, PIL, carla_spoofing; print('carla airsim numpy Pillow')"
    rc, out = env.run(_in_container("python", "-c", code), timeout=900)
    if rc == 0:
        return Result("container_python", OK, "carla, airsim, numpy, Pillow")
    return Result("container_python", FAIL, _last_line(out), "hint.container_python")


def deep_selftest(env: Env) -> Result:
    env.remove_tree(SELFTEST_OUT)
    try:
        rc, out = env.run(_in_container(
            "python", "-m", "carla_spoofing.scenarios.do_not_pass_spoofing",
            "--mode", "mock", "--run", "both", "--out", "/workspace/" + SELFTEST_OUT),
            timeout=600)
        if rc == 0 and env.exists(SELFTEST_OUT + "/comparison.json"):
            return Result("selftest", OK, "comparison.json")
        return Result("selftest", FAIL, _last_line(out), "hint.selftest")
    finally:
        env.remove_tree(SELFTEST_OUT)


def deep_sim_rpc(env: Env) -> Result:
    if not env.port_open("127.0.0.1", 2000):
        return Result("sim_rpc", SKIP, "", "hint.sim_not_running")
    code = ("import carla; c = carla.Client('carla-sim', 2000); c.set_timeout(15); "
            "print(c.get_server_version(), c.get_world().get_map().name.split('/')[-1])")
    rc, out = env.run(_in_container("python", "-c", code), timeout=120)
    if rc == 0 and out.strip():
        return Result("sim_rpc", OK, _last_line(out))
    return Result("sim_rpc", FAIL, _last_line(out), "hint.sim_rpc")


DEEP: Tuple[Tuple[str, Callable[[Env], Result]], ...] = (
    ("gpu_container", deep_gpu_container), ("container_python", deep_container_python),
    ("selftest", deep_selftest), ("sim_rpc", deep_sim_rpc),
)


def run_deep(env: Env, emit: Callable[[Result], None]) -> List[Result]:
    """Needs the image; without it every functional check is skipped."""
    out = []
    ready = _docker_state(env)[0] == "ok" and env.run(
        ["docker", "image", "inspect", IMAGE])[0] == 0
    for check_id, fn in DEEP:
        if not ready:
            result = Result(check_id, SKIP, "", "hint.need_image")
        else:
            try:
                result = fn(env)
            except Exception as e:
                result = Result(check_id, FAIL, f"{type(e).__name__}: {e}")
        out.append(result)
        emit(result)
    return out


# ------------------------------------------------------------------ summary

def is_pending(r: Result) -> bool:
    return r.status in (WARN, FAIL) and bool(r.fix)


def summarize(results: Sequence[Result]) -> Dict[str, int]:
    """fails: need manual action; pending: an install step fixes it; warns: the rest."""
    fails = sum(1 for r in results if r.status == FAIL and not r.fix)
    pending = sum(1 for r in results if is_pending(r))
    warns = sum(1 for r in results if r.status == WARN and not r.fix)
    return {"fails": fails, "pending": pending, "warns": warns}


def needs_attention(results: Sequence[Result]) -> bool:
    s = summarize(results)
    return bool(s["fails"] or s["pending"])


# ------------------------------------------------------------------ install steps

@dataclass(frozen=True)
class Step:
    id: str
    check_id: str           # the check that tells whether the step is done
    terminal: bool = False  # needs sudo: runs in an external terminal


STEPS: Dict[str, Step] = {s.id: s for s in (
    Step("apt", "tools", terminal=True),
    Step("toolkit", "toolkit", terminal=True),
    Step("download", "download"),
    Step("extract", "extract"),
    Step("build", "image"),
)}
PIPELINE = ("download", "extract", "build")


def missing_apt_packages(env: Env) -> List[str]:
    return [t for t in APT_TOOLS if not env.which(t)]


def step_command(step_id: str, env: Env) -> str:
    """Shell command for a terminal step."""
    if step_id == "toolkit":
        return "make toolkit"
    if step_id == "apt":
        packages = " ".join(missing_apt_packages(env)) or " ".join(APT_TOOLS)
        return f"sudo apt update && sudo apt install -y {packages}"
    raise ValueError(f"not a terminal step: {step_id}")


def step_argv(step_id: str) -> List[str]:
    """argv for a step that runs inside the panel's console."""
    if step_id == "download":
        return ["bash", "scripts/download_carlaair.sh"]
    if step_id == "extract":
        return ["bash", "scripts/extract_carlaair.sh"]
    if step_id == "build":
        return C.COMPOSE + ["build"]
    raise ValueError(f"not a console step: {step_id}")


_TERMINALS = (("x-terminal-emulator", ["-e"]), ("gnome-terminal", ["--wait", "--"]),
              ("konsole", ["-e"]), ("xfce4-terminal", ["-x"]), ("xterm", ["-e"]))


def terminal_argv(env: Env, shell_command: str, closing_prompt: str) -> Optional[List[str]]:
    """argv that runs ``shell_command`` in a terminal window, or None if none exists."""
    script = (f"cd {shlex.quote(env.root)} && {shell_command}; echo; "
              f"read -r -p {shlex.quote(closing_prompt + ' ')} _")
    for name, flags in _TERMINALS:
        if env.which(name):
            return [name, *flags, "bash", "-c", script]
    return None
