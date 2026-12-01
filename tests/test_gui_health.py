import pytest

from carla_spoofing.gui import health as H
from carla_spoofing.gui.health import FAIL, OK, SKIP, WARN


class FakeEnv:
    """A machine described by data. ``runs`` maps a command prefix to (rc, output)."""

    root = "/repo"

    def __init__(self, tools=("git", "make", "wget", "unzip", "curl", "docker",
                              "nvidia-smi", "nvidia-ctk", "xhost"),
                 files=None, sizes=None, runs=None, environ=None, free=100,
                 daemon_json='{"runtimes": {"nvidia": {}}}', port=False):
        self.tools = set(tools)
        self.files = set(files if files is not None else (
            "/tmp/.X11-unix", H.LAUNCHER_REL, H.BINARY_REL))
        self.sizes = sizes or {}
        self.runs = {
            ("docker", "info", "--format", "{{.ServerVersion}}"): (0, "27.1.1"),
            ("docker", "info", "--format", "{{json .Runtimes}}"): (0, '{"nvidia":{},"runc":{}}'),
            ("docker", "compose", "version"): (0, "2.29.1"),
            ("nvidia-smi", "--query-gpu=name"): (0, "NVIDIA GeForce RTX 5050 Laptop GPU"),
            ("docker", "image", "inspect"): (0, "sha256:1b4ad18ddc8c0000"),
            ("docker", "run"): (0, "NVIDIA GeForce RTX 5050 Laptop GPU"),
        }
        self.runs.update(runs or {})
        self._environ = {"DISPLAY": ":1"} if environ is None else environ
        self.free = free
        self.daemon_json = daemon_json
        self.port = port
        self.removed = []
        self.calls = []

    def environ(self, name): return self._environ.get(name, "")
    def which(self, name): return f"/usr/bin/{name}" if name in self.tools else None
    def exists(self, rel): return rel in self.files
    def size(self, rel): return self.sizes.get(rel, -1)
    def read_text(self, path): return self.daemon_json
    def free_gb(self): return self.free
    def port_open(self, host, port): return self.port
    def remove_tree(self, rel): self.removed.append(rel); self.files.discard(rel + "/comparison.json")

    def run(self, argv, timeout=30):
        self.calls.append(tuple(argv))
        for n in range(len(argv), 0, -1):
            if tuple(argv[:n]) in self.runs:
                value = self.runs[tuple(argv[:n])]
                return value(argv) if callable(value) else value
        return 1, "unexpected command"


def results(env):
    return {r.id: r for r in H.run_quick(env, lambda r: None)}


def test_fully_installed_machine_is_all_ok():
    res = results(FakeEnv())
    assert {r.status for r in res.values()} == {OK}
    assert res["docker"].detail == "27.1.1" and "RTX 5050" in res["nvidia_driver"].detail
    assert res["image"].detail.startswith(H.IMAGE)
    assert not H.needs_attention(list(res.values()))
    assert H.summarize(list(res.values())) == {"fails": 0, "pending": 0, "warns": 0}


def test_fresh_machine_lists_the_install_steps_in_order():
    env = FakeEnv(files={"/tmp/.X11-unix"}, runs={
        ("docker", "image", "inspect"): (1, "No such image"),
        ("docker", "info", "--format", "{{json .Runtimes}}"): (0, '{"runc":{}}')},
        daemon_json="{}", tools=("git", "make", "wget", "unzip", "curl", "docker",
                                 "nvidia-smi", "xhost"))
    res = results(env)
    assert [res[i].fix for i in ("toolkit", "download", "extract", "image")] == \
        ["toolkit", "download", "extract", "build"]
    assert all(res[i].status == WARN for i in ("toolkit", "download", "extract", "image"))
    assert H.needs_attention(list(res.values()))
    assert H.summarize(list(res.values()))["pending"] == 4


def test_missing_system_tools_offer_the_apt_step_and_name_the_packages():
    env = FakeEnv(tools=("make", "docker", "nvidia-smi", "xhost"))
    res = results(env)
    assert res["git"].status == FAIL and res["git"].fix == "apt"
    assert res["tools"].detail == "wget, unzip, curl"
    assert dict(res["tools"].hint_fields) == {"packages": "wget unzip curl"}
    assert H.missing_apt_packages(env) == ["git", "wget", "unzip", "curl"]
    assert H.step_command("apt", env) == "sudo apt update && sudo apt install -y git wget unzip curl"


@pytest.mark.parametrize("tools,output,hint", [
    (("git",), "", "hint.docker_missing"),
    (("docker",), "permission denied while trying to connect to the Docker daemon", "hint.docker_permission"),
    (("docker",), "Cannot connect to the Docker daemon at unix:///var/run/docker.sock", "hint.docker_daemon"),
])
def test_docker_failures_get_the_right_hint(tools, output, hint):
    env = FakeEnv(tools=tools, runs={("docker", "info", "--format", "{{.ServerVersion}}"): (1, output)})
    res = results(env)
    assert res["docker"].status == FAIL and res["docker"].hint_key == hint
    assert res["image"].status == SKIP                      # cannot ask docker
    assert res["compose"].status == (SKIP if "docker" not in tools else OK)
    assert H.summarize(list(res.values()))["fails"] >= 1


def test_gpu_driver_failure_has_no_install_button():
    res = results(FakeEnv(tools=("git", "make", "wget", "unzip", "curl", "docker", "xhost"),))
    assert res["nvidia_driver"].status == FAIL and res["nvidia_driver"].fix == ""
    assert H.summarize(list(res.values()))["fails"] == 1


def test_toolkit_installed_but_not_configured():
    env = FakeEnv(daemon_json="{}", runs={
        ("docker", "info", "--format", "{{json .Runtimes}}"): (0, '{"runc":{}}')})
    r = results(env)["toolkit"]
    assert r.status == WARN and r.fix == "toolkit" and r.hint_key == "hint.toolkit_unconfigured"


def test_partial_download_reports_progress_and_resumes():
    env = FakeEnv(files={"/tmp/.X11-unix"}, sizes={H.ZIP_REL: 3 * 1024 ** 3})
    r = results(env)["download"]
    assert r.status == WARN and r.fix == "download" and r.detail.startswith("3.00 GB /")
    env = FakeEnv(files={"/tmp/.X11-unix"}, sizes={H.ZIP_REL: H.ZIP_BYTES})
    assert results(env)["download"].status == OK
    assert results(env)["extract"].fix == "extract"


def test_extracted_binary_makes_the_zip_unnecessary():
    r = results(FakeEnv(sizes={}))["download"]
    assert r.status == OK and r.detail == H.DIR_REL


def test_incomplete_extraction_is_not_ok():
    env = FakeEnv(files={"/tmp/.X11-unix", H.LAUNCHER_REL})     # launcher but no binary
    assert results(env)["extract"].status == WARN


def test_low_disk_and_no_display_are_warnings_without_install_steps():
    res = results(FakeEnv(free=7, environ={}))
    assert res["disk"].status == WARN and res["disk"].detail == "7 GB"
    assert res["display"].status == WARN
    assert not H.needs_attention(list(res.values()))
    assert H.summarize(list(res.values()))["warns"] == 2


def test_a_crashing_probe_becomes_a_failed_row_and_does_not_stop_the_rest(monkeypatch):
    def boom(env): raise RuntimeError("kaput")
    monkeypatch.setattr(H, "QUICK", (("git", boom),) + H.QUICK[1:])
    res = results(FakeEnv())
    assert res["git"].status == FAIL and "kaput" in res["git"].detail
    assert res["make"].status == OK and len(res) == len(H.QUICK)


def test_functional_checks_all_pass_on_a_working_install():
    env = FakeEnv(port=True, runs={
        ("docker", "compose"): lambda argv: (0, "ok") if "-c" not in argv else (0, "0.9.16 Town01"),
    })
    # the self-test must leave a comparison.json behind while it runs
    real_run = env.run
    def run(argv, timeout=30):
        if "do_not_pass_spoofing" in " ".join(argv):
            env.files.add(H.SELFTEST_OUT + "/comparison.json")
        return real_run(argv, timeout)
    env.run = run
    out = {r.id: r for r in H.run_deep(env, lambda r: None)}
    assert {r.status for r in out.values()} == {OK}
    assert out["sim_rpc"].detail == "0.9.16 Town01"
    assert env.removed == [H.SELFTEST_OUT, H.SELFTEST_OUT]       # cleaned before and after


def test_functional_checks_report_gpu_and_selftest_failures_and_skip_sim():
    env = FakeEnv(runs={
        ("docker", "run"): (125, "could not select device driver \"\" with capabilities: [[gpu]]"),
        ("docker", "compose"): (1, "Traceback...\nModuleNotFoundError: No module named 'carla'"),
    })
    out = {r.id: r for r in H.run_deep(env, lambda r: None)}
    assert out["gpu_container"].status == FAIL and "capabilities" in out["gpu_container"].detail
    assert out["container_python"].status == FAIL and "carla" in out["container_python"].detail
    assert out["selftest"].status == FAIL and out["selftest"].hint_key == "hint.selftest"
    assert out["sim_rpc"].status == SKIP and out["sim_rpc"].hint_key == "hint.sim_not_running"
    assert env.removed[-1] == H.SELFTEST_OUT                      # cleaned up even on failure


def test_functional_checks_are_skipped_without_the_image():
    env = FakeEnv(runs={("docker", "image", "inspect"): (1, "No such image")})
    out = H.run_deep(env, lambda r: None)
    assert {r.status for r in out} == {SKIP} and {r.hint_key for r in out} == {"hint.need_image"}
    assert not any(c[:2] == ("docker", "run") or c[:2] == ("docker", "compose") for c in env.calls)


def test_step_commands():
    assert H.step_argv("download") == ["bash", "scripts/download_carlaair.sh"]
    assert H.step_argv("extract") == ["bash", "scripts/extract_carlaair.sh"]
    assert H.step_argv("build")[-1] == "build" and "docker/docker-compose.yml" in H.step_argv("build")
    assert H.step_command("toolkit", FakeEnv()) == "make toolkit"
    assert H.PIPELINE == ("download", "extract", "build")
    with pytest.raises(ValueError):
        H.step_argv("toolkit")
    with pytest.raises(ValueError):
        H.step_command("build", FakeEnv())
    assert {s.id for s in H.STEPS.values() if s.terminal} == {"apt", "toolkit"}


def test_terminal_launcher_quotes_the_command_and_reports_when_none_exists():
    argv = H.terminal_argv(FakeEnv(tools=("xterm",)), "make toolkit", "Press Enter")
    assert argv[:3] == ["xterm", "-e", "bash"] and argv[3] == "-c"
    assert "cd /repo && make toolkit;" in argv[4] and "Press Enter" in argv[4]
    gnome = H.terminal_argv(FakeEnv(tools=("gnome-terminal",)), "x", "p")
    assert gnome[:3] == ["gnome-terminal", "--wait", "--"]
    assert H.terminal_argv(FakeEnv(tools=()), "x", "p") is None
    tricky = H.terminal_argv(FakeEnv(tools=("xterm",)), "make toolkit", "it's done")
    import shlex
    assert "it's done" in shlex.split(tricky[4].split("read -r -p ")[1])[0]


def test_wget_progress_lines_are_recognised_and_normal_lines_are_not():
    dots = "    50K .......... .......... .......... .......... ..........  0%  384M 0s"
    giga = " 32768K ......                             100% 2.87G=0.02s"
    assert H.WGET_PROGRESS_LINE.match(dots) and H.WGET_PROGRESS_LINE.match(giga)
    for line in ("--2026-12-01 15:39:07--  http://x/f.bin", "Length: 40000000 (38M)",
                 "Saving to: 'out1.bin'", "OK: vendor/x.zip (6846384047 bytes)"):
        assert not H.WGET_PROGRESS_LINE.match(line)
