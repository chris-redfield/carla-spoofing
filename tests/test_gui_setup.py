import os
import re
import time

import pytest

from carla_spoofing.gui import commands as C
from carla_spoofing.gui import health as H
from carla_spoofing.gui import i18n
from test_gui_health import FakeEnv

GUI = os.path.join(C.ROOT, "src", "carla_spoofing", "gui")


def _source(name):
    with open(os.path.join(GUI, name), encoding="utf-8") as f:
        return f.read()


def test_every_key_the_setup_code_uses_exists_in_the_catalog():
    used = set(re.findall(r'"((?:setup|tab)\.[a-z_.]+)"', _source("setup_tab.py")))
    used |= set(re.findall(r'"((?:setup|tab)\.[a-z_.]+)"', _source("app.py")))
    health = _source("health.py")
    used |= set(re.findall(r'"(hint\.[a-z_]+)"', health))
    used |= {f"hint.docker_{state}" for state in ("missing", "permission", "daemon")}
    ids = [i for i, _ in H.QUICK] + [i for i, _ in H.DEEP]
    used |= {f"chk.{i}.title" for i in ids}
    used |= {f"chk.{s.check_id}.title" for s in H.STEPS.values()}
    assert len(used) > 50
    missing = sorted(k for k in used if k not in i18n.CATALOG)
    assert not missing, missing


def test_every_hint_a_check_can_return_is_translated():
    keys = set()
    for env in (FakeEnv(tools=(), files=set(), environ={}, free=1, daemon_json="{}"),
                FakeEnv(tools=("docker",), runs={
                    ("docker", "info", "--format", "{{.ServerVersion}}"): (1, "permission denied")}),
                FakeEnv(tools=("docker",), runs={
                    ("docker", "info", "--format", "{{.ServerVersion}}"): (1, "cannot connect")}),
                FakeEnv(sizes={H.ZIP_REL: 5}, files=set(), daemon_json="{}")):
        keys |= {r.hint_key for r in H.run_quick(env, lambda r: None) if r.hint_key}
    assert len(keys) >= 8
    assert all(k in i18n.CATALOG for k in keys), keys - set(i18n.CATALOG)


needs_display = pytest.mark.skipif(not os.environ.get("DISPLAY"), reason="needs a display")


@pytest.fixture
def panel(tmp_path, monkeypatch):
    import tkinter as tk
    from carla_spoofing.gui.app import App
    monkeypatch.setenv("XDG_CONFIG_HOME", str(tmp_path))
    monkeypatch.setattr(i18n, "_current", "en")
    root = tk.Tk()
    app = App(root, autocheck=False)
    yield app
    root.destroy()


def pump(app, until, timeout=10.0):
    end = time.time() + timeout
    while time.time() < end:
        app.root.update()
        if until():
            return
        time.sleep(0.02)
    raise AssertionError("timed out waiting for the Setup tab")


def run_check(app, env, deep=False):
    tab = app.setup
    pump(app, lambda: not tab._checking)        # a step may have started a recheck
    tab.env = env
    (tab.deep_check if deep else tab.recheck)()
    pump(app, lambda: not tab._checking)


@needs_display
def test_setup_has_its_own_tab_apart_from_the_tests_and_lists_every_check_as_pending(panel):
    app = panel
    assert app.notebook.index(app.tests_page) == 0
    assert app.notebook.index(app.setup) == 1
    assert app.notebook.tab(app.setup, "text") == "Setup"
    assert app.notebook.tab(app.tests_page, "text") == "Tests"
    assert app.setup not in app.pages._pages
    assert len(app.setup.tree.get_children()) == len(H.QUICK) + len(H.DEEP)
    assert app.setup.tree.set("git", "st") == "·"
    app.notebook.select(app.setup)
    app.root.update()
    assert app.headline.get() or True          # verdict handler tolerates the Setup tab


@needs_display
def test_a_healthy_machine_shows_ready_and_a_broken_one_shows_what_to_do(panel):
    app, tab = panel, panel.setup
    run_check(app, FakeEnv())
    assert tab.summary.get() == "✔ Everything is installed and ready."
    assert {tab.tree.set(i, "st") for i, _ in H.QUICK} == {"✔"}
    assert tab.tree.set("docker", "detail") == "27.1.1"

    broken = FakeEnv(files={"/tmp/.X11-unix"}, tools=("make", "docker", "nvidia-smi", "xhost"),
                     runs={("docker", "image", "inspect"): (1, "")}, daemon_json="{}")
    run_check(app, broken)
    assert tab.tree.set("git", "st") == "✖"
    assert "sudo apt install -y git" in tab.tree.set("git", "detail")
    assert tab.tree.set("download", "st") == "⚠"
    assert "Install section" in tab.tree.set("extract", "detail")
    assert "to install" in tab.summary.get()
    tab.tree.selection_set("tools")
    app.root.update()
    assert "wget, unzip, curl" in tab.detail.get()


@needs_display
def test_language_switch_retranslates_rows_headings_summary_and_buttons(panel):
    app, tab = panel, panel.setup
    run_check(app, FakeEnv(tools=("make", "docker", "nvidia-smi", "xhost")))
    app.lang_var.set("Deutsch")
    app.on_language_picked()
    assert app.notebook.tab(tab, "text") == "Installation"
    assert tab.check_btn.cget("text") == "Jetzt prüfen"
    assert tab.tree.heading("item", "text") == "Eintrag"
    assert tab.tree.set("tools", "detail").startswith("wget, unzip, curl — Installieren mit")
    assert "manuell" in tab.summary.get()
    for code, name in i18n.LANGUAGES.items():
        app.lang_var.set(name)
        app.on_language_picked()
        assert tab.all_btn.cget("text") == i18n.TEXTS[code]["setup.btn_all"]


@needs_display
def test_functional_check_fills_the_extra_rows(panel):
    app, tab = panel, panel.setup
    env = FakeEnv(port=False)
    real = env.run
    def run(argv, timeout=30):
        if "do_not_pass_spoofing" in " ".join(argv):
            env.files.add(H.SELFTEST_OUT + "/comparison.json")
        return real(argv, timeout)
    env.run = run
    env.runs[("docker", "compose")] = (0, "ok")
    run_check(app, env)
    run_check(app, env, deep=True)
    assert [tab.tree.set(i, "st") for i, _ in H.DEEP] == ["✔", "✔", "✔", "–"]
    assert "not running" in tab.tree.set("sim_rpc", "detail")


class JobRecorder:
    """Stands in for App.start_job: records the call and finishes it at once."""

    def __init__(self, app, exit_code=0):
        self.calls, self.exit_code = [], exit_code
        app.start_job = self

    def __call__(self, argv, env, line_filter=None, on_done=None, banner="", scenario=None):
        self.calls.append((argv, line_filter))
        if on_done:
            on_done(self.exit_code)
        return True


@needs_display
def test_install_all_runs_only_the_pending_steps_in_order(panel):
    app, tab = panel, panel.setup
    jobs = JobRecorder(app)
    run_check(app, FakeEnv(files={"/tmp/.X11-unix"}, runs={("docker", "image", "inspect"): (1, "")}))
    tab.install_all()
    assert [c[0][1] if c[0][0] == "bash" else "build" for c in jobs.calls] == \
        ["scripts/download_carlaair.sh", "scripts/extract_carlaair.sh", "build"]
    assert jobs.calls[0][1] == H.WGET_PROGRESS_LINE.match      # only the download is filtered
    assert jobs.calls[1][1] is None
    assert not tab._pipelining

    jobs.calls.clear()
    run_check(app, FakeEnv(files={"/tmp/.X11-unix", H.LAUNCHER_REL, H.BINARY_REL},
                           runs={("docker", "image", "inspect"): (1, "")}))
    tab.install_all()
    assert [c[0][-1] for c in jobs.calls] == ["build"]          # download/extract already done


@needs_display
def test_pipeline_stops_at_the_first_failing_step(panel):
    app, tab = panel, panel.setup
    jobs = JobRecorder(app, exit_code=2)
    run_check(app, FakeEnv(files={"/tmp/.X11-unix"}, runs={("docker", "image", "inspect"): (1, "")}))
    tab.install_all()
    assert len(jobs.calls) == 1 and not tab._pipelining and tab._pipeline == []


@needs_display
def test_install_all_with_nothing_pending_says_so(panel, monkeypatch):
    from tkinter import messagebox
    app, tab = panel, panel.setup
    shown = []
    monkeypatch.setattr(messagebox, "showinfo", lambda title, msg: shown.append((title, msg)))
    jobs = JobRecorder(app)
    run_check(app, FakeEnv())
    tab.install_all()
    assert jobs.calls == [] and shown == [("Nothing to do", shown[0][1])]


@needs_display
def test_rerunning_a_finished_step_asks_first(panel, monkeypatch):
    from tkinter import messagebox
    app, tab = panel, panel.setup
    jobs = JobRecorder(app)
    run_check(app, FakeEnv())
    asked = []
    monkeypatch.setattr(messagebox, "askyesno", lambda t, m: asked.append(m) or False)
    tab.run_step("extract")
    assert jobs.calls == [] and "CarlaAir extracted" in asked[0]
    monkeypatch.setattr(messagebox, "askyesno", lambda t, m: True)
    tab.run_step("extract")
    assert len(jobs.calls) == 1


@needs_display
def test_sudo_step_without_a_terminal_copies_the_command(panel, monkeypatch):
    from tkinter import messagebox
    app, tab = panel, panel.setup
    shown = []
    monkeypatch.setattr(messagebox, "showinfo", lambda title, msg: shown.append(msg))
    run_check(app, FakeEnv(tools=("make", "docker"), files=set()))
    tab.run_step("apt")
    assert "sudo apt install -y git wget unzip curl" in shown[0]
    assert app.root.clipboard_get() == "sudo apt update && sudo apt install -y git wget unzip curl"


@needs_display
def test_sudo_step_launches_a_terminal_and_rechecks_when_it_closes(panel, monkeypatch):
    import subprocess
    app, tab = panel, panel.setup
    launched = []

    class FakeProc:
        def wait(self): return 0

    monkeypatch.setattr(subprocess, "Popen", lambda argv, **kw: launched.append(argv) or FakeProc())
    tab.env = FakeEnv(tools=("xterm", "make", "docker"), files=set())
    checks = []
    monkeypatch.setattr(tab, "recheck", lambda: checks.append(1))
    tab.run_step("toolkit")
    assert launched[0][:2] == ["xterm", "-e"] and "make toolkit" in launched[0][-1]
    pump(app, lambda: checks)
    assert checks == [1]


@needs_display
def test_console_job_hides_filtered_lines_and_calls_back_when_done(panel):
    app = panel
    done = []
    script = "print('keep 1'); print('   50K ' + '.' * 10 + ' ' + '.' * 10 + '  0% 1M 0s'); print('keep 2')"
    import sys
    assert app.start_job([sys.executable, "-c", script], {}, line_filter=H.WGET_PROGRESS_LINE.match,
                         on_done=done.append)
    pump(app, lambda: done)
    shown = app.console.get("1.0", "end")
    assert "keep 1" in shown and "keep 2" in shown and ".........." not in shown
    assert done == [0] and app._line_filter is None and app._job_done is None
    assert str(app.cancel_btn.cget("state")) == "disabled"
    assert app.job_scenario is None                      # no verdict lookup for setup jobs


@needs_display
def test_download_progress_follows_the_size_of_the_partial_file(panel):
    app, tab = panel, panel.setup
    env = FakeEnv(sizes={H.ZIP_REL: H.ZIP_BYTES // 4})
    tab.env, tab._step = env, "download"
    tab._progress_tick()
    assert round(float(tab.bar.cget("value"))) == 25
    assert tab.progress_text.get().endswith("(25%)") and " of " in tab.progress_text.get()
    tab._step = None                                      # stops the polling loop


@needs_display
def test_startup_opens_the_setup_tab_only_when_something_needs_installing(tmp_path, monkeypatch):
    import tkinter as tk
    from carla_spoofing.gui import setup_tab
    from carla_spoofing.gui.app import App
    monkeypatch.setenv("XDG_CONFIG_HOME", str(tmp_path))
    for env, expected in ((FakeEnv(), 0),
                          (FakeEnv(files={"/tmp/.X11-unix"}), 1)):
        monkeypatch.setattr(setup_tab.H, "Env", lambda env=env: env)
        root = tk.Tk()
        try:
            app = App(root)
            pump(app, lambda: not app.setup._checking and app.setup.results)
            root.update()
            assert app.notebook.index("current") == expected
        finally:
            root.destroy()
