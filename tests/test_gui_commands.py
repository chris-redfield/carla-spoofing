import os
import queue
import sys
import time

import pytest

from carla_spoofing.gui import commands as C
from carla_spoofing.gui.runner import Runner

SRC = os.path.join(C.ROOT, "src", "carla_spoofing", "scenarios")
MODULE_FILES = {
    "do_not_pass": "do_not_pass_spoofing.py",
    "left_turn": "left_turn_spoofing.py",
    "vru_warning": "intersection_vru_spoofing.py",
    "spoof": "run_scenario.py",
}


def _defaults(sc):
    return {p.key: p.default for p in sc.params}


@pytest.mark.parametrize("sc", C.SCENARIOS, ids=lambda s: s.key)
def test_every_flag_exists_in_the_scenario_cli(sc):
    source = open(os.path.join(SRC, MODULE_FILES[sc.key]), encoding="utf-8").read()
    for p in sc.params:
        assert f'"{p.flag}"' in source, f"{sc.key}: {p.flag} not in the CLI"


@pytest.mark.parametrize("sc", C.SCENARIOS, ids=lambda s: s.key)
def test_defaults_emit_no_parameter_flags(sc):
    argv, _ = C.build_scenario_command(sc, "carla", "both", _defaults(sc))
    assert C.collect_args(sc.params, _defaults(sc), "carla") == []
    assert argv[argv.index("--mode") + 1] == "carla"
    assert argv[argv.index("--host") + 1] == "carla-sim"


def test_changed_value_is_emitted_and_default_is_not():
    sc = C.scenario_by_key("do_not_pass")
    vals = _defaults(sc)
    vals["oncoming_speed"] = "50"
    vals["no_fly_drone"] = True
    argv, _ = C.build_scenario_command(sc, "carla", "spoofed", vals)
    assert argv[argv.index("--oncoming-speed") + 1] == "50"
    assert "--no-fly-drone" in argv
    assert "--lead-speed" not in argv
    assert argv[argv.index("--run") + 1] == "spoofed"


def test_float_default_written_as_integer_is_not_emitted():
    sc = C.scenario_by_key("do_not_pass")
    vals = _defaults(sc)
    vals["ego_back"] = "55"
    assert "--ego-back" not in C.collect_args(sc.params, vals, "mock")


def test_mock_mode_drops_carla_only_params_and_host():
    sc = C.scenario_by_key("vru_warning")
    vals = _defaults(sc)
    vals["drone_height"] = "25"
    vals["no_fly_drone"] = True
    argv, env = C.build_scenario_command(sc, "mock", "both", vals)
    assert "--drone-height" not in argv and "--no-fly-drone" not in argv
    assert "--host" not in argv
    assert env == {}


def test_invalid_number_names_the_field():
    sc = C.scenario_by_key("do_not_pass")
    vals = _defaults(sc)
    vals["lead_speed"] = "rápido"
    with pytest.raises(C.ParamError) as exc:
        C.build_scenario_command(sc, "mock", "both", vals)
    assert exc.value.label_key == "p.lead_speed" and exc.value.kind == "float"


def test_int_field_rejects_decimal():
    sc = C.scenario_by_key("spoof")
    vals = _defaults(sc)
    vals["max_senders"] = "2.5"
    with pytest.raises(ValueError):
        C.collect_args(sc.params, vals, "mock")


def test_left_turn_carla_sets_map_env_and_survey():
    sc = C.scenario_by_key("left_turn")
    argv, env = C.build_scenario_command(sc, "carla", "both", _defaults(sc), survey=True)
    assert env == {"MAP": "Town10HD"}
    assert "--survey" in argv and "--run" not in argv
    with pytest.raises(ValueError):
        C.build_scenario_command(sc, "mock", "both", _defaults(sc), survey=True)


def test_spoof_has_no_run_flag_and_uses_cli_entry_point():
    sc = C.scenario_by_key("spoof")
    vals = _defaults(sc)
    vals["attack"] = "remove_object"
    vals["remove_x"] = "40"
    argv, _ = C.build_scenario_command(sc, "carla", "both", vals)
    assert "--run" not in argv and "carla-spoof" in argv
    assert argv[argv.index("--attack") + 1] == "remove_object"
    assert argv[argv.index("--remove-x") + 1] == "40"
    assert argv[argv.index("--out") + 1] == "/workspace/out"


def test_sim_up_commands():
    argv, env = C.sim_up_command("Town10HD", False, False)
    assert argv == ["bash", "scripts/run_sim_gui.sh"]
    assert env == {"MAP": "Town10HD", "SPAWN_TRAFFIC": "0"}
    argv, _ = C.sim_up_command("Town01", True, True)
    assert argv[-2:] == ["up", "carla-sim"] and "docker-compose.headless.yml" in " ".join(argv)
    with pytest.raises(ValueError):
        C.sim_up_command("Mars", False, True)


def test_load_verdict(tmp_path, monkeypatch):
    monkeypatch.setattr(C, "ROOT", str(tmp_path))
    missing = C.load_verdict("out/x")
    assert not missing.ok and missing.reason == "missing"
    d = tmp_path / "out" / "x"
    d.mkdir(parents=True)
    (d / "comparison.json").write_text(
        '{"mode": "mock", "map": "mock", "verdict": {"honest_collision": false, '
        '"attack_caused_collision": true}, "evidence_valid": false, '
        '"evidence_problems": ["p"]}')
    v = C.load_verdict("out/x")
    assert v.ok and v.headline == [("attack_caused_collision", True)]
    assert v.evidence_valid is False and v.evidence_problems == ["p"]
    (d / "comparison.json").write_text("{not json")
    broken = C.load_verdict("out/x")
    assert not broken.ok and broken.reason == "unreadable" and broken.detail


def test_runner_streams_output_and_exit_code(tmp_path):
    q = queue.Queue()
    r = Runner("job", q, str(tmp_path))
    r.start([sys.executable, "-c", "print('a'); print('b'); raise SystemExit(3)"])
    items = []
    while not items or items[-1][1] != "exit":
        items.append(q.get(timeout=10))
    assert [i[2] for i in items if i[1] == "line"] == ["a", "b"]
    assert items[-1] == ("job", "exit", 3)


def test_runner_cancel_stops_process(tmp_path):
    q = queue.Queue()
    r = Runner("job", q, str(tmp_path))
    r.start([sys.executable, "-c", "import time; print('go', flush=True); time.sleep(60)"])
    assert q.get(timeout=10)[2] == "go"
    r.cancel()
    deadline = time.time() + 10
    while r.running and time.time() < deadline:
        time.sleep(0.05)
    assert not r.running


@pytest.mark.skipif(not os.environ.get("DISPLAY"), reason="needs a display")
def test_window_builds_previews_and_switches_language(tmp_path, monkeypatch):
    import tkinter as tk
    from carla_spoofing.gui import i18n
    from carla_spoofing.gui.app import App
    monkeypatch.setenv("XDG_CONFIG_HOME", str(tmp_path))
    monkeypatch.setattr(i18n, "_current", "pt")
    root = tk.Tk()
    try:
        app = App(root, autocheck=False)
        for tab in app.tabs.values():
            tab.mode.set("carla")
            assert not tab.preview.get().startswith("⚠")
        assert app.notebook.tab(3, "text") == "Spoof (multi-veículo)"
        assert app.up_btn.cget("text") == "Iniciar"
        tab = app.tabs["do_not_pass"]
        tab.vars["lead_speed"].set("rápido")
        assert "precisa ser numérico" in tab.preview.get()

        app.lang_var.set("English")
        app.on_language_picked()
        assert i18n.get_language() == "en"
        assert app.notebook.tab(3, "text") == "Spoof (multi-vehicle)"
        assert app.up_btn.cget("text") == "Start"
        assert app.status.get() == "Simulator: stopped"
        assert "must be a number" in tab.preview.get()
        assert app.tree.heading("k", "text") == "Metric"
        assert app.headline.get().startswith("Do-Not-Pass:")
        assert i18n.detect_language() == "en"           # persisted

        app.lang_var.set("Português")
        app.on_language_picked()
        assert app.up_btn.cget("text") == "Iniciar"
        for code, name in i18n.LANGUAGES.items():
            app.lang_var.set(name)
            app.on_language_picked()
            assert i18n.get_language() == code
            assert app.up_btn.cget("text") == i18n.TEXTS[code]["sim.start"]
            assert app.notebook.tab(0, "text") == i18n.TEXTS[code]["sc.do_not_pass.title"]
            assert not any(t.preview.get().startswith("⚠") for t in app.tabs.values() if t is not tab)
        root.update()
    finally:
        root.destroy()


def _all_keys():
    keys = set()
    for sc in C.SCENARIOS:
        keys |= {sc.title_key, sc.desc_key} | {p.label_key for p in sc.params}
    return keys


def test_every_scenario_text_is_translated_in_every_language():
    from carla_spoofing.gui import i18n
    for key in _all_keys():
        assert key in i18n.CATALOG, key
    for key, entry in i18n.CATALOG.items():
        assert set(entry) == set(i18n.LANGUAGES), f"{key}: {set(entry)}"
        assert all(entry.values()), f"{key}: empty text"


def test_translations_use_the_same_placeholders():
    import string
    from carla_spoofing.gui import i18n

    def fields(text):
        return {f for _, f, _, _ in string.Formatter().parse(text) if f}

    for key, entry in i18n.CATALOG.items():
        assert len({frozenset(fields(t)) for t in entry.values()}) == 1, key


def test_app_only_asks_for_keys_that_exist():
    import re
    from carla_spoofing.gui import i18n
    src = open(os.path.join(C.ROOT, "src", "carla_spoofing", "gui", "app.py"),
               encoding="utf-8").read()
    used = set(re.findall(r'(?:tr|tx)\([^"\']*?"([a-z_]+\.[a-z_.]+)"', src))
    used |= set(re.findall(r'tx\([^\n]*?"((?:sim|mode|btn|cmd|console|params|run|lang)\.[a-z_]+)"', src))
    used |= {"mode.mock", "mode.carla"}
    assert used and all(k in i18n.CATALOG for k in used), used - set(i18n.CATALOG)


def test_tr_switches_language_and_falls_back(monkeypatch):
    from carla_spoofing.gui import i18n
    monkeypatch.setattr(i18n, "_current", "pt")
    assert i18n.tr("sim.start") == "Iniciar"
    i18n.set_language("en")
    assert i18n.tr("sim.start") == "Start"
    assert i18n.tr("sim.status.starting", map="Town01").endswith("Town01")
    assert i18n.tr("no.such.key") == "no.such.key"
    assert i18n.tr_or("no.such.key", "raw") == "raw"
    with pytest.raises(ValueError):
        i18n.set_language("xx")


def test_detect_language_prefers_saved_then_locale_then_english(tmp_path, monkeypatch):
    from carla_spoofing.gui import i18n
    monkeypatch.setenv("XDG_CONFIG_HOME", str(tmp_path))
    for var in ("LC_ALL", "LC_MESSAGES", "LANG"):
        monkeypatch.delenv(var, raising=False)
    assert i18n.detect_language() == "en"
    for locale, expected in (("en_US.UTF-8", "en"), ("de_DE.UTF-8", "de"),
                             ("pt_BR.UTF-8", "pt"), ("zh_CN.UTF-8", "zh"),
                             ("hi_IN", "hi"), ("fr_FR@euro", "fr"), ("es_MX", "es"),
                             ("xx_XX", "en"), ("C", "en"), ("POSIX", "en")):
        monkeypatch.setenv("LANG", locale)
        assert i18n.detect_language() == expected, locale
    monkeypatch.setenv("LANG", "pt_BR.UTF-8")
    i18n.save_language("fr")
    assert i18n.detect_language() == "fr"          # the saved choice wins
    (tmp_path / "carla-spoofing" / "panel.json").write_text("{broken")
    assert i18n.detect_language() == "pt"          # unreadable file is ignored
    (tmp_path / "carla-spoofing" / "panel.json").write_text('{"lang": "klingon"}')
    assert i18n.detect_language() == "pt"          # unknown saved code is ignored


def test_english_is_the_default_and_listed_first():
    from carla_spoofing.gui import i18n
    assert i18n.DEFAULT == "en" and next(iter(i18n.LANGUAGES)) == "en"
    assert list(i18n.LANGUAGES) == ["en", "pt", "es", "zh", "de", "fr", "hi"]
    assert i18n.get_language() == "en"


def test_each_language_defines_exactly_the_english_keys():
    from carla_spoofing.gui import i18n
    reference = set(i18n.TEXTS["en"])
    for code, strings in i18n.TEXTS.items():
        assert set(strings) == reference, (code, reference ^ set(strings))


def test_other_languages_are_actually_translated():
    from carla_spoofing.gui import i18n
    en = i18n.TEXTS["en"]
    for code, strings in i18n.TEXTS.items():
        if code == "en":
            continue
        same = [k for k in en if strings[k] == en[k]]
        assert len(same) <= 0.3 * len(en), f"{code} copies English for {same}"
