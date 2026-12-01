import json
import os

import pytest

from carla_spoofing.gui import i18n, layout, settings


def test_default_fractions_sum_to_one_and_results_get_a_generous_share():
    assert abs(sum(layout.DEFAULT_FRACTIONS) - 1.0) < 1e-9
    assert layout.DEFAULT_FRACTIONS[1] >= 0.28          # the latest-result section


@pytest.mark.parametrize("values,expected_ok", [
    ((0.5, 0.3, 0.2), True), ([0.4, 0.4, 0.2], True), ((0.5, 0.3, 0.215), True),
    ((0.5, 0.3), False), ("abc", False), (None, False), ((0.5, 0.3, "x"), False),
    ((0.0, 0.5, 0.5), False), ((0.95, 0.03, 0.02), False), ((0.5, 0.5, 0.5), False),
])
def test_normalise_accepts_only_sensible_fractions(values, expected_ok):
    result = layout.normalise(values)
    assert (result is not None) == expected_ok
    if result:
        assert abs(sum(result) - 1.0) < 1e-9


@pytest.mark.parametrize("total", [350, 500, 880, 1400])
def test_sash_positions_scale_with_the_available_height(total):
    first, second = layout.sash_positions(total, (0.5, 0.3, 0.2))
    heights = (first, second - first, total - second)
    assert all(h >= min(layout.MIN_PANE_PX, total // 6) for h in heights)
    if total >= 880:
        assert [round(h / total, 2) for h in heights] == [0.5, 0.3, 0.2]


def test_sash_positions_keep_every_section_at_its_minimum_height():
    first, second = layout.sash_positions(600, (0.05, 0.05, 0.90))
    assert first == layout.MIN_PANE_PX and second - first == layout.MIN_PANE_PX
    first, second = layout.sash_positions(600, (0.9, 0.05, 0.05))
    assert 600 - second == layout.MIN_PANE_PX


def test_fractions_round_trip_through_sash_positions():
    fractions = (0.45, 0.33, 0.22)
    ys = layout.sash_positions(1000, fractions)
    back = layout.fractions_from_sashes(1000, ys)
    assert all(abs(a - b) < 0.002 for a, b in zip(back, fractions))


def test_window_size_defaults_clamps_to_the_screen_and_rejects_junk():
    assert layout.window_size(None, 1920, 1080) == layout.DEFAULT_SIZE
    assert layout.window_size([1200, 900], 1920, 1080) == (1200, 900)
    assert layout.window_size([5000, 5000], 1920, 1080) == (1920, 1020)
    assert layout.window_size([10, 10], 1920, 1080) == layout.MIN_SIZE
    assert layout.window_size(["a", "b"], 1920, 1080) == layout.DEFAULT_SIZE
    assert layout.window_size([1], 1920, 1080) == layout.DEFAULT_SIZE
    assert layout.window_size(None, 800, 600)[0] == 800              # tiny screens: no crash


def test_wrap_to_follows_the_container_width():
    class Label:
        wraplength = 0
        def configure(self, **kw): self.wraplength = kw["wraplength"]

    class Container:
        def bind(self, seq, fn, add=None): self.fn = fn

    label, box = Label(), Container()
    layout.wrap_to(label, box, margin=20)
    box.fn(type("E", (), {"width": 600}))
    assert label.wraplength == 580
    box.fn(type("E", (), {"width": 50}))
    assert label.wraplength == 200                       # never collapses to nothing


def test_settings_merge_keys_and_survive_bad_files(tmp_path, monkeypatch):
    monkeypatch.setenv("XDG_CONFIG_HOME", str(tmp_path))
    assert settings.load() == {}
    settings.update(lang="de")
    settings.update(layout=[0.5, 0.3, 0.2], size=[1000, 800])
    assert settings.load() == {"lang": "de", "layout": [0.5, 0.3, 0.2], "size": [1000, 800]}
    settings.update(layout=None)
    assert "layout" not in settings.load() and settings.load()["lang"] == "de"
    path = settings.config_path()
    open(path, "w").write("{broken")
    assert settings.load() == {}
    open(path, "w").write("[1, 2]")
    assert settings.load() == {}
    settings.update(lang="fr")                            # recovers by rewriting
    assert json.load(open(path)) == {"lang": "fr"}


def test_saving_the_language_does_not_erase_the_layout(tmp_path, monkeypatch):
    monkeypatch.setenv("XDG_CONFIG_HOME", str(tmp_path))
    settings.update(layout=[0.4, 0.4, 0.2])
    i18n.save_language("es")
    assert settings.load() == {"lang": "es", "layout": [0.4, 0.4, 0.2]}


needs_display = pytest.mark.skipif(not os.environ.get("DISPLAY"), reason="needs a display")


@pytest.fixture
def make_app(tmp_path, monkeypatch):
    import tkinter as tk
    from carla_spoofing.gui.app import App
    monkeypatch.setenv("XDG_CONFIG_HOME", str(tmp_path))
    monkeypatch.setattr(i18n, "_current", "en")
    roots = []

    def build(width=None, height=None):
        root = tk.Tk()
        roots.append(root)
        app = App(root, autocheck=False)
        if width:
            root.geometry(f"{width}x{height}")
        settle(app)
        return app

    yield build
    for root in roots:
        root.destroy()


def settle(app):
    for _ in range(6):
        app.root.update_idletasks()
        app.root.update()


def heights(app):
    return [pane.winfo_height() for pane in
            (app.notebook, app.results_box, app.console_box)]


@needs_display
def test_three_sections_start_with_a_roomy_results_area(make_app):
    app = make_app()
    assert [str(p) for p in app.paned.panes()] == [
        str(app.notebook), str(app.results_box), str(app.console_box)]
    tabs, results, console = heights(app)
    assert results >= 230 and console >= 150
    rows = app.tree.winfo_height() // 20
    assert rows >= 6                                      # the verdict fits without scrolling much
    assert abs(results / sum(heights(app)) - layout.DEFAULT_FRACTIONS[1]) < 0.03


@needs_display
def test_resizing_the_window_scales_all_sections_together(make_app):
    app = make_app(920, 780)
    bigger = min(980, app.root.winfo_screenheight() - 100)
    if bigger < 900:
        pytest.skip("screen too small to grow the window")
    before = heights(app)
    app.root.geometry(f"1200x{bigger}")
    settle(app)
    after = heights(app)
    assert sum(after) > sum(before) + (bigger - 780) * 0.8
    for b, a in zip(before, after):
        assert a > b                                      # everything grew
    shares = [h / sum(after) for h in after]
    assert all(abs(s - f) < 0.03 for s, f in zip(shares, layout.DEFAULT_FRACTIONS))
    app.root.geometry("920x720")
    settle(app)
    shrunk = heights(app)
    assert all(h >= 100 for h in shrunk)
    assert abs(shrunk[1] / sum(shrunk) - layout.DEFAULT_FRACTIONS[1]) < 0.04


@needs_display
def test_dragging_a_divider_changes_that_section_and_is_remembered(make_app):
    app = make_app()
    first_y = app.paned.sash_coord(0)[1]
    app.paned.sash_place(0, 0, first_y - 90)             # make the tabs section smaller
    app._on_sash_release()
    assert app.fractions[0] < layout.DEFAULT_FRACTIONS[0] - 0.05
    saved = settings.load()["layout"]
    assert abs(sum(saved) - 1.0) < 0.01 and saved[0] == pytest.approx(app.fractions[0], abs=1e-3)

    app.root.geometry("1100x900")                         # the user's proportions survive a resize
    settle(app)
    share = heights(app)[0] / sum(heights(app))
    assert abs(share - app.fractions[0]) < 0.03


@needs_display
def test_saved_layout_and_window_size_are_restored_next_time(make_app):
    first = make_app()
    first.paned.sash_place(1, 0, first.paned.sash_coord(1)[1] - 70)
    first._on_sash_release()
    wanted = first.fractions
    settings.update(size=[1111, 933])
    second = make_app()
    assert second.fractions == pytest.approx(wanted, abs=1e-3)
    assert (second.root.winfo_width(), second.root.winfo_height()) == (1111, 933)
    shares = [h / sum(heights(second)) for h in heights(second)]
    assert all(abs(s - f) < 0.03 for s, f in zip(shares, wanted))


@needs_display
def test_reset_layout_restores_default_proportions_and_size(make_app):
    app = make_app()
    app.paned.sash_place(0, 0, app.paned.sash_coord(0)[1] - 100)
    app._on_sash_release()
    settings.update(size=[1300, 800])
    app.reset_layout()
    settle(app)
    assert app.fractions == layout.DEFAULT_FRACTIONS
    assert "layout" not in settings.load() and "size" not in settings.load()
    assert abs(heights(app)[1] / sum(heights(app)) - layout.DEFAULT_FRACTIONS[1]) < 0.03


@needs_display
def test_a_corrupt_saved_layout_falls_back_to_the_default(make_app):
    settings.update(layout=[0.9, 0.9, 0.9], size="big")
    app = make_app()
    assert app.fractions == layout.DEFAULT_FRACTIONS


@needs_display
def test_reset_button_and_hint_are_translated(make_app):
    app = make_app()
    strip_texts = {w.cget("text") for w, o, k in app._bindings if k in ("layout.reset", "layout.hint")}
    assert strip_texts == {"Reset layout", "Drag the dividers between the sections to resize them."}
    app.lang_var.set("Deutsch")
    app.on_language_picked()
    assert {w.cget("text") for w, o, k in app._bindings if k == "layout.reset"} == {"Layout zurücksetzen"}
