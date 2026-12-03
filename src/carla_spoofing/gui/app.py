"""Launcher window: configure a scenario, run it, read the verdict.

    python -m carla_spoofing.gui        (or: make panel)

It only builds and runs the same docker-compose commands the Makefile does; the
simulation code is untouched.
"""
from __future__ import annotations

import os
import queue
import shutil
import subprocess
import sys
import tkinter as tk
from tkinter import messagebox, ttk
from tkinter.scrolledtext import ScrolledText
from typing import Callable, Dict, List, Optional, Tuple

from . import commands as C
from . import i18n, layout, settings
from .i18n import tr
from .runner import Runner
from .selector import PageSelector
from .setup_tab import SetupTab

POLL_MS = 100
MAX_CONSOLE_LINES = 5000


def error_text(e: ValueError) -> str:
    if isinstance(e, C.ParamError):
        key = "err.integer" if e.kind == "int" else "err.number"
        return tr(key, label=tr(e.label_key), value=e.text)
    return str(e)


class ScenarioTab(ttk.Frame):
    def __init__(self, master, app: "App", scenario: C.Scenario):
        super().__init__(master, padding=(10, 6))
        self.app = app
        self.sc = scenario
        self.vars: Dict[str, tk.Variable] = {}
        self.mode = tk.StringVar(value="mock")
        self.run = tk.StringVar(value="both")
        self.preview = tk.StringVar()

        desc = app.tx(ttk.Label(self, justify="left"), scenario.desc_key)
        desc.grid(row=0, column=0, columnspan=4, sticky="w")
        layout.wrap_to(desc, self)

        opts = ttk.Frame(self)
        opts.grid(row=1, column=0, columnspan=4, sticky="w", pady=(4, 2))
        app.tx(ttk.Label(opts), "mode.label").pack(side="left")
        for m in ("mock", "carla"):
            app.tx(ttk.Radiobutton(opts, value=m, variable=self.mode),
                   f"mode.{m}").pack(side="left", padx=4)
        if scenario.has_run:
            app.tx(ttk.Label(opts), "run.label").pack(side="left")
            for r in C.RUNS:
                ttk.Radiobutton(opts, text=r, value=r, variable=self.run).pack(
                    side="left", padx=4)

        form = app.tx(ttk.LabelFrame(self, padding=(8, 4)), "params.frame")
        form.grid(row=2, column=0, columnspan=4, sticky="ew")
        self.entries: Dict[str, ttk.Widget] = {}
        numeric = [p for p in scenario.params if p.kind != "bool"]
        flags = [p for p in scenario.params if p.kind == "bool"]
        for i, p in enumerate(numeric):
            r, c = divmod(i, 2)
            app.tx(ttk.Label(form), p.label_key).grid(
                row=r, column=c * 2, sticky="w", padx=(0, 6), pady=1)
            default = "" if p.default is None else C._fmt(p.default)
            var = tk.StringVar(value=default)
            if p.kind == "choice":
                w = ttk.Combobox(form, textvariable=var, values=p.choices,
                                 state="readonly", width=16)
            else:
                w = ttk.Entry(form, textvariable=var, width=18)
            w.grid(row=r, column=c * 2 + 1, sticky="w", padx=(0, 24), pady=1)
            self.vars[p.key] = var
            self.entries[p.key] = w
            var.trace_add("write", lambda *_: self.refresh_preview())
        base = (len(numeric) + 1) // 2
        for j, p in enumerate(flags):
            var = tk.BooleanVar(value=bool(p.default))
            w = app.tx(ttk.Checkbutton(form, variable=var), p.label_key)
            w.grid(row=base + j // 2, column=(j % 2) * 2, columnspan=2, sticky="w",
                   pady=1)
            self.vars[p.key] = var
            self.entries[p.key] = w
            var.trace_add("write", lambda *_: self.refresh_preview())

        buttons = ttk.Frame(self)
        buttons.grid(row=3, column=0, columnspan=4, sticky="w", pady=5)
        self.run_btn = app.tx(ttk.Button(buttons, command=self.execute), "btn.run")
        self.run_btn.pack(side="left")
        if scenario.supports_survey:
            self.survey_btn = app.tx(
                ttk.Button(buttons, command=lambda: self.execute(survey=True)),
                "btn.survey")
            self.survey_btn.pack(side="left", padx=6)
        app.tx(ttk.Button(buttons, command=self.reset),
               "btn.reset").pack(side="left", padx=6)
        app.tx(ttk.Button(buttons, command=lambda: app.open_path(scenario.out_dir)),
               "btn.open").pack(side="left")

        app.tx(ttk.Label(self), "cmd.label").grid(row=4, column=0, sticky="w")
        preview = ttk.Label(self, textvariable=self.preview, justify="left",
                            foreground="#555")
        preview.grid(row=5, column=0, columnspan=4, sticky="w")
        layout.wrap_to(preview, self)

        self.mode.trace_add("write", lambda *_: self._on_mode())
        self.run.trace_add("write", lambda *_: self.refresh_preview())
        self._on_mode()

    def values(self) -> Dict[str, object]:
        return {k: v.get() for k, v in self.vars.items()}

    def reset(self) -> None:
        for p in self.sc.params:
            if p.kind == "bool":
                self.vars[p.key].set(bool(p.default))
            else:
                self.vars[p.key].set("" if p.default is None else C._fmt(p.default))

    def _on_mode(self) -> None:
        carla = self.mode.get() == "carla"
        for p in self.sc.params:
            if p.carla_only:
                self.entries[p.key].configure(state="normal" if carla else "disabled")
        if hasattr(self, "survey_btn"):
            self.survey_btn.configure(state="normal" if carla else "disabled")
        self.refresh_preview()

    def build(self, survey: bool = False):
        return C.build_scenario_command(self.sc, self.mode.get(), self.run.get(),
                                        self.values(), survey=survey)

    def refresh_preview(self) -> None:
        try:
            argv, env = self.build()
            self.preview.set(C.shell_preview(argv, env))
        except ValueError as e:
            self.preview.set(f"⚠ {error_text(e)}")

    def execute(self, survey: bool = False) -> None:
        try:
            argv, env = self.build(survey=survey)
        except ValueError as e:
            messagebox.showerror(tr("dlg.param_title"), error_text(e))
            return
        self.app.run_job(self.sc, self.mode.get(), argv, env, survey)


class App:
    def __init__(self, root: tk.Tk, autocheck: bool = True):
        self.root = root
        width, height = layout.window_size(
            settings.load().get("size"), root.winfo_screenwidth(), root.winfo_screenheight())
        root.geometry(f"{width}x{height}")
        root.minsize(*layout.MIN_SIZE)
        self.queue: "queue.Queue" = queue.Queue()
        self.job = Runner("job", self.queue, C.ROOT)
        self.sim = Runner("sim", self.queue, C.ROOT)
        self.aux = Runner("aux", self.queue, C.ROOT)
        self.sim_map = None          # map the simulator was started on from here
        self.job_scenario = None
        self._line_filter: Optional[Callable[[str], bool]] = None
        self._job_done: Optional[Callable[[int], None]] = None
        self.tabs: Dict[str, ScenarioTab] = {}
        self._bindings: List[Tuple[tk.Widget, str, str]] = []
        self._sim_state: Tuple = ("stopped",)

        self._build_strip()
        self.paned = tk.PanedWindow(root, orient="vertical", sashwidth=9,
                                    sashrelief="ridge", sashcursor="sb_v_double_arrow",
                                    opaqueresize=True, bd=0, showhandle=False)
        self.paned.pack(fill="both", expand=True, padx=8, pady=(0, 8))
        self.notebook = ttk.Notebook(self.paned)
        self.tests_page = ttk.Frame(self.notebook)
        self.notebook.add(self.tests_page)
        self._build_sim_bar(self.tests_page)
        self.pages = PageSelector(self.tests_page)
        self.pages.pack(fill="both", expand=True)
        for sc in C.SCENARIOS:
            tab = ScenarioTab(self.pages.body, self, sc)
            self.tabs[sc.key] = tab
            self.pages.add(tab)
        self.setup = SetupTab(self.notebook, self, autocheck)
        self.notebook.add(self.setup)

        self._build_results()
        self._build_console()
        self.pages.on_change = self.show_verdict
        for pane in (self.notebook, self.results_box, self.console_box):
            self.paned.add(pane, minsize=layout.MIN_PANE_PX, stretch="always")
        self._init_layout()
        root.protocol("WM_DELETE_WINDOW", self.on_close)
        self.apply_language()
        self.root.after(POLL_MS, self.poll)

    def _init_layout(self) -> None:
        self.fractions = (layout.normalise(settings.load().get("layout"))
                          or layout.DEFAULT_FRACTIONS)
        self._layout_height = 0
        self.paned.bind("<Configure>", self._on_paned_configure)
        self.paned.bind("<ButtonRelease-1>", self._on_sash_release)

    def _on_paned_configure(self, event) -> None:
        if event.widget is self.paned and event.height != self._layout_height:
            self._layout_height = event.height
            self.root.after_idle(self.apply_layout)

    def apply_layout(self) -> None:
        """Place the dividers so each section keeps its share of the height."""
        total = self.paned.winfo_height()
        if total < layout.SECTIONS * layout.MIN_PANE_PX:
            return
        for index, y in enumerate(layout.sash_positions(total, self.fractions)):
            try:
                self.paned.sash_place(index, 0, y)
            except tk.TclError:
                return

    def _on_sash_release(self, _event=None) -> None:
        """The user dragged a divider: remember the new proportions."""
        total = self.paned.winfo_height()
        if total <= 0:
            return
        ys = [self.paned.sash_coord(i)[1] for i in range(layout.SECTIONS - 1)]
        fractions = layout.normalise(layout.fractions_from_sashes(total, ys))
        if fractions:
            self.fractions = fractions
            settings.update(layout=[round(f, 4) for f in fractions])

    def reset_layout(self) -> None:
        self.fractions = layout.DEFAULT_FRACTIONS
        self.apply_layout()
        settings.update(layout=None, size=None)
        width, height = layout.window_size(None, self.root.winfo_screenwidth(),
                                           self.root.winfo_screenheight())
        self.root.geometry(f"{width}x{height}")

    def tx(self, widget, key: str, option: str = "text"):
        """Register a widget whose ``option`` shows tr(key); returns the widget."""
        self._bindings.append((widget, option, key))
        return widget

    def apply_language(self) -> None:
        self.root.title(tr("app.title"))
        for widget, option, key in self._bindings:
            widget.configure(**{option: tr(key)})
        for i, sc in enumerate(C.SCENARIOS):
            self.pages.set_label(i, tr(sc.title_key))
        self.notebook.tab(self.tests_page, text=tr("tab.tests"))
        self.notebook.tab(self.setup, text=tr("tab.setup"))
        self.setup.refresh_language()
        self.tree.heading("k", text=tr("result.col_metric"))
        self.tree.heading("v", text=tr("result.col_value"))
        self._render_status()
        for tab in self.tabs.values():
            tab.refresh_preview()
        self.show_verdict()

    def on_language_picked(self, _event=None) -> None:
        names = {name: code for code, name in i18n.LANGUAGES.items()}
        code = names.get(self.lang_var.get())
        if code and code != i18n.get_language():
            i18n.set_language(code)
            i18n.save_language(code)
            self.apply_language()

    def _render_status(self) -> None:
        state = self._sim_state
        if state[0] == "starting":
            self.status.set(tr("sim.status.starting", map=state[1]))
        else:
            self.status.set(tr("sim.status.stopped"))

    def _build_strip(self) -> None:
        strip = ttk.Frame(self.root)
        strip.pack(fill="x", padx=8, pady=(6, 0))
        self.lang_var = tk.StringVar(value=i18n.LANGUAGES[i18n.get_language()])
        picker = ttk.Combobox(strip, textvariable=self.lang_var, state="readonly",
                              values=list(i18n.LANGUAGES.values()), width=10)
        picker.pack(side="right")
        picker.bind("<<ComboboxSelected>>", self.on_language_picked)
        self.tx(ttk.Label(strip), "lang.label").pack(side="right", padx=(0, 4))
        self.tx(ttk.Button(strip, command=self.reset_layout),
                "layout.reset").pack(side="right", padx=(0, 14))
        self.status = tk.StringVar()
        ttk.Label(strip, textvariable=self.status).pack(side="left")
        self.tx(ttk.Label(strip, foreground="#777"), "layout.hint").pack(
            side="left", padx=(16, 0))

    def _build_sim_bar(self, parent) -> None:
        bar = self.tx(ttk.LabelFrame(parent, padding=6), "sim.frame")
        bar.pack(fill="x", pady=(4, 4))
        self.tx(ttk.Label(bar), "sim.map").pack(side="left")
        self.map_var = tk.StringVar(value="Town01")
        ttk.Combobox(bar, textvariable=self.map_var, values=C.MAPS, state="readonly",
                     width=10).pack(side="left", padx=4)
        self.headless = tk.BooleanVar(value=False)
        self.traffic = tk.BooleanVar(value=True)
        self.tx(ttk.Checkbutton(bar, variable=self.headless),
                "sim.headless").pack(side="left", padx=4)
        self.tx(ttk.Checkbutton(bar, variable=self.traffic),
                "sim.traffic").pack(side="left", padx=4)
        self.up_btn = self.tx(ttk.Button(bar, command=self.start_sim), "sim.start")
        self.up_btn.pack(side="left", padx=(12, 2))
        self.tx(ttk.Button(bar, command=self.stop_sim), "sim.stop").pack(
            side="left", padx=2)
        self.tx(ttk.Button(bar, command=lambda: self.run_aux(
            C.sim_logs_command(), {}, "aux.logs")), "sim.logs").pack(side="left", padx=2)
        self.tx(ttk.Button(bar, command=lambda: self.run_aux(
            C.doctor_command(), {}, "aux.doctor")), "sim.system").pack(side="left", padx=2)

    def _build_results(self) -> None:
        box = self.results_box = self.tx(ttk.LabelFrame(self.paned, padding=6),
                                         "result.frame")
        self.headline = tk.StringVar()
        self.headline_lbl = ttk.Label(box, textvariable=self.headline,
                                      font=("TkDefaultFont", 11, "bold"), justify="left")
        self.headline_lbl.pack(anchor="w")
        layout.wrap_to(self.headline_lbl, box)
        self.tree = ttk.Treeview(box, columns=("k", "v"), show="headings", height=4)
        self.tree.column("k", width=380)
        self.tree.column("v", width=120)
        scroll = ttk.Scrollbar(box, orient="vertical", command=self.tree.yview)
        self.tree.configure(yscrollcommand=scroll.set)
        scroll.pack(side="right", fill="y", pady=4)
        self.tree.pack(side="left", fill="both", expand=True, pady=4)
        self.tree.tag_configure("bad", foreground="#b00020")

    def _build_console(self) -> None:
        box = self.console_box = self.tx(ttk.LabelFrame(self.paned, padding=6),
                                         "console.frame")
        top = ttk.Frame(box)
        top.pack(fill="x")
        self.cancel_btn = self.tx(ttk.Button(top, command=self.job.cancel,
                                             state="disabled"), "console.cancel")
        self.cancel_btn.pack(side="left")
        self.tx(ttk.Button(top, command=self.clear_console),
                "console.clear").pack(side="left", padx=6)
        self.console = ScrolledText(box, state="disabled", wrap="none",
                                    font=("TkFixedFont", 9), height=6)
        self.console.pack(fill="both", expand=True, pady=(4, 0))
        self.console.tag_configure("sim", foreground="#1565c0")
        self.console.tag_configure("note", foreground="#2e7d32")
        self.console.tag_configure("err", foreground="#b00020")

    def log(self, text: str, tag: str = "") -> None:
        c = self.console
        c.configure(state="normal")
        c.insert("end", text + "\n", tag)
        extra = int(c.index("end-1c").split(".")[0]) - MAX_CONSOLE_LINES
        if extra > 0:
            c.delete("1.0", f"{extra + 1}.0")
        c.configure(state="disabled")
        c.see("end")

    def clear_console(self) -> None:
        self.console.configure(state="normal")
        self.console.delete("1.0", "end")
        self.console.configure(state="disabled")

    def poll(self) -> None:
        try:
            while True:
                tag, kind, payload = self.queue.get_nowait()
                if kind == "line":
                    if tag == "job" and self._line_filter and self._line_filter(payload):
                        continue
                    self.log(payload, "sim" if tag == "sim" else "")
                else:
                    self.on_exit(tag, payload)
        except queue.Empty:
            pass
        self.root.after(POLL_MS, self.poll)

    def on_exit(self, tag: str, code: int) -> None:
        if tag == "job":
            self.cancel_btn.configure(state="disabled")
            self.log(tr("console.job_done", code=code),
                     "note" if code == 0 else "err")
            if self.job_scenario is not None:
                self.show_verdict(self.job_scenario)
            done, self._job_done, self._line_filter = self._job_done, None, None
            if done:
                done(code)
        elif tag == "sim":
            self.sim_map = None
            self._sim_state = ("stopped",)
            self._render_status()
            self.log(tr("console.sim_done", code=code), "note")
        else:
            self.log(tr("console.aux_done", code=code), "note" if code == 0 else "err")

    def _check_docker(self) -> bool:
        if shutil.which("docker") is None:
            messagebox.showerror(tr("dlg.docker_title"), tr("dlg.docker_msg"))
            return False
        return True

    def _launch(self, runner: Runner, argv, env, banner: str) -> bool:
        if not self._check_docker():
            return False
        self.log("$ " + C.shell_preview(argv, env), "note")
        if banner:
            self.log(banner, "note")
        try:
            runner.start(argv, env)
        except (OSError, RuntimeError) as e:
            messagebox.showerror(tr("dlg.launch_title"), str(e))
            return False
        return True

    def run_job(self, sc: C.Scenario, mode: str, argv, env, survey: bool) -> None:
        if self.job.running:
            messagebox.showinfo(tr("dlg.busy_title"), tr("dlg.busy_msg"))
            return
        if (mode == "carla" and sc.sim_map and self.sim_map
                and self.sim_map != sc.sim_map):
            messagebox.showerror(
                tr("dlg.map_title"),
                tr("dlg.map_msg", scenario=tr(sc.title_key), need=sc.sim_map,
                   have=self.sim_map))
            return
        if mode == "carla" and not self.sim.running and self.sim_map is None:
            if not messagebox.askyesno(tr("dlg.sim_title"), tr("dlg.sim_unmanaged")):
                return
        self.start_job(argv, env, scenario=sc)

    def start_job(self, argv, env, line_filter=None, on_done=None, banner: str = "",
                  scenario: Optional[C.Scenario] = None) -> bool:
        """Run argv in the console. ``line_filter(line) -> True`` hides a line;
        ``on_done(exit_code)`` runs when it ends. One job at a time."""
        if self.job.running:
            messagebox.showinfo(tr("dlg.busy_title"), tr("dlg.busy_msg"))
            return False
        self.job_scenario = scenario
        self._line_filter, self._job_done = line_filter, on_done
        if not self._launch(self.job, argv, env, banner):
            self._line_filter = self._job_done = None
            return False
        self.cancel_btn.configure(state="normal")
        return True

    def run_aux(self, argv, env, title_key: str) -> None:
        if self.aux.running:
            self.aux.cancel()
        self._launch(self.aux, argv, env, f"[{tr(title_key)}]")

    def start_sim(self) -> None:
        if self.sim.running:
            messagebox.showinfo(tr("dlg.sim_title"), tr("dlg.sim_running"))
            return
        argv, env = C.sim_up_command(self.map_var.get(), self.headless.get(),
                                     self.traffic.get())
        if not self.headless.get() and not os.environ.get("DISPLAY"):
            env["DISPLAY"] = ":1"
        if self._launch(self.sim, argv, env, tr("sim.launching")):
            self.sim_map = self.map_var.get()
            self._sim_state = ("starting", self.sim_map)
            self._render_status()

    def stop_sim(self) -> None:
        self.sim_map = None
        self.run_aux(C.sim_down_command(), {}, "aux.down")

    def show_verdict(self, sc: C.Scenario = None) -> None:
        if sc is None:
            sc = C.SCENARIOS[self.pages.index("current")]
        v = C.load_verdict(sc.out_dir)
        self.tree.delete(*self.tree.get_children())
        if not v.ok:
            self.headline.set(tr(f"result.{v.reason}", detail=v.detail))
            self.headline_lbl.configure(foreground="#555")
            return
        bits = [f"{i18n.tr_or('verdict.' + k, k)}: {tr('yes') if val else tr('no')}"
                for k, val in v.headline]
        meta = f"[{v.mode} / {v.map}] {v.written_at}".strip()
        self.headline.set(f"{tr(sc.title_key)}: " + "; ".join(bits) + f"   {meta}")
        bad = any(val for _k, val in v.headline)
        self.headline_lbl.configure(foreground="#b00020" if bad else "#2e7d32")
        for k, val in v.rows:
            self.tree.insert("", "end", values=(k, val),
                             tags=("bad",) if val == "True" and
                             ("unsafe" in k or "collision" in k) and
                             k.startswith(("spoofed", "attack")) else ())
        if v.evidence_valid is False:
            self.tree.insert("", "end", values=("evidence_valid", "False"), tags=("bad",))
            for p in v.evidence_problems:
                self.log(tr("result.evidence_invalid", problem=p), "err")

    def open_path(self, rel: str) -> None:
        path = os.path.join(C.ROOT, rel)
        os.makedirs(path, exist_ok=True)
        opener = shutil.which("xdg-open")
        if opener is None:
            messagebox.showinfo(tr("dlg.results_title"), path)
            return
        subprocess.Popen([opener, path], stdout=subprocess.DEVNULL,
                         stderr=subprocess.DEVNULL, start_new_session=True)

    def on_close(self) -> None:
        if self.job.running:
            if not messagebox.askokcancel(tr("dlg.quit_title"), tr("dlg.quit_job")):
                return
            self.job.cancel()
        if self.sim.running:
            answer = messagebox.askyesnocancel(tr("dlg.sim_title"), tr("dlg.quit_sim"))
            if answer is None:
                return
            if answer:
                subprocess.Popen(C.sim_down_command(), cwd=C.ROOT,
                                 stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                                 start_new_session=True)
        settings.update(size=[self.root.winfo_width(), self.root.winfo_height()])
        self.root.destroy()


def main() -> int:
    i18n.set_language(i18n.detect_language())
    try:
        root = tk.Tk()
    except tk.TclError as e:
        print(tr("err.no_display", error=e), file=sys.stderr)
        return 1
    App(root)
    root.mainloop()
    return 0
