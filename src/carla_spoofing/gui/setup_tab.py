"""The Setup tab: what is installed, what is missing, and buttons to fix it."""
from __future__ import annotations

import queue
import subprocess
import threading
import tkinter as tk
from tkinter import messagebox, ttk
from typing import Dict, List, Optional

from . import health as H
from . import layout
from .i18n import tr

POLL_MS = 150
PROGRESS_MS = 1000
SYMBOLS = {H.OK: "✔", H.WARN: "⚠", H.FAIL: "✖", H.SKIP: "–", "pending": "·"}
BUTTONS = (("apt", "setup.btn_apt"), ("toolkit", "setup.btn_toolkit"),
           ("download", "setup.btn_download"), ("extract", "setup.btn_extract"),
           ("build", "setup.btn_build"))


class SetupTab(ttk.Frame):
    def __init__(self, master, app, autocheck: bool = True):
        super().__init__(master, padding=10)
        self.app = app
        self.env = H.Env()
        self.queue: "queue.Queue" = queue.Queue()
        self.results: Dict[str, H.Result] = {}
        self.ids: List[str] = [i for i, _ in H.QUICK] + [i for i, _ in H.DEEP]
        self._checking = False
        self._autoselect = autocheck
        self._pipeline: List[str] = []
        self._pipelining = False
        self._step: Optional[str] = None
        self.summary = tk.StringVar()
        self.detail = tk.StringVar()
        self.progress_text = tk.StringVar()

        head = ttk.Frame(self)
        head.grid(row=0, column=0, sticky="ew")
        self.summary_lbl = ttk.Label(head, textvariable=self.summary,
                                     font=("TkDefaultFont", 11, "bold"))
        self.summary_lbl.pack(side="left")
        self.deep_btn = app.tx(ttk.Button(head, command=self.deep_check), "setup.btn_deep")
        self.deep_btn.pack(side="right")
        self.check_btn = app.tx(ttk.Button(head, command=self.recheck), "setup.btn_check")
        self.check_btn.pack(side="right", padx=6)

        box = ttk.Frame(self)
        box.grid(row=1, column=0, sticky="nsew", pady=6)
        self.tree = ttk.Treeview(box, columns=("st", "item", "detail"), show="headings",
                                 height=6, selectmode="browse")
        self.tree.column("st", width=40, anchor="center", stretch=False)
        self.tree.column("item", width=300)
        self.tree.column("detail", width=470)
        scroll = ttk.Scrollbar(box, orient="vertical", command=self.tree.yview)
        self.tree.configure(yscrollcommand=scroll.set)
        scroll.pack(side="right", fill="y")
        self.tree.pack(side="left", fill="both", expand=True)
        for tag, color in ((H.OK, "#2e7d32"), (H.WARN, "#b26a00"), (H.FAIL, "#b00020"),
                           (H.SKIP, "#777777"), ("pending", "#777777")):
            self.tree.tag_configure(tag, foreground=color)
        self.tree.bind("<<TreeviewSelect>>", lambda _e: self._show_detail())
        detail = ttk.Label(self, textvariable=self.detail, justify="left",
                           foreground="#555")
        detail.grid(row=2, column=0, sticky="w")
        layout.wrap_to(detail, self)

        frame = app.tx(ttk.LabelFrame(self, padding=6), "setup.install.frame")
        frame.grid(row=3, column=0, sticky="ew", pady=(8, 4))
        self.buttons: Dict[str, ttk.Button] = {}
        for i, (step, key) in enumerate(BUTTONS):
            b = app.tx(ttk.Button(frame, command=lambda s=step: self.run_step(s)), key)
            b.grid(row=i // 2, column=i % 2, sticky="ew", padx=3, pady=2)
            self.buttons[step] = b
        self.all_btn = app.tx(ttk.Button(frame, command=self.install_all), "setup.btn_all")
        self.all_btn.grid(row=2, column=1, sticky="ew", padx=3, pady=2)
        for c in range(2):
            frame.columnconfigure(c, weight=1, uniform="install")

        prog = ttk.Frame(self)
        prog.grid(row=4, column=0, sticky="ew")
        self.bar = ttk.Progressbar(prog, maximum=100, length=300)
        self.bar.pack(side="left")
        ttk.Label(prog, textvariable=self.progress_text).pack(side="left", padx=8)
        note = app.tx(ttk.Label(self, justify="left", foreground="#555"), "setup.note")
        note.grid(row=5, column=0, sticky="w", pady=(4, 0))
        layout.wrap_to(note, self)
        self.columnconfigure(0, weight=1)
        self.rowconfigure(1, weight=1)

        for check_id in self.ids:
            self.tree.insert("", "end", iid=check_id)
            self._render(check_id)
        self.refresh_language()
        self.after(POLL_MS, self._poll)
        if autocheck:
            self.recheck()

    # ---------------------------------------------------------------- rendering

    def refresh_language(self) -> None:
        self.tree.heading("st", text="")
        self.tree.heading("item", text=tr("setup.col_item"))
        self.tree.heading("detail", text=tr("setup.col_detail"))
        for check_id in self.ids:
            self._render(check_id)
        self._render_summary()
        self._show_detail()

    @staticmethod
    def detail_text(r: H.Result) -> str:
        hint = tr(r.hint_key, **dict(r.hint_fields)) if r.hint_key else ""
        if r.status == H.OK:
            return r.detail
        return f"{r.detail} — {hint}" if r.detail and hint else (hint or r.detail)

    def _render(self, check_id: str) -> None:
        r = self.results.get(check_id)
        status = r.status if r else "pending"
        self.tree.item(check_id, tags=(status,), values=(
            SYMBOLS[status], tr(f"chk.{check_id}.title"),
            self.detail_text(r) if r else ""))

    def _show_detail(self) -> None:
        sel = self.tree.selection()
        r = self.results.get(sel[0]) if sel else None
        self.detail.set(f"{tr(f'chk.{r.id}.title')}: {self.detail_text(r)}" if r else "")

    def _render_summary(self) -> None:
        if self._checking and not self.results:
            self.summary.set(tr("setup.summary.checking"))
            self.summary_lbl.configure(foreground="#555")
            return
        if not self.results:
            self.summary.set("")
            return
        s = H.summarize(list(self.results.values()))
        if not any(s.values()):
            self.summary.set(tr("setup.summary.ready"))
            self.summary_lbl.configure(foreground="#2e7d32")
        else:
            self.summary.set(tr("setup.summary.issues", **s))
            blocking = s["fails"] or s["pending"]
            self.summary_lbl.configure(foreground="#b00020" if blocking else "#b26a00")

    # ---------------------------------------------------------------- checks

    def _set_checking(self, busy: bool) -> None:
        self._checking = busy
        state = "disabled" if busy else "normal"
        self.check_btn.configure(state=state)
        self.deep_btn.configure(state=state)

    def recheck(self) -> None:
        if self._checking:
            return
        self._set_checking(True)
        self._render_summary()
        threading.Thread(target=self._work, args=(H.run_quick, "quick_done"),
                         daemon=True).start()

    def deep_check(self) -> None:
        if self._checking:
            return
        for check_id, _ in H.DEEP:
            self.results.pop(check_id, None)
            self._render(check_id)
        self._set_checking(True)
        self.summary.set(tr("setup.summary.testing"))
        self.summary_lbl.configure(foreground="#555")
        threading.Thread(target=self._work, args=(H.run_deep, "deep_done"),
                         daemon=True).start()

    def _work(self, runner, done_kind: str) -> None:
        try:
            runner(self.env, lambda r: self.queue.put(("result", r)))
        finally:
            self.queue.put((done_kind, None))

    def _poll(self) -> None:
        try:
            while True:
                kind, payload = self.queue.get_nowait()
                if kind == "result":
                    self.results[payload.id] = payload
                    self._render(payload.id)
                elif kind in ("quick_done", "deep_done"):
                    self._set_checking(False)
                    self._render_summary()
                    self._show_detail()
                    if kind == "quick_done" and self._autoselect:
                        self._autoselect = False
                        quick = [r for r in self.results.values()
                                 if r.id in dict(H.QUICK)]
                        if H.needs_attention(quick):
                            self.app.notebook.select(self)
                elif kind == "terminal_done":
                    self.recheck()
        except queue.Empty:
            pass
        self.after(POLL_MS, self._poll)

    # ---------------------------------------------------------------- install steps

    def _is_done(self, step_id: str) -> bool:
        r = self.results.get(H.STEPS[step_id].check_id)
        return r is not None and r.status == H.OK

    def run_step(self, step_id: str, from_pipeline: bool = False) -> bool:
        step = H.STEPS[step_id]
        if not from_pipeline and self._is_done(step_id):
            if not messagebox.askyesno(
                    tr("setup.dlg.already_title"),
                    tr("setup.dlg.already_msg",
                       item=tr(f"chk.{step.check_id}.title"))):
                return False
        if step.terminal:
            return self._run_in_terminal(step_id)
        return self._run_in_console(step_id)

    def _run_in_terminal(self, step_id: str) -> bool:
        command = H.step_command(step_id, self.env)
        argv = H.terminal_argv(self.env, command, tr("setup.press_enter"))
        if argv is None:
            self.clipboard_clear()
            self.clipboard_append(command)
            messagebox.showinfo(tr("setup.dlg.noterm_title"),
                                tr("setup.dlg.noterm_msg", command=command))
            return False
        self.app.log("$ " + command, "note")
        try:
            proc = subprocess.Popen(argv, cwd=self.env.root, start_new_session=True)
        except OSError as e:
            messagebox.showerror(tr("dlg.launch_title"), str(e))
            return False
        threading.Thread(target=lambda: (proc.wait(), self.queue.put(("terminal_done", None))),
                         daemon=True).start()
        return True

    def _run_in_console(self, step_id: str) -> bool:
        is_download = step_id == "download"
        started = self.app.start_job(
            H.step_argv(step_id), {},
            line_filter=H.WGET_PROGRESS_LINE.match if is_download else None,
            on_done=lambda code, s=step_id: self._step_done(s, code),
            banner=f"[{tr('chk.' + H.STEPS[step_id].check_id + '.title')}]")
        if not started:
            return False
        self._step = step_id
        if is_download:
            self.bar.configure(mode="determinate")
            self._progress_tick()
        else:
            self.bar.configure(mode="indeterminate")
            self.bar.start(12)
            self.progress_text.set(tr("setup.running"))
        return True

    def _progress_tick(self) -> None:
        if self._step != "download":
            return
        size = max(self.env.size(H.ZIP_REL), 0)
        pct = min(100.0, size * 100.0 / H.ZIP_BYTES)
        self.bar.configure(value=pct)
        self.progress_text.set(tr("setup.progress.download", done=H.human_bytes(size),
                                  total=H.human_bytes(H.ZIP_BYTES), pct=f"{pct:.0f}"))
        self.after(PROGRESS_MS, self._progress_tick)

    def _step_done(self, step_id: str, code: int) -> None:
        self._step = None
        self.bar.stop()
        self.bar.configure(mode="determinate", value=0)
        self.progress_text.set("")
        self.recheck()
        if not self._pipelining:
            return
        if code != 0:
            self.app.log(tr("setup.pipeline.stopped",
                            step=tr("chk." + H.STEPS[step_id].check_id + ".title")), "err")
            self._stop_pipeline()
            return
        self._next_in_pipeline()

    def install_all(self) -> None:
        todo = [s for s in H.PIPELINE if not self.results or not self._is_done(s)]
        if not todo:
            messagebox.showinfo(tr("setup.dlg.nothing_title"), tr("setup.dlg.nothing_msg"))
            return
        self._pipeline, self._pipelining = todo, True
        self._next_in_pipeline()

    def _next_in_pipeline(self) -> None:
        if not self._pipeline:
            self.app.log(tr("setup.pipeline.done"), "note")
            self._stop_pipeline()
            return
        step = self._pipeline.pop(0)
        if not self.run_step(step, from_pipeline=True):
            self._stop_pipeline()

    def _stop_pipeline(self) -> None:
        self._pipeline, self._pipelining = [], False
