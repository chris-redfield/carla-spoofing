"""A drop-down that shows one page at a time (replaces ttk.Notebook)."""
from __future__ import annotations

import tkinter as tk
from tkinter import ttk
from typing import Callable, List, Optional, Union

Page = Union[int, tk.Widget]


class PageSelector(ttk.Frame):
    def __init__(self, master, on_change: Optional[Callable[[], None]] = None):
        super().__init__(master)
        self.on_change = on_change
        self._pages: List[tk.Widget] = []
        self._labels: List[str] = []
        self._choice = tk.IntVar(value=-1)
        self._text = tk.StringVar()
        self._bar = ttk.Frame(self)
        self._bar.grid(row=0, column=0, sticky="w", pady=(0, 4))
        self._combo = ttk.Combobox(self._bar, textvariable=self._text,
                                   state="readonly", width=28)
        self._combo.pack(side="left")
        self._combo.bind("<<ComboboxSelected>>", self._on_picked)
        self._body = ttk.Frame(self)
        self._body.grid(row=1, column=0, sticky="nsew")
        self._body.columnconfigure(0, weight=1)
        self._body.rowconfigure(0, weight=1)
        self.columnconfigure(0, weight=1)
        self.rowconfigure(1, weight=1)
        self._choice.trace_add("write", lambda *_: self._show())

    @property
    def body(self) -> ttk.Frame:
        """Parent to give the pages passed to add()."""
        return self._body

    def add(self, page: tk.Widget, text: str = "") -> None:
        index = len(self._pages)
        self._pages.append(page)
        self._labels.append(text)
        self._sync_combo()
        page.grid(row=0, column=0, sticky="nsew", in_=self._body)
        page.grid_remove()
        if index == 0:
            self._choice.set(0)

    def index(self, page: Union[str, tk.Widget] = "current") -> int:
        if page == "current":
            return self._choice.get()
        return self._pages.index(page)

    def select(self, page: Page) -> None:
        self._choice.set(page if isinstance(page, int) else self._pages.index(page))

    def label(self, page: Page) -> str:
        return self._labels[self._resolve(page)]

    def set_label(self, page: Page, text: str) -> None:
        self._labels[self._resolve(page)] = text
        self._sync_combo()

    def _resolve(self, page: Page) -> int:
        return page if isinstance(page, int) else self._pages.index(page)

    def _sync_combo(self) -> None:
        self._combo.configure(values=self._labels)
        chosen = self._choice.get()
        if 0 <= chosen < len(self._labels):
            self._text.set(self._labels[chosen])

    def _on_picked(self, _event=None) -> None:
        self._choice.set(self._combo.current())

    def _show(self) -> None:
        chosen = self._choice.get()
        self._sync_combo()
        for i, page in enumerate(self._pages):
            if i == chosen:
                page.grid()
            else:
                page.grid_remove()
        if self.on_change:
            self.on_change()
