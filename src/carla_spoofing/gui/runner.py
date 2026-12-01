"""Run one subprocess and stream its output. No Tk: results go onto a queue.

The queue carries ``("line", text)`` items followed by one ``("exit", code)``.
"""
from __future__ import annotations

import os
import queue
import signal
import subprocess
import threading
from typing import Dict, List, Optional

KILL_AFTER_S = 8.0


class Runner:
    def __init__(self, tag: str, out: "queue.Queue", cwd: str):
        self.tag = tag
        self.out = out
        self.cwd = cwd
        self._proc: Optional[subprocess.Popen] = None

    @property
    def running(self) -> bool:
        return self._proc is not None and self._proc.poll() is None

    def start(self, argv: List[str], env: Optional[Dict[str, str]] = None) -> None:
        if self.running:
            raise RuntimeError("já existe um processo em execução")
        full_env = dict(os.environ)
        full_env.update(env or {})
        # Own process group, so cancelling reaches docker compose's children.
        self._proc = subprocess.Popen(
            argv, cwd=self.cwd, env=full_env, stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT, text=True, errors="replace", bufsize=1,
            start_new_session=True)
        threading.Thread(target=self._pump, args=(self._proc,), daemon=True).start()

    def _pump(self, proc: subprocess.Popen) -> None:
        assert proc.stdout is not None
        for line in proc.stdout:
            self.out.put((self.tag, "line", line.rstrip("\n")))
        self.out.put((self.tag, "exit", proc.wait()))

    def cancel(self) -> None:
        """SIGINT the group (docker compose forwards it); SIGKILL if it lingers."""
        proc = self._proc
        if proc is None or proc.poll() is not None:
            return
        self._signal(proc, signal.SIGINT)

        def _escalate():
            try:
                proc.wait(KILL_AFTER_S)
            except subprocess.TimeoutExpired:
                self._signal(proc, signal.SIGKILL)

        threading.Thread(target=_escalate, daemon=True).start()

    @staticmethod
    def _signal(proc: subprocess.Popen, sig: int) -> None:
        try:
            os.killpg(os.getpgid(proc.pid), sig)
        except (ProcessLookupError, PermissionError):
            pass
