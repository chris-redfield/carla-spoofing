"""Window layout arithmetic. No Tk: sizes in, sizes out, so it is testable.

The window below the simulator bar is split vertically into three sections
(tabs, latest result, console). Their heights are kept as fractions of the
available height, so resizing the window scales all of them together and a
divider the user drags just changes the fractions.
"""
from __future__ import annotations

from typing import Optional, Sequence, Tuple

SECTIONS = 3
DEFAULT_FRACTIONS: Tuple[float, ...] = (0.45, 0.34, 0.21)
MIN_PANE_PX = 110
MIN_FRACTION, MAX_FRACTION = 0.05, 0.90
DEFAULT_SIZE = (920, 1010)
MIN_SIZE = (760, 700)


def normalise(values: object) -> Optional[Tuple[float, ...]]:
    """Saved fractions if they make sense (sum to ~1), rescaled to sum to 1."""
    if not isinstance(values, (list, tuple)) or len(values) != SECTIONS:
        return None
    try:
        fractions = [float(v) for v in values]
    except (TypeError, ValueError):
        return None
    if any(not (MIN_FRACTION <= f <= MAX_FRACTION) for f in fractions):
        return None
    total = sum(fractions)
    if not 0.97 <= total <= 1.03:
        return None
    return tuple(f / total for f in fractions)


def sash_positions(total: int, fractions: Sequence[float],
                   min_px: int = MIN_PANE_PX) -> Tuple[int, ...]:
    """y of the two dividers for a pane area ``total`` px tall."""
    if total < SECTIONS * min_px:
        min_px = max(1, total // (SECTIONS * 2))
    first = round(fractions[0] * total)
    second = round((fractions[0] + fractions[1]) * total)
    first = max(min_px, min(first, total - 2 * min_px))
    second = max(first + min_px, min(second, total - min_px))
    return first, second


def fractions_from_sashes(total: int, ys: Sequence[int]) -> Tuple[float, ...]:
    """Inverse of sash_positions: where the dividers are -> section fractions."""
    first, second = ys[0] / total, ys[1] / total
    return first, second - first, 1.0 - second


def window_size(saved: object, screen_w: int, screen_h: int) -> Tuple[int, int]:
    """Saved size if valid, else the default; always fits the screen."""
    width, height = DEFAULT_SIZE
    if isinstance(saved, (list, tuple)) and len(saved) == 2:
        try:
            width, height = int(saved[0]), int(saved[1])
        except (TypeError, ValueError):
            width, height = DEFAULT_SIZE
    width = max(MIN_SIZE[0], min(width, screen_w))
    height = max(MIN_SIZE[1], min(height, screen_h - 60))
    return width, height


def wrap_to(label, container, margin: int = 24) -> None:
    """Keep a label's text wrapping at its container's width, as it is resized."""
    container.bind("<Configure>", lambda e: label.configure(
        wraplength=max(200, e.width - margin)), add="+")
