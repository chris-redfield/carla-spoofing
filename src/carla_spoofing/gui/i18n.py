"""Panel translations: one module per language in ``locales/``.

Each module defines ``NAME`` (the language's own name, shown in the picker) and
``STRINGS`` (key -> text). English is the reference: ``locales/en.py`` lists every
key, and the tests require every other language to define exactly the same keys
with the same ``{placeholders}``. To add a language, create ``locales/<code>.py``
and append the code to ``ORDER``.

``tr(key, **fields)`` looks the key up in the current language, falls back to
English, then to the key itself, so a missing translation never breaks the UI.
The choice is remembered in the panel preferences (settings.py).
"""
from __future__ import annotations

import importlib
import os
from typing import Dict

from . import settings

ORDER = ("en", "pt", "es", "zh", "de", "fr", "hi")
DEFAULT = "en"

_modules = {code: importlib.import_module(f"{__package__}.locales.{code}")
            for code in ORDER}
LANGUAGES: Dict[str, str] = {code: m.NAME for code, m in _modules.items()}
TEXTS: Dict[str, Dict[str, str]] = {code: m.STRINGS for code, m in _modules.items()}
# key -> {language: text}, in English's key order.
CATALOG: Dict[str, Dict[str, str]] = {
    key: {code: strings[key] for code, strings in TEXTS.items() if key in strings}
    for key in TEXTS[DEFAULT]
}

_current = DEFAULT


def tr(key: str, **fields) -> str:
    entry = CATALOG.get(key)
    text = key if entry is None else (entry.get(_current) or entry.get("en") or key)
    return text.format(**fields) if fields else text


def tr_or(key: str, fallback: str) -> str:
    """tr(key), or ``fallback`` verbatim when the key has no translation."""
    return tr(key) if key in CATALOG else fallback


def get_language() -> str:
    return _current


def set_language(code: str) -> None:
    global _current
    if code not in LANGUAGES:
        raise ValueError(f"unknown language: {code}")
    _current = code


def detect_language() -> str:
    """Saved choice, else the system locale, else English."""
    code = settings.load().get("lang")
    if code in LANGUAGES:
        return code
    for var in ("LC_ALL", "LC_MESSAGES", "LANG"):
        value = os.environ.get(var, "")
        if value:
            code = value.split("_")[0].split(".")[0].lower()
            return code if code in LANGUAGES else DEFAULT
    return DEFAULT


def save_language(code: str) -> None:
    settings.update(lang=code)
