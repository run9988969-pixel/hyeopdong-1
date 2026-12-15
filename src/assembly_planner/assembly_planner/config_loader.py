"""Config loader for assembly_rules.json with (path, mtime) caching and auto-reload."""

from __future__ import annotations

import copy
import json
import os
from pathlib import Path
from typing import Any

# Cache maps resolved path string -> (mtime_ns, parsed_dict)
_CACHE: dict[str, tuple[int, dict[str, Any]]] = {}


def get_rules_path(path: str | Path | None = None) -> Path:
    """Locate config/assembly_rules.json automatically if path is not given."""
    if path is not None:
        p = Path(path).expanduser().resolve()
        if not p.is_file():
            raise FileNotFoundError(f'assembly_rules.json not found: {p}')
        return p

    env_path = os.environ.get('ASSEMBLY_RULES_PATH')
    if env_path:
        p = Path(env_path).expanduser().resolve()
        if p.is_file():
            return p

    search_roots = [Path(__file__).resolve().parent, Path.cwd().resolve()]
    seen: set[Path] = set()
    for start in search_roots:
        for parent in (start, *start.parents):
            if parent in seen:
                continue
            seen.add(parent)
            candidate = parent / 'config' / 'assembly_rules.json'
            if candidate.is_file():
                return candidate.resolve()

    raise FileNotFoundError(
        'Could not auto-locate config/assembly_rules.json from package or cwd'
    )


def load_rules(path: str | Path | None = None) -> dict[str, Any]:
    """Load assembly_rules.json with (path, mtime) cache and automatic reload on mtime change."""
    resolved = get_rules_path(path)
    key = str(resolved)
    mtime_ns = resolved.stat().st_mtime_ns

    cached = _CACHE.get(key)
    if cached is not None and cached[0] == mtime_ns:
        return copy.deepcopy(cached[1])

    with resolved.open('r', encoding='utf-8') as f:
        data = json.load(f)

    _CACHE[key] = (mtime_ns, data)
    return copy.deepcopy(data)


def clear_cache() -> None:
    """Clear the rules cache (mainly for testing)."""
    _CACHE.clear()
