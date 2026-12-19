"""id 와 시각 문자열 (state_db.py 와 같은 형식)."""

from __future__ import annotations

import uuid
from datetime import datetime, timezone


def utc_now() -> str:
    """'2026-12-16T03:45:12.123456Z' (UTC, 마이크로초)."""
    return datetime.now(timezone.utc).strftime('%Y-%m-%dT%H:%M:%S.%fZ')


def new_id(prefix: str) -> str:
    """'DSN-20261216-034512-ab12cd' 처럼 접두어-UTC시각-16진수 6자리."""
    stamp = datetime.now(timezone.utc).strftime('%Y%m%d-%H%M%S')
    return f'{prefix}-{stamp}-{uuid.uuid4().hex[:6]}'
