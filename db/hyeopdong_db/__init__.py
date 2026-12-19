"""협동1 블록 월드 DB (SQLite).

다른 코드는 이 패키지만 import 한다:
    from hyeopdong_db import connect, save_design, get_design
"""

from .connection import DEFAULT_DB_PATH, connect, db_path, migrate
from .designs import (
    DesignError,
    SaveResult,
    export_game_json,
    find_by_hash,
    get_design,
    list_designs,
    save_design,
    validate_game_json,
)
from .hashing import design_hash
from .orders import add_step_event, link_order_to_design, orders_for_design, step_events

__all__ = [
    'DEFAULT_DB_PATH', 'connect', 'db_path', 'migrate',
    'DesignError', 'SaveResult', 'save_design', 'get_design', 'list_designs', 'find_by_hash',
    'export_game_json', 'validate_game_json', 'design_hash',
    'link_order_to_design', 'orders_for_design', 'add_step_event', 'step_events',
]
