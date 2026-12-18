"""공유 월드 상태(`WorldState`) 단위 테스트 — mock_sil_design 결정 3 (L1, ROS 없음)."""
import threading

from robot_gateway.sim_world_state import BlockRef, WorldState


def test_block_ref_key_roundtrip():
    b = BlockRef("2x2", "red")
    assert b.key == "2x2/red"
    assert BlockRef.from_key("2x2/red") == b
    assert BlockRef.from_key("3x2/blue").key == "3x2/blue"
    assert str(b) == "2x2/red"


def test_lane_spawn_query_empty():
    ws = WorldState()
    assert ws.is_lane_empty("2x2/red") is True       # 없는 레인 = 빔
    assert ws.query_lane("2x2/red") == 0
    ws.spawn_lane("2x2/red", 3)
    assert ws.query_lane("2x2/red") == 3
    assert ws.is_lane_empty("2x2/red") is False
    ws.spawn_lane("2x2/red", 2)                       # 중복 보충 = 누적
    assert ws.query_lane("2x2/red") == 5


def test_set_lane_count_and_removal():
    ws = WorldState()
    ws.set_lane_count("2x2/red", 4)
    assert ws.query_lane("2x2/red") == 4
    ws.set_lane_count("2x2/red", 0)                   # 0 = 레인 제거
    assert ws.is_lane_empty("2x2/red") is True
    assert "2x2/red" not in ws.lane_keys()


def test_pick_block_decrements_and_holds():
    ws = WorldState()
    ws.spawn_lane("2x2/red", 2)
    blk = ws.pick_block("2x2/red")
    assert blk == BlockRef("2x2", "red")
    assert ws.query_lane("2x2/red") == 1              # 레인 감소
    assert ws.held == blk                             # 파지 설정
    blk2 = ws.pick_block("2x2/red")
    assert blk2 == blk
    assert ws.is_lane_empty("2x2/red") is True        # 2개 다 집음 → 레인 제거
    assert ws.pick_block("2x2/red") is None           # 빈 레인 = None (REFILL 신호)


def test_pick_block_empty_lane_returns_none():
    ws = WorldState()
    assert ws.pick_block("2x2/red") is None           # 처음부터 없는 레인
    assert ws.held is None


def test_place_block_moves_held_to_placed():
    ws = WorldState()
    ws.spawn_lane("3x2/blue", 1)
    ws.pick_block("3x2/blue")
    assert ws.held == BlockRef("3x2", "blue")
    placed = ws.place_block()
    assert placed == BlockRef("3x2", "blue")
    assert ws.held is None
    assert ws.placed == [BlockRef("3x2", "blue")]


def test_place_block_without_held_returns_none():
    ws = WorldState()
    assert ws.place_block() is None
    assert ws.placed == []


def test_full_lifecycle_snapshot():
    ws = WorldState()
    ws.spawn_lane("2x2/red", 2)
    ws.spawn_lane("3x2/blue", 1)
    ws.pick_block("2x2/red")
    ws.place_block()
    ws.pick_block("3x2/blue")
    snap = ws.snapshot()
    assert snap == {
        "lanes": {"2x2/red": 1},
        "held": "3x2/blue",
        "placed": ["2x2/red"],
        "active_lane": None,
    }


def test_reset_clears_state():
    ws = WorldState()
    ws.spawn_lane("2x2/red", 3)
    ws.pick_block("2x2/red")
    ws.reset()
    assert ws.snapshot() == {"lanes": {}, "held": None, "placed": [], "active_lane": None}


def test_active_lane_context():
    """게이트웨이 스킬이 pick 전 설정하는 현재 작업 레인 컨텍스트."""
    ws = WorldState()
    assert ws.active_lane is None
    ws.active_lane = "2x2/red"
    assert ws.active_lane == "2x2/red"
    assert ws.snapshot()["active_lane"] == "2x2/red"   # 스냅샷에 반영
    ws.active_lane = None
    assert ws.active_lane is None
    ws.active_lane = "3x2/blue"
    ws.reset()
    assert ws.active_lane is None                       # reset 시 초기화


def test_lane_keys_only_nonempty():
    ws = WorldState()
    ws.spawn_lane("2x2/red", 1)
    ws.spawn_lane("3x2/blue", 0)                      # 0은 키에 없어야 함
    ws.set_lane_count("2x2/red", 2)
    assert set(ws.lane_keys()) == {"2x2/red"}


def test_thread_safety_concurrent_pick():
    """동시 pick 시 레인 개수가 정확히 감소하는지 (lost update 방지)."""
    ws = WorldState()
    n_threads, per_thread = 8, 50
    ws.spawn_lane("2x2/red", n_threads * per_thread)
    errors = []

    def worker():
        try:
            for _ in range(per_thread):
                ws.pick_block("2x2/red")
        except Exception as e:                        # noqa: BLE001
            errors.append(e)

    threads = [threading.Thread(target=worker) for _ in range(n_threads)]
    for t in threads:
        t.start()
    for t in threads:
        t.join()
    assert not errors
    assert ws.query_lane("2x2/red") == 0              # 전부 집힘
    assert ws.held == BlockRef("2x2", "red")          # 마지막 파지 1개만 유지