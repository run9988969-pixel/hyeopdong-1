// v3 S4: 로봇 셀 상태의 단일 해석기는 서버 `core/cell_state.py`로 이동했다.
// Hub.tick(send=True)가 SSE 페이로드에 `cell_state`(status/recovery/gates/fsm)를 싣고,
// 프론트(app.js·panels/manual/safety.js)는 이 출력만 소비한다.
//
// 이 파일은 **얇은 어댑터(옵션 A)**로 보존된다: `getCellState(s)`는 스냅샷의 `cell_state`를
// 반환하고, 서버 미연결·최초 렌더로 `cell_state`가 없을 때 `OFFLINE_CELL_STATE`로 폴백한다.
// (구 385줄 분류 로직 `deriveStatusModel`은 제거됨 — 회귀 시 git revert로 복원.)

export const OFFLINE_CELL_STATE = {
  status: {
    key: 'disconnected', level: 'lost', icon: '○',
    title: '로봇 연결 끊김',
    subtitle: '드라이버 신호가 들어오지 않습니다 — 브링업·네트워크 설정을 확인하세요.',
    banner: '○ 로봇과 연결되지 않음 — 브링업 및 네트워크 상태를 확인하세요',
    pill: '연결 끊김', can_jump_manual: false,
  },
  recovery: null,
  gates: {
    estop: { allowed: false },
    manual_motion: {
      allowed: false, allow_arm: false, allow_home: false, allow_grip_open_override: false,
      allow_direct_teach: false, allow_pc_mode: false, reason: '서버 연결 끊김',
    },
    process: { can_start_new: false, can_resume_paused: false, can_pause: false, reason: '서버 연결 끊김' },
  },
  fsm: {
    connected: false, state: 'OFFLINE', is_active: false, badge_class: 'offline',
    show_home_warn: false, show_pickup_card: false, intervention: 'none',
  },
};

// 스냅샷 `s`에서 cell_state를 추출. 없으면(서버 끊김/최초 렌더) 오프라인 폴백.
export function getCellState(s) {
  return s?.cell_state || OFFLINE_CELL_STATE;
}