// 로봇 상태(PackML · DsrState · 모드) 단일 분류기 및 상황별 복구 스텝 정의.
// app.js(3D 뷰어·상단 배너)와 panels/manual/safety.js(대표 상태 카드·복구 스텝퍼)가 공용한다.

export function deriveStatusModel({
  connected = false,
  demo = false,
  dsrState = null,
  robotMode = null,
  estopLatched = false,
  estopReason = '',
  driverUnresponsive = false,
  opMode = 'manual',
  packmlState = 'IDLE',
  safeHomeOk = true,
  writable = false,
  moving = false,
} = {}) {
  const isDisconnected = !connected && !demo;

  // 1) 연결 끊김
  if (isDisconnected) {
    return {
      key: 'disconnected',
      level: 'lost',
      icon: '○',
      title: '로봇 연결 끊김',
      subtitle: '드라이버 신호가 들어오지 않습니다 — 브링업·네트워크 설정을 확인하세요.',
      banner: '○ 로봇과 연결되지 않음 — 브링업 및 네트워크 상태를 확인하세요',
      pill: '연결 끊김',
      recovery: null,
    };
  }

  // 1.5) 토픽은 수신 중이지만 드라이버 서비스(GetRobotState) 응답 없음
  if (connected && !demo && dsrState === null && !estopLatched && packmlState === 'IDLE') {
    return {
      key: 'driver_waiting',
      level: 'warn',
      icon: '▲',
      title: '드라이버 응답 대기 (상태 확인 중)',
      subtitle: '관절 토픽은 수신 중이지만 dsr_controller2 서비스 응답이 아직 없습니다.',
      banner: '▲ 드라이버(dsr_controller2) 서비스 응답 대기 중 — 브링업·제어기 상태를 확인하세요',
      pill: '상태 확인 중',
      recovery: null,
    };
  }

  // 2) 물리 E-STOP 버튼 눌림 (DsrState=6)
  if (dsrState === 6) {
    return {
      key: 'hw_estop',
      level: 'stop',
      icon: '■',
      title: '물리 비상정지 버튼 눌림 (EMERGENCY_STOP)',
      subtitle: '제어박스 또는 티칭펜던트의 빨간 비상정지 버튼을 먼저 시계방향으로 돌려 해제하세요.',
      banner: '■ 물리 E-STOP 버튼 눌림 — 제어박스/TP 빨간 버튼을 먼저 돌려 해제하세요',
      pill: '물리 E-STOP',
      recovery: {
        kind: 'hw_estop',
        heading: '물리 비상정지 복구 순서',
        needControlNote: !writable,
        steps: [
          { state: 'now', text: '현장 제어박스·TP의 빨간 비상정지 버튼을 시계방향으로 돌려 해제 (자동 감지됨)' },
          { state: 'next', text: '해제 후 아래 [안전정지·서보 리셋] 버튼 클릭' },
          { state: 'next', text: '서보 복구 후 [✓ 복구 종료 (IDLE)] 클릭' },
        ],
        buttons: ['reset'],
        primaryBtn: null,
      },
    };
  }

  // 3) 한계 위반 안전정지 (SAFE_STOP2=9 / SAFE_OFF2=10)
  if (dsrState === 9 || dsrState === 10) {
    const label = dsrState === 9 ? 'SAFE_STOP2(9)' : 'SAFE_OFF2(10)';
    return {
      key: 'limit_stop',
      level: 'stop',
      icon: '■',
      title: `관절·영역 한계 위반 정지 (${label})`,
      subtitle: '리셋으로 복구 모드(RECOVERY)에 진입한 뒤, 수동 조그로 한계 영역에서 벗어나야 합니다.',
      banner: `■ 한계 위반 정지 (${label}) — [안전정지·서보 리셋] 후 탈출 조그 필요`,
      pill: '한계 위반 정지',
      recovery: {
        kind: 'limit_stop',
        heading: '한계 위반 복구 순서 (3단계)',
        needControlNote: !writable,
        steps: [
          { state: 'now', text: '주변 간섭을 확인한 뒤 [안전정지·서보 리셋] 클릭 → 복구 모드(RECOVERY) 진입' },
          { state: 'next', text: '아래 조그 또는 [+50mm 수직 후퇴]로 한계 영역 안쪽으로 탈출' },
          { state: 'next', text: '탈출 완료 후 [✓ 복구 종료 (IDLE)] 클릭' },
        ],
        buttons: ['reset'],
        primaryBtn: 'reset',
      },
    };
  }

  // 4) 서보 전원 꺼짐 (SAFE_OFF=3)
  if (dsrState === 3) {
    return {
      key: 'servo_off',
      level: 'stop',
      icon: '⚡',
      title: '서보 전원 차단됨 (SAFE_OFF)',
      subtitle: '모터 전원이 꺼져 모든 이동이 거부됩니다 — 장애물 제거 후 서보를 다시 켜세요.',
      banner: '⚡ 서보 차단 상태 (SAFE_OFF) — 원인 해결 후 [안전정지·서보 리셋] 필요',
      pill: '서보 OFF',
      recovery: {
        kind: 'servo_off',
        heading: '서보 차단 복구 순서 (3단계)',
        needControlNote: !writable,
        steps: [
          { state: 'now', text: '주변 위험·외부 스크립트를 정리한 뒤 [안전정지·서보 리셋] 클릭 (서보 ON)' },
          { state: 'next', text: '필요 시 [+50mm 수직 후퇴] 또는 [⌂ 안전 홈 복귀]로 안전 자세 확보' },
          { state: 'next', text: '[✓ 복구 종료 (IDLE)] 클릭해 정상 대기 복귀' },
        ],
        buttons: ['reset'],
        primaryBtn: 'reset',
      },
    };
  }

  // 5) 충돌·외력 안전정지 (SAFE_STOP=5)
  if (dsrState === 5) {
    return {
      key: 'safe_stop',
      level: 'stop',
      icon: '■',
      title: '충돌·외력 안전정지 (SAFE_STOP)',
      subtitle: '충돌이나 외력 초과로 제어기가 정지했습니다 — 장애물을 제거한 뒤 리셋하세요.',
      banner: '■ 충돌·외력 안전정지 (SAFE_STOP) — 장애물 제거 후 [안전정지·서보 리셋] 필요',
      pill: '안전정지',
      recovery: {
        kind: 'safe_stop',
        heading: '충돌 안전정지 복구 순서 (3단계)',
        needControlNote: !writable,
        steps: [
          { state: 'now', text: '로봇 주변 장애물·끼임을 제거한 뒤 [안전정지·서보 리셋] 클릭' },
          { state: 'next', text: '필요 시 [+50mm 수직 후퇴] 또는 [⌂ 안전 홈 복귀]로 자세 정리' },
          { state: 'next', text: '[✓ 복구 종료 (IDLE)] 클릭해 정상 대기 복귀' },
        ],
        buttons: ['reset'],
        primaryBtn: 'reset',
      },
    };
  }

  // 6) 리셋 진행 중 (CLEARING)
  if (packmlState === 'CLEARING') {
    return {
      key: 'clearing',
      level: 'warn',
      icon: '▲',
      title: '안전 복구 리셋 진행 중 (CLEARING)',
      subtitle: '제어기가 서보를 켜고 상태를 전환하는 중입니다. 잠시만 기다려주세요.',
      banner: '▲ 안전정지·서보 리셋 진행 중 (CLEARING)...',
      pill: '리셋 중',
      recovery: {
        kind: 'clearing',
        heading: '안전 복구 진행 중',
        needControlNote: false,
        steps: [
          { state: 'now', text: '제어기 상태 전환(STANDBY/RECOVERY) 응답 대기 중...' },
        ],
        buttons: [],
        primaryBtn: null,
      },
    };
  }

  // 7) 안전 알람 직후 또는 드라이버 무응답 상태에서의 ABORTED 래치 (SW 해제 불가)
  if ((estopLatched || packmlState === 'ABORTED' || packmlState === 'ABORTING') && (driverUnresponsive || (dsrState === null && !demo))) {
    const why = estopReason ? ` (${estopReason})` : '';
    return {
      key: 'alarm_unresponsive',
      level: 'stop',
      icon: '■',
      title: '안전 알람 · 드라이버 응답 없음 (ABORTED)',
      subtitle: `드라이버 상태를 확인할 수 없어 SW 해제가 차단되었습니다${why} — TP·메인 PC 브링업을 확인하세요.`,
      banner: `■ 안전 알람 · 드라이버 무응답${why} — TP/브링업 확인 후 [안전정지·서보 리셋] 필요`,
      pill: '알람 · 무응답',
      recovery: {
        kind: 'alarm_unresponsive',
        heading: '안전 알람 · 드라이버 무응답 조치 순서',
        needControlNote: !writable,
        steps: [
          { state: 'now', text: '제어기·티칭펜던트(TP)의 빨간 불 및 알람 코드(예: 인버터·엔코더 오류)를 확인하세요' },
          { state: 'next', text: '원인 해결 후 아래 [안전정지·서보 리셋]을 시도하세요 (타임아웃 시 메인 PC 브링업 재시작 필요)' },
          { state: 'next', text: '드라이버가 정상 응답하면 [✓ 복구 종료 (IDLE)]로 복귀' },
        ],
        buttons: ['reset'],
        primaryBtn: 'reset',
      },
    };
  }

  // 7.5) 소프트웨어 E-STOP 잠금 (ABORTED / ABORTING, 드라이버는 정상)
  if (estopLatched || packmlState === 'ABORTED' || packmlState === 'ABORTING') {
    const why = estopReason ? ` (${estopReason})` : '';
    const drvReady = dsrState === 1;
    return {
      key: 'sw_estop',
      level: 'stop',
      icon: '■',
      title: drvReady ? '비상정지 잠금 중 (드라이버 STANDBY 복귀됨)' : '비상정지(E-STOP) 잠금 중',
      subtitle: drvReady
        ? `로봇 드라이버는 대기(STANDBY)로 복귀했습니다. 아비터 안전 잠금만 남아 있습니다${why} — [비상정지 해제]를 누르면 즉시 복귀합니다.`
        : `서보 ON 상태로 즉시 급정지되었습니다${why} — 원인 확인 후 잠금을 해제하세요.`,
      banner: drvReady
        ? `■ 드라이버 정상(STANDBY) · 아비터 잠금 유지 중${why} — [비상정지 해제] 클릭 시 즉시 복귀`
        : `■ 비상정지(E-STOP) 잠금 중${why} — 원인 확인 후 [비상정지 해제] 필요`,
      pill: drvReady ? '잠금 해제 대기' : 'E-STOP 잠금',
      recovery: {
        kind: 'sw_estop',
        heading: '비상정지 잠금 해제 순서',
        needControlNote: !writable,
        steps: [
          { state: 'done', text: drvReady ? '드라이버 STANDBY(1) 복귀 확인됨 (아비터 안전 잠금만 유지 중)' : '서보 ON 유지 급정지 완료 (후속 모션·자동 공정 차단됨)' },
          { state: 'now', text: '정지 원인을 확인한 뒤 아래 [비상정지 해제] 클릭' },
          { state: 'next', text: '해제 직후 [+50mm 수직 후퇴] · 조그로 즉시 복구 가능' },
        ],
        buttons: ['clear_estop'],
        primaryBtn: 'clear_estop',
      },
    };
  }

  // 8) 제어기 한계 탈출 모드 (DsrState=8 RECOVERY)
  if (dsrState === 8) {
    return {
      key: 'dsr_recovery',
      level: 'warn',
      icon: '▲',
      title: '한계 탈출 복구 모드 (RECOVERY)',
      subtitle: '조그와 +50mm 수직 후퇴만 허용됩니다 — 한계 영역을 벗어난 뒤 복구를 종료하세요.',
      banner: '▲ 제어기 복구 모드 (RECOVERY) — 조그/후퇴로 한계 영역 탈출 후 [✓ 복구 종료] 클릭',
      pill: '탈출 복구 중',
      recovery: {
        kind: 'dsr_recovery',
        heading: '한계 영역 탈출 순서',
        needControlNote: !writable,
        steps: [
          { state: 'done', text: '안전정지 리셋 및 RECOVERY(8) 진입 완료' },
          { state: 'now', text: '[수동 제어 활성화] 체크 후 아래 조그 · [+50mm 수직 후퇴]로 한계 영역 탈출 (홈/자동 잠김)' },
          { state: 'next', text: '안전 영역으로 돌아오면 아래 [✓ 복구 종료 (IDLE)] 클릭' },
        ],
        buttons: ['exit_recovery'],
        primaryBtn: 'exit_recovery',
      },
    };
  }

  // 9) PackML 수동 복구 상태 (MANUAL_RECOVERY)
  if (packmlState === 'MANUAL_RECOVERY') {
    return {
      key: 'manual_recovery',
      level: 'warn',
      icon: '▲',
      title: '수동 복구 작업 중 (MANUAL_RECOVERY)',
      subtitle: safeHomeOk
        ? '안전 자세가 확인되었습니다 — [✓ 복구 종료 (IDLE)]를 눌러 정상 대기로 돌아가세요.'
        : '필요 시 수직 후퇴·안전 홈 복귀로 자세를 정리한 뒤 [✓ 복구 종료 (IDLE)]를 누르세요.',
      banner: '▲ 수동 복구 중 (MANUAL_RECOVERY) — 자세 정리 후 [✓ 복구 종료 (IDLE)] 클릭',
      pill: '수동 복구 중',
      recovery: {
        kind: 'manual_recovery',
        heading: '수동 복구 마무리 순서',
        needControlNote: !writable,
        steps: [
          { state: 'done', text: '제어기 리셋 완료 (서보 ON · STANDBY)' },
          {
            state: safeHomeOk ? 'done' : 'now',
            text: safeHomeOk
              ? '기준 홈 자세 확인됨 (safe_home_ok)'
              : '필요 시 [수동 제어 활성화] 후 [+50mm 수직 후퇴] · [⌂ 안전 홈 복귀] 실행',
          },
          {
            state: safeHomeOk ? 'now' : 'next',
            text: '정리가 끝났으면 아래 [✓ 복구 종료 (IDLE)] 클릭해 정상 대기 복귀',
          },
        ],
        buttons: ['exit_recovery'],
        primaryBtn: 'exit_recovery',
      },
    };
  }

  // 10) 자동 공정 일시정지 (HELD)
  if (packmlState === 'HELD') {
    return {
      key: 'held',
      level: 'warn',
      icon: '▲',
      title: '자동 공정 일시정지 (HELD)',
      subtitle: '감속 정지 및 힘제어 해제 상태입니다 — 공정 재개(RESUME) 또는 수동 복구 전환이 가능합니다.',
      banner: '▲ 자동 공정 일시정지 (HELD) — 재개 또는 종료 대기 중',
      pill: '일시정지 (HELD)',
      recovery: {
        kind: 'held',
        heading: '자동 공정 일시정지 상태',
        needControlNote: false,
        steps: [
          { state: 'done', text: '감속 정지 및 힘/순응제어 자동 해제 완료' },
          { state: 'now', text: '공정 이상이 없으면 자동 공정을 재개(RESUME)하거나 종료(STOP_AUTO)하세요' },
        ],
        buttons: [],
        primaryBtn: null,
      },
    };
  }

  // 11) 자동 공정 실행 중 (EXECUTE)
  if (packmlState === 'EXECUTE' || opMode === 'auto') {
    return {
      key: 'execute',
      level: 'info',
      icon: '●',
      title: '자동 공정 실행 중 (EXECUTE)',
      subtitle: '블록 조립 공정이 자동 실행 중입니다 — 수동 조작은 잠겨 있으며 긴급 시 상단 [■ E-STOP]을 누르세요.',
      banner: '',
      pill: '자동 실행 중',
      recovery: null,
    };
  }

  // 12) 직접교시 모드 (robotMode=0)
  if (robotMode === 0) {
    return {
      key: 'direct_teach',
      level: 'warn',
      icon: '✋',
      title: '직접교시 모드 (손 조작 활성)',
      subtitle: '로봇 손목의 직접교시 버튼을 누른 채 손으로 움직일 수 있습니다 — PC 조그·홈은 잠겨 있습니다.',
      banner: '✋ 직접교시(손 조작) 모드 활성 — 손목 버튼으로 손 조작 가능 · PC 조그/홈 차단됨 (복귀 시 [PC 원격제어] 클릭)',
      pill: '직접교시 (손)',
      recovery: {
        kind: 'direct_teach',
        heading: '직접교시(손 조작) 진행 중',
        needControlNote: false,
        steps: [
          { state: 'now', text: '로봇 손목 버튼을 누른 채 손으로 원하는 위치에 맞추고, 필요 시 티칭 좌표를 캡처하세요' },
          { state: 'next', text: '손 조작을 끝내고 로봇에서 떨어진 뒤 아래 [PC 원격제어] 버튼을 눌러 복귀하세요' },
        ],
        buttons: [],
        primaryBtn: null,
      },
    };
  }

  // 13) 정상 대기(IDLE)지만 홈 미복귀
  if (!safeHomeOk) {
    return {
      key: 'idle_not_home',
      level: 'ok',
      icon: '●',
      title: moving ? '수동 이동 중 (IDLE)' : '정상 대기 · 홈 미복귀 (IDLE)',
      subtitle: '수동 조그·티칭은 바로 가능하지만, 자동 공정 시작 전 [⌂ 안전 홈 복귀]가 필요합니다.',
      banner: '',
      pill: moving ? '이동 중' : '대기 · 홈 미복귀',
      recovery: {
        kind: 'not_home',
        heading: '자동 공정 전 확인',
        needControlNote: false,
        steps: [
          { state: 'now', text: '현재 홈 자세에서 벗어나 있습니다 — 자동 공정을 시작하려면 아래 [⌂ 안전 홈 복귀]를 실행하세요.' },
        ],
        buttons: [],
        primaryBtn: null,
      },
    };
  }

  // 14) 완전 정상 대기 (IDLE + STANDBY + safe_home_ok)
  return {
    key: 'idle_ready',
    level: 'ok',
    icon: '●',
    title: moving ? '이동 중 (IDLE)' : '정상 대기 · 이동 가능 (IDLE)',
    subtitle: writable
      ? '[수동 제어 활성화]를 체크해 조그·티칭하거나 자동 공정을 시작할 수 있습니다.'
      : '조작하려면 상단 [제어권 획득]을 누르세요 (보기·좌표 티칭 캡처는 제어권 없이 가능).',
    banner: '',
    pill: moving ? '이동 중' : '정상 대기',
    recovery: null,
  };
}
