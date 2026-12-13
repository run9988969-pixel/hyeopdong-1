// 웹 HMI 좌표 티칭(station.yaml) 모듈 — 판 3~4점 + 가변 레인 캡처·저장.
const $ = id => document.getElementById(id);

const BOARD_POINTS = [
  ['p00', 'p00 (원점 ③)'],
  ['p_x', 'p_x (+X ①)'],
  ['p_y', 'p_y (+Y ④)'],
  ['p_xy', 'p_xy (4점 대각)'],
];

function fmtPose(p) {
  if (!Array.isArray(p) || p.length !== 6) return '미설정';
  return `X ${p[0].toFixed(1)}  Y ${p[1].toFixed(1)}  Z ${p[2].toFixed(1)} (${p[3].toFixed(1)}, ${p[4].toFixed(1)}, ${p[5].toFixed(1)}°)`;
}

export function initTeach(control) {
  let snap = null;
  let path = 'config/station.yaml';
  let data = {
    version: 1,
    meta: { updated_at: '', tcp_name: '' },
    board: { calib_method: '3point', points: { p00: null, p_x: null, p_y: null, p_xy: null } },
    lanes: [],
  };
  let selectedLane = 0;
  let dirty = false;
  let writable = false;

  const badge = $('teach-badge');
  const pathEl = $('teach-path');
  const statusEl = $('teach-status');
  const calibSel = $('teach-calib');
  const boardBox = $('teach-board-rows');
  const laneSel = $('teach-lane-select');
  const laneId = $('teach-lane-id');
  const laneType = $('teach-lane-type');
  const laneColor = $('teach-lane-color');
  const laneZMin = $('teach-lane-zmin');
  const laneZMax = $('teach-lane-zmax');
  const lanePose = $('teach-lane-pose');
  const addLaneBtn = $('teach-lane-add');
  const delLaneBtn = $('teach-lane-del');
  const capLaneBtn = $('teach-lane-cap');
  const clrLaneBtn = $('teach-lane-clr');
  const saveBtn = $('teach-save');
  const reloadBtn = $('teach-reload');

  function setStatus(msg, isErr = false) {
    statusEl.textContent = msg;
    statusEl.className = isErr ? 'teach-status err' : 'teach-status';
  }

  function markDirty(v = true) {
    dirty = v;
    pathEl.textContent = path + (dirty ? ' *' : '');
  }

  function currentPose() {
    if (!snap || !Array.isArray(snap.posx) || snap.posx.length !== 6) {
      setStatus('캡처 실패: 수신된 로봇 TCP 좌표가 없습니다.', true);
      return null;
    }
    const pose = snap.posx.map(v => Math.round(Number(v) * 1000) / 1000);
    const src = snap.posx_fresh && snap.tcp_calibrated ? '제어기 실측' : (snap.demo ? '예시 데이터' : 'FK 추정');
    const warn = snap.moving ? ' (주의: 로봇 이동 중)' : '';
    return { pose, desc: `${src}${warn}`, moving: Boolean(snap.moving) };
  }

  function renderBoard() {
    const method = data.board?.calib_method || '3point';
    calibSel.value = method;
    calibSel.disabled = !writable;
    boardBox.replaceChildren();
    for (const [key, label] of BOARD_POINTS) {
      if (key === 'p_xy' && method !== '4point') continue;
      const row = document.createElement('div');
      row.className = 'teach-row';

      const k = document.createElement('span');
      k.className = 'teach-key';
      k.textContent = label;

      const v = document.createElement('code');
      v.className = 'teach-pose';
      v.textContent = fmtPose(data.board?.points?.[key]);

      const cap = document.createElement('button');
      cap.textContent = '캡처';
      cap.disabled = !writable;
      cap.onclick = () => {
        const res = currentPose();
        if (!res) return;
        data.board.points[key] = res.pose;
        markDirty(true);
        renderBoard();
        setStatus(`${key} 캡처 완료 (${res.desc})`, res.moving);
      };

      const clr = document.createElement('button');
      clr.textContent = '×';
      clr.disabled = !writable;
      clr.onclick = () => {
        data.board.points[key] = null;
        markDirty(true);
        renderBoard();
        setStatus(`${key} 초기화됨`);
      };

      row.append(k, v, cap, clr);
      boardBox.append(row);
    }
  }

  function laneLabel(lane) {
    const mark = Array.isArray(lane.pick_pose) && lane.pick_pose.length === 6 ? '✓' : '·';
    return `${mark} ${lane.id} (${lane.block_type} / ${lane.color})`;
  }

  function renderLanes() {
    const lanes = data.lanes || [];
    laneSel.replaceChildren();
    lanes.forEach((l, i) => {
      const opt = document.createElement('option');
      opt.value = String(i);
      opt.textContent = laneLabel(l);
      laneSel.append(opt);
    });

    const has = lanes.length > 0;
    addLaneBtn.disabled = !writable;
    delLaneBtn.disabled = !writable || !has;
    const editDisabled = !writable || !has;
    for (const el of [laneId, laneType, laneColor, laneZMin, laneZMax, capLaneBtn, clrLaneBtn]) {
      el.disabled = editDisabled;
    }

    if (has) {
      selectedLane = Math.max(0, Math.min(selectedLane, lanes.length - 1));
      laneSel.value = String(selectedLane);
      const lane = lanes[selectedLane];
      laneId.value = lane.id || '';
      laneType.value = lane.block_type || '2x2';
      laneColor.value = lane.color || 'red';
      const zr = Array.isArray(lane.top_z_range) && lane.top_z_range.length === 2 ? lane.top_z_range : [5.0, 25.0];
      laneZMin.value = zr[0];
      laneZMax.value = zr[1];
      lanePose.textContent = fmtPose(lane.pick_pose);
    } else {
      laneId.value = '';
      lanePose.textContent = '레인 없음 (+ 추가를 눌러 생성)';
    }
  }

  function renderAll() {
    saveBtn.disabled = !writable;
    reloadBtn.disabled = !writable;
    markDirty(dirty);
    renderBoard();
    renderLanes();
    if (!writable) {
      setStatus('보기 전용입니다. 상단 [제어 잠금 해제] 후 좌표를 캡처·저장할 수 있습니다.');
    }
  }

  calibSel.onchange = () => {
    data.board.calib_method = calibSel.value;
    markDirty(true);
    renderBoard();
  };

  laneSel.onchange = () => {
    selectedLane = Number(laneSel.value) || 0;
    renderLanes();
  };

  function syncLaneMeta() {
    const lane = data.lanes[selectedLane];
    if (!lane) return;
    lane.id = laneId.value.trim() || `lane_${selectedLane + 1}`;
    lane.block_type = laneType.value.trim() || '2x2';
    lane.color = laneColor.value.trim() || 'red';
    lane.top_z_range = [Number(laneZMin.value) || 0, Number(laneZMax.value) || 0];
    if (laneSel.options[selectedLane]) {
      laneSel.options[selectedLane].textContent = laneLabel(lane);
    }
    markDirty(true);
  }
  for (const el of [laneId, laneType, laneColor, laneZMin, laneZMax]) {
    el.onchange = syncLaneMeta;
  }

  addLaneBtn.onclick = () => {
    const used = new Set(data.lanes.map(l => l.id));
    let n = data.lanes.length + 1;
    while (used.has(`lane_${n}`)) n++;
    data.lanes.push({
      id: `lane_${n}`,
      block_type: '2x2',
      color: 'red',
      pick_pose: null,
      top_z_range: [5.0, 25.0],
    });
    selectedLane = data.lanes.length - 1;
    markDirty(true);
    renderLanes();
    setStatus(`lane_${n} 추가됨 (총 ${data.lanes.length}개 레인)`);
  };

  delLaneBtn.onclick = () => {
    if (!data.lanes.length) return;
    const [removed] = data.lanes.splice(selectedLane, 1);
    selectedLane = Math.max(0, selectedLane - 1);
    markDirty(true);
    renderLanes();
    setStatus(`${removed.id} 삭제됨`);
  };

  capLaneBtn.onclick = () => {
    const lane = data.lanes[selectedLane];
    if (!lane) return;
    const res = currentPose();
    if (!res) return;
    lane.pick_pose = res.pose;
    markDirty(true);
    renderLanes();
    setStatus(`${lane.id} 캡처 완료 (${res.desc})`, res.moving);
  };

  clrLaneBtn.onclick = () => {
    const lane = data.lanes[selectedLane];
    if (!lane) return;
    lane.pick_pose = null;
    markDirty(true);
    renderLanes();
    setStatus(`${lane.id} 좌표 초기화됨`);
  };

  async function loadFromServer() {
    try {
      const r = await fetch('/api/station');
      if (!r.ok) return;
      const res = await r.json();
      path = res.path || path;
      data = res.data || data;
      dirty = false;
      writable = control.hasControl();
      renderAll();
    } catch {
      setStatus('station.yaml 불러오기 실패', true);
    }
  }

  reloadBtn.onclick = async () => {
    try {
      const r = await fetch('/api/station/reload', { method: 'POST', headers: control.headers() });
      const res = await r.json();
      if (!r.ok || !res.ok) {
        setStatus(res.error || '불러오기 실패', true);
        return;
      }
      path = res.path;
      data = res.data;
      dirty = false;
      renderAll();
      setStatus(`디스크에서 다시 불러옴: ${path}`);
    } catch (e) {
      setStatus(`불러오기 오류: ${e}`, true);
    }
  };

  saveBtn.onclick = async () => {
    syncLaneMeta();
    try {
      const r = await fetch('/api/station', {
        method: 'POST',
        headers: control.headers({ 'Content-Type': 'application/json' }),
        body: JSON.stringify({ data }),
      });
      const res = await r.json();
      if (!r.ok || !res.ok) {
        setStatus(res.error || '저장 실패', true);
        return;
      }
      path = res.path;
      data = res.data;
      dirty = false;
      renderAll();
      setStatus(`저장 완료: ${path}`);
    } catch (e) {
      setStatus(`저장 오류: ${e}`, true);
    }
  };

  function setWritable(on) {
    if (writable === on) return;
    writable = on;
    renderAll();
    if (writable) setStatus('제어권 활성: 현재 TCP를 캡처해 station.yaml에 저장할 수 있습니다.');
  }

  function update(s) {
    snap = s;
    if (!s || !s.posx) {
      badge.textContent = '좌표 없음';
      badge.style.color = '#97a1a7';
    } else if (s.moving) {
      badge.textContent = '로봇 이동 중 (정지 후 캡처 권장)';
      badge.style.color = '#e0a020';
    } else if (s.posx_fresh && s.tcp_calibrated) {
      badge.textContent = '정지 · 제어기 실측 TCP';
      badge.style.color = '#5fd376';
    } else if (s.demo) {
      badge.textContent = '예시 데이터 모드';
      badge.style.color = '#9cc7ff';
    } else {
      badge.textContent = '정지 · FK 추정값';
      badge.style.color = '#e0a020';
    }
  }

  loadFromServer();
  return { update, setWritable, loadFromServer };
}
