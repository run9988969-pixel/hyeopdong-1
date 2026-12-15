// 일반화 좌표 티칭 서브모듈 (station.yaml v2):
// - 제어권 없이도 현재 TCP 캡처 · 편집 · 파일 지정 저장 가능
// - 드롭다운 / 리스트 / 그리드 3가지 보기 전환 (목록 위 인라인 편집기 + 부드러운 스크롤)
// - 선택 삭제 모드(체크박스로 여러 점 골라 일괄 삭제)
// - 키/값 개별 행 메타데이터 편집기 + 6축 전체 좌표 표시
import { confirmDialog } from '/panels/confirm.js';

const $ = id => document.getElementById(id);

function fmtFullPose(p) {
  if (!Array.isArray(p) || p.length !== 6) return '미설정';
  return `X ${p[0].toFixed(2)}  ·  Y ${p[1].toFixed(2)}  ·  Z ${p[2].toFixed(2)} mm\nA ${p[3].toFixed(2)}°  ·  B ${p[4].toFixed(2)}°  ·  C ${p[5].toFixed(2)}°`;
}

function fmtCardPose(p) {
  if (!Array.isArray(p) || p.length !== 6) return '미설정';
  return `X ${p[0].toFixed(1)} · Y ${p[1].toFixed(1)} · Z ${p[2].toFixed(1)} mm\nA ${p[3].toFixed(1)}° · B ${p[4].toFixed(1)}° · C ${p[5].toFixed(1)}°`;
}

function roundPose(p) {
  return p.map(v => Math.round(Number(v) * 1000) / 1000);
}

function parseMetaVal(raw) {
  const s = String(raw ?? '').trim();
  if (s === '') return '';
  if (s.startsWith('[') && s.endsWith(']')) {
    try { return JSON.parse(s); } catch { /* fallback string */ }
  }
  if (!Number.isNaN(Number(s))) return Number(s);
  return s;
}

function formatMetaVal(v) {
  return Array.isArray(v) ? JSON.stringify(v) : String(v ?? '');
}

export function initPoints(control, { onNote }) {
  let station = null;
  let pathText = 'config/station.yaml';
  let fileList = ['station.yaml'];
  let dirty = false;
  let lastSnap = null;
  let filterGroup = 'all';
  let viewMode = 'dropdown';   // 'dropdown' | 'list' | 'grid'
  let selectedIdx = 0;
  let editorOpen = true;
  let deleteMode = false;
  const deleteSet = new Set();

  const fileIn = $('teach-filename');
  const fileDatalist = $('dl-station-files');
  const pathEl = $('teach-path');
  const badgeEl = $('teach-badge');
  const statusEl = $('teach-status');
  const reloadBtn = $('teach-reload');
  const saveBtn = $('teach-save');
  const frameModeSel = $('teach-frame-mode');
  const userCoordWrap = $('teach-ucid-wrap');
  const userCoordIn = $('teach-ucid');
  const groupFilterSel = $('teach-group-filter');
  const viewBtns = Array.from(document.querySelectorAll('[data-pt-view]'));
  const dropdownWrap = $('teach-dropdown-wrap');
  const ptSel = $('teach-point-select');
  const cardsEl = $('teach-point-cards');
  const editorWrap = $('teach-pt-editor');
  const editorHead = $('teach-editor-head');
  const editorTitle = $('teach-editor-title');
  const editorCloseBtn = $('teach-editor-close');
  const ptAddBtn = $('teach-point-add');
  const delModeBtn = $('teach-del-mode');
  const delBar = $('teach-del-bar');
  const delCountEl = $('teach-del-count');
  const delConfirmBtn = $('teach-del-confirm');
  const delCancelBtn = $('teach-del-cancel');
  const ptIdIn = $('teach-pt-id');
  const ptGroupSel = $('teach-pt-group');
  const ptNoteIn = $('teach-pt-note');
  const metaRowsEl = $('teach-meta-rows');
  const metaAddBtn = $('teach-meta-add');
  const ptPoseEl = $('teach-pt-pose');
  const ptCapBtn = $('teach-pt-cap');
  const ptClrBtn = $('teach-pt-clr');

  function setStatus(msg, isErr = false) {
    statusEl.textContent = msg;
    statusEl.className = isErr ? 'teach-status err' : 'teach-status';
  }

  function markDirty(on) {
    dirty = on;
    pathEl.textContent = pathText + (dirty ? ' *' : '');
  }

  function visibleIndices() {
    if (!station || !Array.isArray(station.points)) return [];
    const out = [];
    station.points.forEach((p, i) => {
      if (filterGroup === 'all' || p.group === filterGroup) out.push(i);
    });
    return out;
  }

  function renderFileList() {
    fileDatalist.replaceChildren(...fileList.map(n => {
      const o = document.createElement('option');
      o.value = n;
      return o;
    }));
  }

  function renderMetaRows(pt) {
    const entries = Object.entries(pt?.meta || {});
    if (!entries.length) {
      metaRowsEl.innerHTML = '<small style="color:var(--dim)">등록된 메타데이터 없음 (+ 메타 추가로 키/값 추가)</small>';
      return;
    }
    metaRowsEl.replaceChildren(...entries.map(([k, v]) => {
      const row = document.createElement('div');
      row.className = 'meta-row';
      const kIn = document.createElement('input');
      kIn.type = 'text';
      kIn.value = k;
      kIn.placeholder = '키 (예: color, grid_r)';
      const vIn = document.createElement('input');
      vIn.type = 'text';
      vIn.value = formatMetaVal(v);
      vIn.placeholder = '값 (예: red, 0)';
      const del = document.createElement('button');
      del.type = 'button';
      del.textContent = '×';
      del.title = '이 메타 항목 삭제';

      const commitMeta = () => {
        if (!pt) return;
        const nextMeta = {};
        for (const r of metaRowsEl.querySelectorAll('.meta-row')) {
          const [ki, vi] = r.querySelectorAll('input');
          const nk = ki.value.trim();
          if (nk) nextMeta[nk] = parseMetaVal(vi.value);
        }
        pt.meta = nextMeta;
        markDirty(true);
      };
      kIn.onchange = commitMeta;
      vIn.onchange = commitMeta;
      del.onclick = () => {
        row.remove();
        commitMeta();
        renderMetaRows(pt);
      };
      row.append(kIn, vIn, del);
      return row;
    }));
  }

  function renderCards(vis) {
    const layout = deleteMode && viewMode === 'dropdown' ? 'list' : viewMode;
    cardsEl.className = `pt-cards ${layout}`;
    if (!vis.length) {
      cardsEl.innerHTML = '<small style="color:var(--dim)">표시할 점이 없습니다 (+ 점 추가로 생성)</small>';
      return;
    }
    cardsEl.replaceChildren(...vis.map(i => {
      const p = station.points[i];
      const checked = deleteSet.has(i);
      const card = document.createElement('button');
      card.type = 'button';
      card.className = `pt-card${deleteMode && checked ? ' del-checked' : (!deleteMode && editorOpen && i === selectedIdx ? ' active' : '')}`;

      const top = document.createElement('div');
      top.className = 'pt-card-top';
      const left = document.createElement('span');
      left.className = 'pt-card-id';
      if (deleteMode) {
        const chk = document.createElement('input');
        chk.type = 'checkbox';
        chk.checked = checked;
        chk.style.marginRight = '6px';
        chk.onclick = e => e.stopPropagation();
        chk.onchange = () => {
          if (chk.checked) deleteSet.add(i);
          else deleteSet.delete(i);
          render();
        };
        left.append(chk, document.createTextNode(`${p.pose ? '● ' : '· '}${p.id}`));
      } else {
        left.textContent = `${p.pose ? '● ' : '· '}${p.id}`;
      }
      const grpSpan = document.createElement('span');
      grpSpan.className = 'pt-card-grp';
      grpSpan.textContent = p.group;
      top.append(left, grpSpan);

      const poseSpan = document.createElement('code');
      poseSpan.className = `pt-card-pose${p.pose ? '' : ' empty'}`;
      poseSpan.textContent = fmtCardPose(p.pose);

      card.append(top, poseSpan);
      if (p.note) {
        const noteSpan = document.createElement('span');
        noteSpan.className = 'pt-card-note';
        noteSpan.textContent = p.note;
        card.append(noteSpan);
      }
      card.onclick = () => {
        if (deleteMode) {
          if (deleteSet.has(i)) deleteSet.delete(i);
          else deleteSet.add(i);
          render();
          return;
        }
        selectedIdx = i;
        editorOpen = true;
        render();
        editorWrap.scrollIntoView({ behavior: 'smooth', block: 'nearest' });
      };
      return card;
    }));
  }

  function render() {
    saveBtn.disabled = !station;
    ptAddBtn.disabled = !station || deleteMode;
    delModeBtn.disabled = !station || !(station.points && station.points.length);
    delModeBtn.setAttribute('aria-pressed', String(deleteMode));
    delBar.hidden = !deleteMode;
    if (deleteMode) {
      delCountEl.textContent = `삭제할 점을 클릭해 선택하세요 (${deleteSet.size}개 선택됨)`;
      delConfirmBtn.disabled = deleteSet.size === 0;
    }
    for (const b of viewBtns) b.setAttribute('aria-pressed', String(b.dataset.ptView === viewMode));

    if (!station) return;
    const bf = station.board_frame || { mode: 'software_mapper', user_coord_id: 101 };
    frameModeSel.value = bf.mode || 'software_mapper';
    userCoordIn.value = String(bf.user_coord_id ?? 101);
    userCoordWrap.hidden = frameModeSel.value !== 'controller_user';

    const vis = visibleIndices();
    if (!vis.includes(selectedIdx)) selectedIdx = vis.length ? vis[0] : -1;

    const isDropdown = viewMode === 'dropdown';
    dropdownWrap.hidden = !isDropdown || deleteMode;
    cardsEl.hidden = isDropdown && !deleteMode;
    editorHead.hidden = isDropdown;

    if (isDropdown && !deleteMode) {
      ptSel.replaceChildren(...vis.map(i => {
        const p = station.points[i];
        const o = document.createElement('option');
        o.value = String(i);
        o.textContent = `${p.pose ? '●' : '·'} [${p.group}] ${p.id}${p.note ? ' — ' + p.note : ''}`;
        return o;
      }));
      if (selectedIdx >= 0) ptSel.value = String(selectedIdx);
    } else {
      renderCards(vis);
    }

    const pt = selectedIdx >= 0 ? station.points[selectedIdx] : null;
    const showEditor = !deleteMode && Boolean(pt) && (isDropdown || editorOpen);
    editorWrap.hidden = !showEditor;
    if (!showEditor) return;

    editorTitle.textContent = `편집 중: ${pt.id} (${pt.group})`;
    ptIdIn.value = pt.id || '';
    ptGroupSel.value = pt.group || 'custom';
    ptNoteIn.value = pt.note || '';
    ptPoseEl.textContent = fmtFullPose(pt.pose);
    renderMetaRows(pt);
  }

  function currentPose() {
    if (!lastSnap || !lastSnap.connected || !Array.isArray(lastSnap.posx) || lastSnap.posx.length !== 6) {
      setStatus('연결된 로봇의 현재 TCP 좌표를 아직 받지 못했습니다.', true);
      return null;
    }
    if (lastSnap.moving) {
      setStatus('로봇이 움직이는 중에는 캡처할 수 없습니다. 정지 후 다시 누르세요.', true);
      return null;
    }
    return roundPose(lastSnap.posx);
  }

  async function load(fromReloadBtn = false) {
    const fname = (fileIn.value || '').trim();
    try {
      const url = fromReloadBtn ? '/api/station/reload' : (fname ? `/api/station?file=${encodeURIComponent(fname)}` : '/api/station');
      const opts = fromReloadBtn
        ? {
          method: 'POST',
          headers: control.headers({ 'Content-Type': 'application/json' }),
          body: JSON.stringify({ filename: fname || null }),
        }
        : {};
      const r = await fetch(url, opts);
      const res = await r.json();
      if (!r.ok) {
        setStatus(res.error || '티칭 파일 불러오기 실패', true);
        return;
      }
      pathText = res.path || 'config/station.yaml';
      if (res.filename) fileIn.value = res.filename;
      if (Array.isArray(res.files)) { fileList = res.files; renderFileList(); }
      station = res.data;
      deleteMode = false;
      deleteSet.clear();
      markDirty(false);
      render();
      if (fromReloadBtn) setStatus(`불러오기 완료: ${pathText}`);
    } catch (e) {
      setStatus(`불러오기 오류: ${e}`, true);
    }
  }

  async function save() {
    if (!station) return;
    const fname = (fileIn.value || '').trim() || 'station.yaml';
    const payload = {
      version: 2,
      meta: station.meta || {},
      board_frame: station.board_frame || { mode: 'software_mapper', user_coord_id: 101 },
      points: station.points || [],
    };
    try {
      const r = await fetch('/api/station', {
        method: 'POST',
        headers: control.headers({ 'Content-Type': 'application/json' }),
        body: JSON.stringify({ filename: fname, data: payload }),
      });
      const res = await r.json();
      if (!r.ok || !res.ok) {
        const msg = res.error || '저장 실패';
        setStatus(msg, true);
        onNote?.(msg, true);
        return;
      }
      pathText = res.path || pathText;
      if (res.filename) fileIn.value = res.filename;
      if (Array.isArray(res.files)) { fileList = res.files; renderFileList(); }
      station = res.data;
      markDirty(false);
      render();
      const shown = res.abs_path || pathText;
      setStatus(`서버 저장 완료: ${shown} (${station.points.length}개 점)`);
      onNote?.(`티칭 저장(서버): ${pathText}`, false);
    } catch (e) {
      setStatus(`저장 통신 오류: ${e}`, true);
    }
  }

  for (const b of viewBtns) {
    b.onclick = () => {
      viewMode = b.dataset.ptView || 'dropdown';
      editorOpen = viewMode === 'dropdown';
      render();
    };
  }
  editorCloseBtn.onclick = () => {
    editorOpen = false;
    render();
  };

  delModeBtn.onclick = () => {
    deleteMode = !deleteMode;
    deleteSet.clear();
    render();
  };
  delCancelBtn.onclick = () => {
    deleteMode = false;
    deleteSet.clear();
    render();
  };
  delConfirmBtn.onclick = async () => {
    if (!station || deleteSet.size === 0) return;
    const names = [...deleteSet].sort((a, b) => a - b).map(i => station.points[i]?.id).filter(Boolean);
    if (!(await confirmDialog(
      `선택한 ${names.length}개 점을 삭제할까요?\n(${names.join(', ')})`,
      { title: '티칭 포인트 삭제', okLabel: '삭제', danger: true },
    ))) return;
    station.points = station.points.filter((_, i) => !deleteSet.has(i));
    deleteMode = false;
    deleteSet.clear();
    selectedIdx = Math.min(selectedIdx, Math.max(0, station.points.length - 1));
    markDirty(true);
    render();
    setStatus(`${names.length}개 점 삭제됨 (${names.join(', ')}) — [저장]을 눌러 파일에 반영하세요.`);
  };

  frameModeSel.onchange = () => {
    if (!station) return;
    station.board_frame = station.board_frame || {};
    station.board_frame.mode = frameModeSel.value;
    markDirty(true);
    render();
  };
  userCoordIn.onchange = () => {
    if (!station) return;
    station.board_frame = station.board_frame || {};
    station.board_frame.user_coord_id = Math.max(101, Math.min(200, Number(userCoordIn.value) || 101));
    markDirty(true);
  };
  groupFilterSel.onchange = () => {
    filterGroup = groupFilterSel.value;
    deleteSet.clear();
    render();
  };
  ptSel.onchange = () => {
    selectedIdx = Number(ptSel.value);
    render();
  };
  ptAddBtn.onclick = () => {
    if (!station) return;
    const grp = filterGroup === 'all' ? 'custom' : filterGroup;
    const prefix = grp === 'feeder' ? 'lane' : grp === 'board_ref' ? 'p' : grp === 'safe' ? 'safe' : 'pt';
    const nextN = station.points.filter(p => p.group === grp).length + 1;
    const newPt = {
      id: `${prefix}_${nextN}`,
      group: grp,
      pose: null,
      coord_ref: 'base',
      meta: grp === 'feeder' ? { block_type: '2x2', color: 'red', top_z_range: [5, 25] } : {},
      note: '',
      updated_at: '',
    };
    station.points.push(newPt);
    selectedIdx = station.points.length - 1;
    editorOpen = true;
    markDirty(true);
    render();
    editorWrap.scrollIntoView({ behavior: 'smooth', block: 'nearest' });
    setStatus(`새 점 추가됨: ${newPt.id} (위치 맞춘 뒤 [현재 TCP 캡처])`);
  };

  function syncPointFields() {
    if (!station || selectedIdx < 0 || !station.points[selectedIdx]) return;
    const pt = station.points[selectedIdx];
    pt.id = ptIdIn.value.trim() || pt.id;
    pt.group = ptGroupSel.value || 'custom';
    pt.note = ptNoteIn.value;
    markDirty(true);
    render();
  }
  ptIdIn.onchange = syncPointFields;
  ptGroupSel.onchange = syncPointFields;
  ptNoteIn.onchange = syncPointFields;

  metaAddBtn.onclick = () => {
    if (!station || selectedIdx < 0 || !station.points[selectedIdx]) return;
    const pt = station.points[selectedIdx];
    pt.meta = pt.meta || {};
    let idx = Object.keys(pt.meta).length + 1;
    while (`key_${idx}` in pt.meta) idx += 1;
    pt.meta[`key_${idx}`] = '';
    markDirty(true);
    renderMetaRows(pt);
    const inputs = metaRowsEl.querySelectorAll('.meta-row:last-child input');
    if (inputs[0]) { inputs[0].focus(); inputs[0].select(); }
  };

  ptCapBtn.onclick = () => {
    if (!station || selectedIdx < 0) return;
    const p = currentPose();
    if (!p) return;
    const pt = station.points[selectedIdx];
    pt.pose = p;
    pt.updated_at = lastSnap?.clock || '';
    markDirty(true);
    render();
    setStatus(`${pt.id} 캡처 완료 (${lastSnap.posx_fresh ? '제어기 실측' : 'FK 추정'}) — [저장]으로 파일에 반영하세요.`);
  };
  ptClrBtn.onclick = () => {
    if (!station || selectedIdx < 0) return;
    station.points[selectedIdx].pose = null;
    markDirty(true);
    render();
  };

  reloadBtn.onclick = () => load(true);
  saveBtn.onclick = save;

  function setWritable(_on) {}

  function update(s) {
    lastSnap = s;
    if (!s || !s.connected) {
      badgeEl.textContent = '연결 안 됨';
      badgeEl.style.color = '#97a1a7';
    } else if (s.moving) {
      badgeEl.textContent = '이동 중 (정지 후 캡처)';
      badgeEl.style.color = '#e0a020';
    } else if (s.posx_fresh) {
      badgeEl.textContent = '정지 · 제어기 실측 TCP';
      badgeEl.style.color = '#5fd376';
    } else {
      badgeEl.textContent = '정지 · FK 추정 TCP';
      badgeEl.style.color = '#9cc7ff';
    }
  }

  load(false);
  return { setWritable, update };
}
