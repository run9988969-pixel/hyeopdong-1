// Floating order overlay injected dynamically on GET / without modifying block_world_game/index.html.

const STORAGE_KEY = 'blockworld.mvp1';

function createOverlay() {
  if (document.getElementById('hyeopdong-order-overlay')) return;

  const style = document.createElement('style');
  style.textContent = `
    #hyeopdong-order-overlay.hd-docked {
      margin-top: 12px;
      padding-top: 10px;
      border-top: 1px solid var(--line, rgba(20, 26, 34, 0.16));
      color: var(--ink, #151a22);
      font: 12px/1.45 "Noto Sans KR", system-ui, sans-serif;
    }
    #hyeopdong-order-overlay.hd-floating {
      position: fixed;
      bottom: 14px;
      right: 14px;
      z-index: 9000;
      width: 248px;
      max-width: calc(100vw - 28px);
      background: var(--panel, rgba(255, 255, 255, 0.92));
      color: var(--ink, #151a22);
      border: 1px solid var(--line, rgba(20, 26, 34, 0.16));
      border-radius: 14px;
      box-shadow: 0 10px 30px rgba(10, 20, 40, 0.18);
      backdrop-filter: blur(12px);
      -webkit-backdrop-filter: blur(12px);
      padding: 12px;
      font: 12px/1.45 "Noto Sans KR", system-ui, sans-serif;
    }
    #hyeopdong-order-overlay .hd-head {
      display: flex;
      align-items: center;
      justify-content: space-between;
      gap: 6px;
      margin-bottom: 6px;
    }
    #hyeopdong-order-overlay .hd-title {
      font-weight: 700;
      font-size: 12px;
      color: var(--mute, #5a6472);
    }
    #hyeopdong-order-overlay .hd-file {
      font-size: 11px;
      color: var(--mute, #5a6472);
      cursor: pointer;
      text-decoration: underline;
    }
    #hyeopdong-order-overlay .hd-row {
      display: grid;
      grid-template-columns: 1fr;
      gap: 6px;
    }
    #hyeopdong-order-overlay .hd-btn {
      min-height: 34px;
      padding: 0 10px;
      border-radius: 9px;
      border: 1px solid var(--line, rgba(20, 26, 34, 0.2));
      background: transparent;
      color: inherit;
      font: inherit;
      font-weight: 700;
      cursor: pointer;
      text-decoration: none;
      display: inline-flex;
      align-items: center;
      justify-content: center;
      width: 100%;
      box-sizing: border-box;
    }
    #hyeopdong-order-overlay .hd-btn:hover {
      background: var(--line, rgba(20, 26, 34, 0.08));
    }
    #hyeopdong-order-overlay .hd-btn.primary {
      background: #2563eb;
      border-color: #2563eb;
      color: #fff;
    }
    #hyeopdong-order-overlay .hd-btn.primary:hover {
      background: #1d4ed8;
    }
    #hyeopdong-order-overlay .hd-btn:disabled {
      opacity: 0.45;
      cursor: default;
    }
    #hyeopdong-order-overlay .hd-status {
      margin-top: 6px;
      padding: 6px 8px;
      border-radius: 8px;
      font-size: 11px;
      background: rgba(127, 127, 127, 0.1);
      display: none;
      white-space: pre-wrap;
      word-break: break-word;
    }
    #hyeopdong-order-overlay .hd-status.show { display: block; }
    #hyeopdong-order-overlay .hd-status.ok {
      background: rgba(22, 163, 74, 0.14);
      color: #15803d;
    }
    #hyeopdong-order-overlay .hd-status.err {
      background: rgba(220, 38, 38, 0.14);
      color: #b91c1c;
    }
  `;
  document.head.appendChild(style);

  const sidePanel = document.getElementById('side');
  const card = document.createElement('section');
  card.id = 'hyeopdong-order-overlay';
  card.className = sidePanel ? 'hd-docked' : 'hd-floating';
  card.setAttribute('aria-label', '로봇 조립 주문');
  card.innerHTML = `
    <div class="hd-head">
      <span class="hd-title">로봇 조립 주문</span>
      <label class="hd-file" title="JSON 설계 파일을 직접 불러옵니다">
        <span id="hd-source-label">캔버스</span> · JSON
        <input id="hd-file-input" type="file" accept=".json,application/json" style="display:none">
      </label>
    </div>
    <div class="hd-row">
      <button id="hd-btn-check" class="hd-btn" type="button">서버 조립성 검사</button>
      <button id="hd-btn-submit" class="hd-btn primary" type="button">조립 주문 제출</button>
      <a id="hd-link-watch" class="hd-btn" href="/watch" target="_blank" rel="noopener">실시간 관전 열기 →</a>
    </div>
    <div id="hd-status" class="hd-status" role="status" aria-live="polite"></div>
  `;
  if (sidePanel) {
    sidePanel.appendChild(card);
  } else {
    document.body.appendChild(card);
  }

  const fileInput = document.getElementById('hd-file-input');
  const sourceLabel = document.getElementById('hd-source-label');
  const btnCheck = document.getElementById('hd-btn-check');
  const btnSubmit = document.getElementById('hd-btn-submit');
  const linkWatch = document.getElementById('hd-link-watch');
  const statusBox = document.getElementById('hd-status');

  let uploadedDesign = null;
  let uploadedName = '';

  function setStatus(text, kind = '') {
    statusBox.textContent = text;
    statusBox.className = 'hd-status show' + (kind ? ` ${kind}` : '');
  }

  function loadCurrentDesign() {
    if (uploadedDesign) {
      return uploadedDesign;
    }
    const raw = localStorage.getItem(STORAGE_KEY);
    if (!raw) {
      throw new Error('저장된 블록 설계가 없습니다. 블록을 배치하거나 JSON 파일을 선택해 주세요.');
    }
    let parsed;
    try {
      parsed = JSON.parse(raw);
    } catch {
      throw new Error('브라우저에 저장된 설계 JSON을 읽을 수 없습니다.');
    }
    if (!parsed || !Array.isArray(parsed.blocks) || parsed.blocks.length === 0) {
      throw new Error('배치된 블록이 없습니다. 최소 1개 이상의 블록을 배치해 주세요.');
    }
    return parsed;
  }

  fileInput.addEventListener('change', async () => {
    const file = fileInput.files && fileInput.files[0];
    if (!file) {
      uploadedDesign = null;
      uploadedName = '';
      sourceLabel.textContent = '현재 캔버스 설계 사용';
      return;
    }
    try {
      const text = await file.text();
      const parsed = JSON.parse(text);
      uploadedDesign = parsed;
      uploadedName = file.name;
      sourceLabel.textContent = `파일: ${uploadedName}`;
      setStatus(`JSON 파일 불러옴: ${uploadedName}`, 'ok');
    } catch (err) {
      uploadedDesign = null;
      uploadedName = '';
      sourceLabel.textContent = '현재 캔버스 설계 사용';
      setStatus(`JSON 파싱 실패: ${err.message || err}`, 'err');
    }
  });

  btnCheck.addEventListener('click', async () => {
    btnCheck.disabled = true;
    try {
      const design = loadCurrentDesign();
      setStatus('서버에서 조립 가능성을 검사하는 중...');
      const resp = await fetch('/api/plan/check', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify(design),
      });
      const data = await resp.json();
      if (!resp.ok || !data.ok) {
        setStatus(`검사 실패 (${resp.status}): ${data.error || data.message || '알 수 없는 오류'}`, 'err');
        return;
      }
      if (data.robot_ready) {
        setStatus(`조립 가능! 총 ${data.total_blocks}개 블록 모두 통과했습니다.`, 'ok');
      } else {
        const vCount = Array.isArray(data.violations) ? data.violations.length : 0;
        const uCount = Array.isArray(data.ungrippable) ? data.ungrippable.length : 0;
        const firstWhy =
          vCount > 0 && Array.isArray(data.violations[0].why)
            ? ` (예: 블록 #${data.violations[0].id} - ${data.violations[0].why[0]})`
            : '';
        setStatus(
          `조립 불가: 규칙 위반 ${vCount}건, 파지 불가 ${uCount}건${firstWhy}`,
          'err'
        );
      }
    } catch (err) {
      setStatus(String(err.message || err), 'err');
    } finally {
      btnCheck.disabled = false;
    }
  });

  btnSubmit.addEventListener('click', async () => {
    btnSubmit.disabled = true;
    try {
      const design = loadCurrentDesign();
      setStatus('서버 검증 및 조립 주문 제출 중...');
      const resp = await fetch('/api/orders', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify(design),
      });
      const data = await resp.json();
      if (!resp.ok || !data.ok) {
        setStatus(
          `주문 제출 실패 (${resp.status}): ${data.error || data.message || '조립 규칙 위반 또는 셀 미연결'}`,
          'err'
        );
        return;
      }
      const orderId = data.order_id || '';
      if (orderId) {
        linkWatch.href = `/watch?order=${encodeURIComponent(orderId)}`;
      }
      setStatus(
        `주문 접수 완료! 주문번호: ${orderId} (총 ${data.total_blocks}개 블록)`,
        'ok'
      );
    } catch (err) {
      setStatus(String(err.message || err), 'err');
    } finally {
      btnSubmit.disabled = false;
    }
  });
}

if (document.readyState === 'loading') {
  document.addEventListener('DOMContentLoaded', createOverlay, { once: true });
} else {
  createOverlay();
}
