// 비차단 HTML 확인 모달 유틸리티 (window.confirm 대체 — 메인 스레드·SSE 무중단).
let activeResolve = null;
let wired = false;
let downOnBackdrop = false;

function closeModal(result) {
  const modal = document.getElementById('confirm-modal');
  if (modal) modal.hidden = true;
  const resolve = activeResolve;
  activeResolve = null;
  if (resolve) resolve(Boolean(result));
}

function wireOnce() {
  if (wired) return;
  wired = true;
  const modal = document.getElementById('confirm-modal');
  const cancelBtn = document.getElementById('confirm-cancel');
  const okBtn = document.getElementById('confirm-ok');
  if (cancelBtn) cancelBtn.onclick = () => closeModal(false);
  if (okBtn) okBtn.onclick = () => closeModal(true);
  if (modal) {
    modal.addEventListener('pointerdown', e => {
      downOnBackdrop = (e.target === modal);
    });
    modal.addEventListener('click', e => {
      if (e.target === modal && downOnBackdrop) closeModal(false);
      downOnBackdrop = false;
    });
  }
  window.addEventListener('keydown', e => {
    if (!activeResolve) return;
    if (e.key === 'Escape') {
      e.preventDefault();
      closeModal(false);
    }
  });
}

export function confirmDialog(message, { title = '작업 확인', okLabel = '확인', danger = false } = {}) {
  const modal = document.getElementById('confirm-modal');
  if (!modal) return Promise.resolve(true);
  wireOnce();
  if (activeResolve) closeModal(false);

  const titleEl = document.getElementById('confirm-title');
  const msgEl = document.getElementById('confirm-msg');
  const okBtn = document.getElementById('confirm-ok');
  if (titleEl) titleEl.textContent = title;
  if (msgEl) msgEl.textContent = message;
  if (okBtn) {
    okBtn.textContent = okLabel;
    okBtn.className = danger ? 'danger-pulse' : 'primary';
  }
  modal.hidden = false;
  if (okBtn) okBtn.focus();
  return new Promise(resolve => {
    activeResolve = resolve;
  });
}
