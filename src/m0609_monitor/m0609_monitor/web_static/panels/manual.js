// 웹 HMI 통합 수동 제어·티칭 패널 조율기 (safety + jog + points 서브모듈 결합).
import { initJog } from '/panels/manual/jog.js';
import { initPoints } from '/panels/manual/points.js';
import { initSafety } from '/panels/manual/safety.js';

export function initManual(control, { onNote, onEstopKey, isManualTabActive }) {
  let jog = null;
  const safety = initSafety(control, {
    onNote,
    onRender: ({ motionOk, mReason }) => jog?.syncDisabled(motionOk, mReason),
  });
  jog = initJog(safety, { onEstopKey, isManualTabActive });
  const points = initPoints(control, { onNote });

  // 초기 버튼 동기화
  jog.syncDisabled(safety.isMotionReady());

  function setWritable(on) {
    safety.setWritable(on);
    points.setWritable(on);
  }

  function disarm() {
    safety.disarm();
  }

  function update(s) {
    safety.update(s);
    points.update(s);
  }

  return { setWritable, disarm, update };
}
