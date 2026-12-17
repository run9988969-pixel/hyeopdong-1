// 관전 화면 3D: 로봇(관절 각도) + 블록 판 + 공급대 + 쌓이는 블록. 좌표 단위 m, 위쪽 +Z (로봇 Base 기준).
// 서버에서 읽기만 한다: /api/watch/robot, /api/watch/mesh/<i>, /api/watch/board, SSE 'scene'.
//
// 자연스럽게 보이도록 맞춘 것
// - 블록 모양·색: 블록 월드 게임과 같은 치수(틈 0.3 mm, 모서리 둥글림, 돌기 모양)와 색.
// - 손가락 끝(TCP): 실제 로봇 설정 tcp_flange 208.4 mm. URDF RG2 는 손가락 끝이 블록 폭으로 닫혔을 때
//   약 230 mm 라서, 그리퍼 모양만 그 차이만큼 위로 올려 그린다 (손가락이 블록 옆면 13.5 mm 깊이를 잡게).
// - 손가락 닫힘 방향 = 플랜지 x 축. 들고 있는 블록은 잡는 면(grip x/y)이 이 방향과 나란하게 붙인다.
// - 집게 값(rg2_finger_joint): 클수록 닫힘. 손가락 간격 표(rg2.table)로 '블록을 쥐었는지' 판단한다.
import * as THREE from '/vendor/three.module.min.js';
import {OrbitControls} from '/vendor/OrbitControls.js';

const MM = 0.001;
const ARM = ['joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5', 'joint_6'];
const GAP = 0.3, STUD_H = 4.5, BEVEL = 0.8;   // 게임과 같은 값 (mm)
const PITCH = 15.95;
const COLORS = {red: 0xc91a09, blue: 0x0a5bc4, yellow: 0xf5c518};   // 게임 색
const PLATE_COLOR = 0x3c9a4b;
const VIEWS = {
  '입체': [[1.45, -1.35, 0.95], [0.45, 0.0, 0.1]],
  '위': [[0.48, -0.001, 1.75], [0.48, 0.0, 0.05]],
  '앞': [[1.75, 0.0, 0.42], [0.45, 0.0, 0.12]],
  '옆': [[0.45, -1.75, 0.42], [0.45, 0.0, 0.12]],
};

const v3 = (a) => new THREE.Vector3(a[0], a[1], a[2]);
const colorOf = (c) => COLORS[String(c || '').toLowerCase()] ?? 0x9aa4ab;
const mats = {};
const solidMat = (hex) => (mats[hex] ??= new THREE.MeshStandardMaterial({color: hex, roughness: 0.32, metalness: 0.0}));

async function loadMesh(id) {
  const res = await fetch(`/api/watch/mesh/${id}`);
  if (!res.ok) throw new Error(`mesh ${id}`);
  const buf = await res.arrayBuffer();
  const [nv, nt] = new Uint32Array(buf, 0, 2);
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.BufferAttribute(new Float32Array(buf, 8, nv * 3), 3));
  g.setAttribute('normal', new THREE.BufferAttribute(new Float32Array(buf, 8 + nv * 12, nv * 3), 3));
  g.setIndex(new THREE.BufferAttribute(new Uint32Array(buf, 8 + nv * 24, nt * 3), 1));
  return g;
}

// ---- 블록 모양 (게임 blockGeo 와 같은 치수, mm 로 만들고 m 로 줄임) --------
// 로컬 좌표: x = 게임 +X, y = 게임 +Y, z = 위. 원점 = 블록 중심.
const studGeo = (() => {
  const pts = [[0, 1.4], [3.1, 1.4], [3.1, STUD_H - 0.5], [3.5, STUD_H], [4.3, STUD_H], [4.7, STUD_H - 0.45], [4.7, 0]]
    .map(([a, b]) => new THREE.Vector2(a, b));
  const g = new THREE.LatheGeometry(pts, 20);
  g.rotateX(Math.PI / 2);          // 회전축 Y → Z
  g.scale(MM, MM, MM);
  return g;
})();

function roundedBox(w, d, h) {     // mm, 바닥 z = 0
  const r = 1.4, W = w - 2 * BEVEL, D = d - 2 * BEVEL;
  const s = new THREE.Shape();
  s.moveTo(-W / 2 + r, -D / 2);
  s.lineTo(W / 2 - r, -D / 2);
  s.quadraticCurveTo(W / 2, -D / 2, W / 2, -D / 2 + r);
  s.lineTo(W / 2, D / 2 - r);
  s.quadraticCurveTo(W / 2, D / 2, W / 2 - r, D / 2);
  s.lineTo(-W / 2 + r, D / 2);
  s.quadraticCurveTo(-W / 2, D / 2, -W / 2, D / 2 - r);
  s.lineTo(-W / 2, -D / 2 + r);
  s.quadraticCurveTo(-W / 2, -D / 2, -W / 2 + r, -D / 2);
  const g = new THREE.ExtrudeGeometry(s, {
    depth: h - 2 * BEVEL, bevelEnabled: true, bevelThickness: BEVEL, bevelSize: BEVEL, bevelSegments: 2, curveSegments: 3,
  });
  g.translate(0, 0, BEVEL);
  return g;
}

function slopeBody(L, Wd, h, lip) {   // mm. u(=x) 0 → L 이 낮은 쪽 → 높은 쪽, 바닥 z = 0, 폭 Wd 는 y
  const b = BEVEL, Lb = L - 2 * b;
  const s = new THREE.Shape();
  s.moveTo(0, 0);
  s.lineTo(Lb, 0);
  s.lineTo(Lb, h - 2 * b);
  s.lineTo(Lb * 0.5, h - 2 * b);
  s.lineTo(0, Math.max(1, lip - 2 * b));
  s.lineTo(0, 0);
  const g = new THREE.ExtrudeGeometry(s, {
    depth: Wd - 2 * b, bevelEnabled: true, bevelThickness: b, bevelSize: b, bevelSegments: 2, curveSegments: 3,
  });
  // 단면 (u, z) 를 xz 평면으로 세우고 폭을 y 로
  g.rotateX(Math.PI / 2);
  g.translate(-Lb / 2, Wd / 2 - b, b);
  return g;
}

const geoCache = {};
function blockParts(box) {
  const [sx, sy, h] = box.size_mm;
  const key = `${box.slope ? 'S' : 'B'}:${sx.toFixed(1)}:${sy.toFixed(1)}:${h.toFixed(1)}:${box.slope ? box.slope.high_dir_game.join(',') : ''}`;
  if (geoCache[key]) return geoCache[key];
  let body;
  const studs = [];
  const nx = Math.max(1, Math.round(sx / PITCH)), ny = Math.max(1, Math.round(sy / PITCH));
  const px = sx / nx, py = sy / ny;
  if (box.slope) {
    const [hx, hy] = box.slope.high_dir_game;
    const alongX = Math.abs(hx) > 0.5;
    const L = (alongX ? sx : sy) - GAP, Wd = (alongX ? sy : sx) - GAP;
    body = slopeBody(L, Wd, h - GAP, box.slope.low_lip_mm || 9.4);
    // 높은 쪽 방향으로 돌리기: 기본은 +x 가 높은 쪽
    const ang = Math.atan2(hy, hx);
    body.rotateZ(ang);
    // 돌기: 높은 쪽 한 줄
    for (let i = 0; i < nx; i++) {
      for (let j = 0; j < ny; j++) {
        const cx = -sx / 2 + px * (i + 0.5), cy = -sy / 2 + py * (j + 0.5);
        if (cx * hx + cy * hy > 0) studs.push([cx, cy, h - GAP]);
      }
    }
  } else {
    body = roundedBox(sx - GAP, sy - GAP, h - GAP);
    for (let i = 0; i < nx; i++) {
      for (let j = 0; j < ny; j++) studs.push([-sx / 2 + px * (i + 0.5), -sy / 2 + py * (j + 0.5), h - GAP]);
    }
  }
  body.translate(0, 0, -h / 2);
  body.scale(MM, MM, MM);
  body.computeVertexNormals();
  const outline = new THREE.EdgesGeometry(new THREE.BoxGeometry(sx * MM, sy * MM, h * MM));
  return (geoCache[key] = {body, studs: studs.map(([x, y, z]) => [x * MM, y * MM, (z - h / 2) * MM]), outline});
}

// style: solid(놓인 블록) / target(지금 놓을 자리) / ghost(앞으로 놓을 블록)
function makeBlock(box, style = 'solid') {
  const g = new THREE.Group();
  const parts = blockParts(box);
  const hex = colorOf(box.block?.color);
  if (style === 'solid') {
    const m = new THREE.Mesh(parts.body, solidMat(hex));
    m.castShadow = m.receiveShadow = true;
    g.add(m);
    for (const [x, y, z] of parts.studs) {
      const s = new THREE.Mesh(studGeo, solidMat(hex));
      s.position.set(x, y, z);
      s.castShadow = true;
      g.add(s);
    }
  } else {
    const target = style === 'target';
    const fill = new THREE.Mesh(parts.body, new THREE.MeshBasicMaterial({
      color: hex, transparent: true, opacity: target ? 0.22 : 0.07, depthWrite: false,
    }));
    g.add(fill);
    g.add(new THREE.LineSegments(parts.outline, new THREE.LineBasicMaterial({
      color: target ? 0xffffff : hex, transparent: true, opacity: target ? 0.95 : 0.35, depthWrite: false,
    })));
  }
  return g;
}

function boxBasis(box) {
  return new THREE.Matrix4().makeBasis(v3(box.axis_x), v3(box.axis_y), v3(box.axis_z));
}
function boxMatrix(box) {
  return boxBasis(box).setPosition(v3(box.center_mm).multiplyScalar(MM));
}

// 손가락 간격 표: g(값) ↔ gap(mm), tip(mm)
function makeFingerTable(rg2) {
  const t = (rg2?.table || []).map(([g, gap, tip]) => ({g, gap, tip})).sort((a, b) => a.g - b.g);
  const interp = (key, x, out) => {
    if (!t.length) return null;
    const arr = key === 'g' ? t : [...t].sort((a, b) => a[key] - b[key]);
    if (x <= arr[0][key]) return arr[0][out];
    for (let i = 1; i < arr.length; i++) {
      if (x <= arr[i][key]) {
        const a = arr[i - 1], b = arr[i], k = (x - a[key]) / ((b[key] - a[key]) || 1);
        return a[out] + (b[out] - a[out]) * k;
      }
    }
    return arr[arr.length - 1][out];
  };
  return {
    ok: t.length > 1,
    gapAt: (g) => interp('g', g, 'gap'),
    tipAt: (g) => interp('g', g, 'tip'),
    gAtGap: (gap) => interp('gap', gap, 'g'),
  };
}

// ---- 본체 -----------------------------------------------------------------
export async function createWatch3D(container, {onInfo} = {}) {
  const renderer = new THREE.WebGLRenderer({antialias: true});
  renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = THREE.PCFSoftShadowMap;
  const scene = new THREE.Scene();
  scene.background = new THREE.Color('#0b1220');
  const camera = new THREE.PerspectiveCamera(30, 1, 0.02, 20);
  camera.up.set(0, 0, 1);
  scene.add(new THREE.HemisphereLight('#ffffff', '#3a4450', 1.0));
  const sun = new THREE.DirectionalLight('#fff4e5', 2.2);
  sun.position.set(0.9, -0.7, 1.6);
  sun.target.position.set(0.45, 0, 0);
  sun.castShadow = true;
  sun.shadow.mapSize.set(2048, 2048);
  Object.assign(sun.shadow.camera, {left: -0.75, right: 0.75, top: 0.75, bottom: -0.75, near: 0.2, far: 3.5});
  sun.shadow.bias = -0.0004;
  sun.shadow.normalBias = 0.002;
  scene.add(sun, sun.target);
  const fill = new THREE.DirectionalLight('#cfe0ff', 0.6);
  fill.position.set(-1.2, 1.0, 0.8);
  scene.add(fill);

  const controls = new OrbitControls(camera, renderer.domElement);
  let dirty = true;
  controls.addEventListener('change', () => { dirty = true; });
  const view = (n) => {
    camera.position.set(...VIEWS[n][0]);
    controls.target.set(...VIEWS[n][1]);
    controls.update();
    dirty = true;
  };
  container.append(renderer.domElement);
  const resize = () => {
    const w = container.clientWidth, h = container.clientHeight;
    if (!w || !h) return;
    renderer.setSize(w, h);
    camera.aspect = w / h;
    camera.zoom = Math.min(1, w / h / 1.4);   // 세로로 긴 화면(휴대폰)에서 로봇이 잘리지 않게
    camera.updateProjectionMatrix();
    dirty = true;
  };
  new ResizeObserver(resize).observe(container);
  resize();
  view('입체');
  renderer.setAnimationLoop(() => { if (dirty) { dirty = false; renderer.render(scene, camera); } });

  // 바닥 (그림자 받음)
  const ground = new THREE.Mesh(new THREE.PlaneGeometry(3, 3), new THREE.MeshStandardMaterial({color: '#1a2333', roughness: 0.95}));
  ground.position.set(0.4, 0, -0.0005);
  ground.receiveShadow = true;
  scene.add(ground);
  const grid = new THREE.GridHelper(3, 30, '#2b3a52', '#1f2a3c');
  grid.rotation.x = Math.PI / 2;
  grid.position.set(0.4, 0, 0);
  scene.add(grid);

  // ---- 판·공급대 (판 정보에 TCP 길이도 들어 있어 로봇보다 먼저 읽음) ----
  let board = await fetch('/api/watch/board').then((r) => r.json()).catch(() => null);
  const tcpM = (Number(board?.tcp_mm) || 208.4) * MM;

  // ---- 로봇 ----
  const robotInfo = await fetch('/api/watch/robot').then((r) => r.json()).catch(() => null);
  const fingers = makeFingerTable(robotInfo?.rg2);
  // 그리퍼를 실제 TCP 에 맞추는 높이 차: 2칸 폭(31.6 mm)을 쥐었을 때 URDF 손가락 끝 − TCP
  const gripLift = fingers.ok ? Math.max(0, fingers.tipAt(fingers.gAtGap(2 * PITCH - GAP)) * MM - tcpM) : 0;
  const joints = (robotInfo?.joints || []).map((j) => {
    let O = new THREE.Matrix4().fromArray(j.origin);
    if (j.name === 'joint_6-tool0' && gripLift > 0) O = new THREE.Matrix4().makeTranslation(0, 0, -gripLift).multiply(O);
    return {...j, O, A: j.axis};
  });
  const roots = robotInfo?.roots?.length ? robotInfo.roots : ['world'];
  const linkGroups = {};
  const robot = new THREE.Group();
  scene.add(robot);
  let meshOk = false;
  if (robotInfo && robotInfo.meshes > 0) {
    try {
      const ids = [...new Set(robotInfo.visuals.map((v) => v.mesh))];
      const geo = Object.fromEntries(await Promise.all(ids.map(async (i) => [i, await loadMesh(i)])));
      for (const v of robotInfo.visuals) {
        if (!linkGroups[v.link]) {
          linkGroups[v.link] = new THREE.Group();
          linkGroups[v.link].matrixAutoUpdate = false;
          robot.add(linkGroups[v.link]);
        }
        const m = new THREE.Mesh(geo[v.mesh], new THREE.MeshStandardMaterial({color: v.color, roughness: 0.5, metalness: 0.05, side: THREE.DoubleSide}));
        m.matrixAutoUpdate = false;
        m.matrix.fromArray(v.origin);
        m.castShadow = true;
        linkGroups[v.link].add(m);
      }
      meshOk = true;
    } catch {
      meshOk = false;
    }
  }
  // 메쉬가 없으면 관절 사이를 원기둥으로 잇는 단순한 모양
  const sticks = [];
  if (!meshOk) {
    const mat = new THREE.MeshStandardMaterial({color: '#d6dade', roughness: 0.6});
    const cyl = new THREE.CylinderGeometry(0.035, 0.035, 1, 20);
    cyl.rotateX(Math.PI / 2);
    for (const j of joints) {
      if (!ARM.includes(j.name)) continue;
      const m = new THREE.Mesh(cyl, mat);
      m.castShadow = true;
      robot.add(m);
      sticks.push({parent: j.parent, child: j.child, mesh: m});
    }
    const tip = new THREE.Mesh(new THREE.BoxGeometry(0.05, 0.08, tcpM), new THREE.MeshStandardMaterial({color: '#555c63'}));
    tip.matrixAutoUpdate = false;
    tip.castShadow = true;
    robot.add(tip);
    sticks.push({tip: true, mesh: tip});
  }
  onInfo?.({mesh: meshOk, note: robotInfo?.note || ''});

  function fk(qDeg, gripperRad) {
    const q = {};
    ARM.forEach((n, i) => { q[n] = THREE.MathUtils.degToRad(Number(qDeg[i] || 0)); });
    q.rg2_finger_joint = Number(gripperRad || 0);
    const out = {};
    for (const r of roots) out[r] = new THREE.Matrix4();
    for (const j of joints) {
      if (!out[j.parent]) continue;
      const M = out[j.parent].clone().multiply(j.O);
      if ((j.type === 'revolute' || j.type === 'continuous') && j.A) {
        let ang = q[j.name] || 0;
        if (j.mimic) ang = (q[j.mimic.joint] || 0) * j.mimic.multiplier + j.mimic.offset;
        M.multiply(new THREE.Matrix4().makeRotationAxis(new THREE.Vector3(...j.A).normalize(), ang));
      }
      out[j.child] = M;
    }
    return out;
  }

  // ---- 판 ----
  const boardGroup = new THREE.Group();
  scene.add(boardGroup);
  const lanesGroup = new THREE.Group();
  scene.add(lanesGroup);
  function buildBoard(b) {
    boardGroup.clear();
    lanesGroup.clear();
    if (!b?.ok) return;
    const c = b.corners_mm.map((p) => v3(p).multiplyScalar(MM));
    const up = v3(b.up).normalize();
    const ex = c[1].clone().sub(c[0]).divideScalar(b.cols);   // 게임 +X 한 칸
    const ey = c[3].clone().sub(c[0]).divideScalar(b.rows);   // 게임 +Y 한 칸
    const basis = new THREE.Matrix4().makeBasis(ex.clone().normalize(), ey.clone().normalize(), up);
    const sizeX = ex.length() * b.cols, sizeY = ey.length() * b.rows;
    const center = c[0].clone().add(c[2]).multiplyScalar(0.5);
    // 판 (두께 6 mm, 윗면 = 판 기준면) + 받침대 (바닥까지)
    const plateT = 0.006;
    const plate = new THREE.Mesh(new THREE.BoxGeometry(sizeX - 0.0004, sizeY - 0.0004, plateT), solidMat(PLATE_COLOR));
    plate.matrixAutoUpdate = false;
    plate.matrix.copy(basis).setPosition(center.clone().addScaledVector(up, -plateT / 2));
    plate.receiveShadow = true;
    boardGroup.add(plate);
    const riserH = Math.max(0, center.z - plateT);
    if (riserH > 0.002) {
      const riser = new THREE.Mesh(new THREE.BoxGeometry(sizeX + 0.03, sizeY + 0.03, riserH),
        new THREE.MeshStandardMaterial({color: '#5b6573', roughness: 0.8}));
      riser.matrixAutoUpdate = false;
      riser.matrix.copy(basis).setPosition(new THREE.Vector3(center.x, center.y, riserH / 2));
      riser.receiveShadow = riser.castShadow = true;
      boardGroup.add(riser);
    }
    // 판 돌기 (칸마다)
    const n = b.cols * b.rows;
    const studs = new THREE.InstancedMesh(studGeo, solidMat(PLATE_COLOR), n);
    let k = 0;
    const m = new THREE.Matrix4();
    for (let i = 0; i < b.cols; i++) {
      for (let j = 0; j < b.rows; j++) {
        const p = c[0].clone().addScaledVector(ex, i + 0.5).addScaledVector(ey, j + 0.5);
        m.copy(basis).setPosition(p);
        studs.setMatrixAt(k++, m);
      }
    }
    studs.receiveShadow = true;
    boardGroup.add(studs);
    // 공급대(레인): 받침 + 블록 하나
    for (const ln of b.lanes || []) {
      const blk = makeBlock(ln, 'solid');
      blk.matrixAutoUpdate = false;
      blk.matrix.copy(boxMatrix(ln));
      lanesGroup.add(blk);
      const bottom = v3(ln.center_mm).multiplyScalar(MM).addScaledVector(up, -ln.size_mm[2] * MM / 2);
      const padH = Math.max(0.004, bottom.z);
      const pad = new THREE.Mesh(new THREE.BoxGeometry(ln.size_mm[0] * MM + 0.012, ln.size_mm[1] * MM + 0.012, padH),
        new THREE.MeshStandardMaterial({color: '#3b4452', roughness: 0.85}));
      pad.matrixAutoUpdate = false;
      pad.matrix.copy(boxBasis(ln)).setPosition(new THREE.Vector3(bottom.x, bottom.y, padH / 2));
      pad.receiveShadow = pad.castShadow = true;
      lanesGroup.add(pad);
    }
    dirty = true;
  }
  buildBoard(board);

  // ---- 블록 ----
  const blocksGroup = new THREE.Group();
  scene.add(blocksGroup);
  const handGroup = new THREE.Group();   // 로봇이 들고 있는 블록
  handGroup.matrixAutoUpdate = false;
  handGroup.visible = false;
  scene.add(handGroup);
  let showGhost = true, showRobot = true;
  let lastScene = null, lastSnap = null;
  let boardVersion = board?.version ?? 0;
  let active = null;            // 진행 중 단계
  let holdKey = '';             // 그림 상태 (바뀔 때만 다시 만듦)

  // 진행 중 블록 상태: 'hand'(쥐고 있음) / 'placed'(잡았다가 놓음) / 'target'(아직 안 집음)
  //
  // FSM substep 은 쓰지 않는다: skills:=script 모드에서는 스크립트가 '순서 N' 을 시작하자마자
  // FSM 이 PICKING→…→VERIFYING 으로 한꺼번에 넘어가, 실제로 집고 옮기는 동안 내내 VERIFYING 이다.
  // 그래서 실제 그리퍼 값(rg2_finger_joint, 클수록 닫힘)으로 판단한다 (실측 12/17):
  //   벌림 ≈0.26 (간격 ~53 mm) · 2칸 블록을 쥠 ≈0.467 (~32 mm) · 빈손으로 다 닫고 누름 ≈0.68–0.74 (~0–10 mm)
  // → 손가락 간격이 블록의 짧은 쪽 폭 근처일 때만 '쥐고 있음'. 잠깐 지나가는 값은 무시(HOLD_MS).
  const HOLD_MS = 250;
  const memo = {key: '', held: false, since: 0};
  const stepKey = (s) => `${lastScene?.order_id || ''}:${s?.step_order ?? ''}:${s?.block?.id ?? ''}`;
  function gripping(s) {
    if (!lastSnap || !fingers.ok) return false;
    const gap = fingers.gapAt(Number(lastSnap.gripper_rad || 0));
    const w = Math.min(s.size_mm[0], s.size_mm[1]);
    return gap >= w - 8 && gap <= w + 6;
  }
  function activeState() {
    if (!active || !lastSnap) return 'target';
    const k = stepKey(active);
    if (memo.key !== k) Object.assign(memo, {key: k, held: false, since: 0});
    if (gripping(active)) {
      memo.since ||= performance.now();
      if (performance.now() - memo.since >= HOLD_MS) {
        memo.held = true;
        return 'hand';
      }
      return memo.held ? 'hand' : 'target';
    }
    memo.since = 0;
    return memo.held ? 'placed' : 'target';
  }
  // 로봇이 멈춰 상태가 안 와도 HOLD_MS 가 지나면 손에 붙이도록 가끔 다시 확인
  setInterval(() => {
    if (active && lastSnap && `${active.step_order}:${activeState()}` !== holdKey) {
      rebuildBlocks();
      updateRobot(lastSnap);
    }
  }, 200);

  function rebuildBlocks() {
    blocksGroup.clear();
    const steps = lastScene?.steps || [];
    active = steps.find((s) => s.status === 'IN_PROGRESS' || s.status === 'UNKNOWN_INTERRUPTED') || null;
    const st = activeState();
    for (const s of steps) {
      const status = String(s.status || 'PENDING');
      let style = 'solid';
      if (status === 'PENDING' || status === 'SKIPPED') {
        if (!showGhost) continue;
        style = 'ghost';
      } else if (s === active) {
        style = st === 'placed' ? 'solid' : 'target';
      }
      const g = makeBlock(s, style);
      g.matrixAutoUpdate = false;
      g.matrix.copy(boxMatrix(s));
      blocksGroup.add(g);
    }
    handGroup.clear();
    if (active && st === 'hand') handGroup.add(makeBlock(active, 'solid'));
    holdKey = `${active?.step_order ?? ''}:${st}`;
    dirty = true;
  }

  function updateRobot(snap) {
    const T = fk(snap.joint_deg || [0, 0, 90, 0, 90, 0], snap.gripper_rad || 0);
    for (const [n, g] of Object.entries(linkGroups)) {
      if (T[n]) { g.matrix.copy(T[n]); g.matrixWorldNeedsUpdate = true; }
    }
    for (const s of sticks) {
      if (s.tip) {
        if (!T.link_6) continue;
        s.mesh.matrix.copy(T.link_6).multiply(new THREE.Matrix4().makeTranslation(0, 0, tcpM / 2));
        s.mesh.matrixWorldNeedsUpdate = true;
        continue;
      }
      const a = T[s.parent], b = T[s.child];
      if (!a || !b) continue;
      const pa = new THREE.Vector3().setFromMatrixPosition(a), pb = new THREE.Vector3().setFromMatrixPosition(b);
      const len = pa.distanceTo(pb);
      s.mesh.visible = len > 0.01;
      if (!s.mesh.visible) continue;
      s.mesh.position.copy(pa).add(pb).multiplyScalar(0.5);
      s.mesh.lookAt(pb);
      s.mesh.scale.set(1, 1, len);
    }
    // 들고 있는 블록: 손가락 닫힘 방향(플랜지 x)에 잡는 면을 맞추고, 윗면이 TCP 보다 grasp 만큼 위
    const F = T.link_6;
    if (handGroup.children.length && F && active) {
      const xf = new THREE.Vector3().setFromMatrixColumn(F, 0).normalize();
      const zf = new THREE.Vector3().setFromMatrixColumn(F, 2).normalize();   // 손 방향(아래)
      const up = zf.clone().negate();
      const tcp = new THREE.Vector3().setFromMatrixPosition(F).addScaledVector(zf, tcpM);
      const h = active.size_mm[2] * MM, grasp = (active.grasp_from_top_mm ?? 13.5) * MM;
      const center = tcp.clone().addScaledVector(zf, h / 2 - grasp);
      const gripX = active.block?.grip === 'x';
      const want = v3(gripX ? active.axis_x : active.axis_y);
      const close = xf.clone().addScaledVector(up, -xf.dot(up)).normalize();
      if (close.dot(want) < 0) close.negate();
      let ax, ay;
      if (gripX) { ax = close; ay = up.clone().cross(ax).normalize(); }
      else { ay = close; ax = ay.clone().cross(up).normalize(); }
      handGroup.matrix.makeBasis(ax, ay, up).setPosition(center);
      handGroup.matrixWorldNeedsUpdate = true;
      handGroup.visible = showRobot;
    } else {
      handGroup.visible = false;
    }
    dirty = true;
  }

  return {
    view,
    // 개발 확인용 (watch.js 가 ?debug=1 일 때만 window 에 노출): 카메라를 원하는 곳에 둔다.
    lookAt(pos, target) {
      camera.position.set(...pos);
      controls.target.set(...target);
      controls.update();
      dirty = true;
    },
    flangeAndTcp() {
      if (!lastSnap) return null;
      const F = fk(lastSnap.joint_deg || [], lastSnap.gripper_rad || 0).link_6;
      const z = new THREE.Vector3().setFromMatrixColumn(F, 2);
      const p = new THREE.Vector3().setFromMatrixPosition(F);
      return {flange: p.toArray(), tcp: p.clone().addScaledVector(z, tcpM).toArray(), hand: holdKey, gripLift};
    },
    views: Object.keys(VIEWS),
    meshOk,
    setGhost(on) { showGhost = !!on; rebuildBlocks(); },
    setRobotVisible(on) { showRobot = !!on; robot.visible = showRobot; if (lastSnap) updateRobot(lastSnap); },
    async setScene(sc) {
      lastScene = sc;
      if (sc && Number(sc.board_version) !== boardVersion) {
        board = await fetch('/api/watch/board').then((r) => r.json()).catch(() => board);
        buildBoard(board);
        boardVersion = Number(sc.board_version);
      }
      rebuildBlocks();
      if (lastSnap) updateRobot(lastSnap);
    },
    setSnapshot(snap) {
      lastSnap = snap;
      if (`${active?.step_order ?? ''}:${activeState()}` !== holdKey) rebuildBlocks();
      updateRobot(snap);
    },
  };
}
