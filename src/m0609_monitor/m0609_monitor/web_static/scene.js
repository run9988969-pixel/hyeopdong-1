// 3D 화면. 좌표 단위는 m, 위쪽이 +Z.
import * as THREE from '/vendor/three.module.min.js';
import {OrbitControls} from '/vendor/OrbitControls.js';

const VIEWS = {'입체': [[2.35, -2.4, 1.45], [0.12, 0, 0.33]], '위': [[0.1, -0.001, 3.6], [0.1, 0, 0.3]],
  '앞': [[3.5, 0, 0.45], [0, 0, 0.45]], '옆': [[0.15, -3.5, 0.45], [0.15, 0, 0.45]]};
const AX = ['#eb5a5b', '#2fbf4a', '#4f8dff'], TRAIL_SEC = 20, TRAIL_MAX = 2000;

async function loadMesh(id) {
  const res = await fetch(`/mesh/${id}`);
  if (!res.ok) throw new Error(`mesh ${id}`);
  const buf = await res.arrayBuffer(), [nv, nt] = new Uint32Array(buf, 0, 2), g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.BufferAttribute(new Float32Array(buf, 8, nv * 3), 3));
  g.setAttribute('normal', new THREE.BufferAttribute(new Float32Array(buf, 8 + nv * 12, nv * 3), 3));
  g.setIndex(new THREE.BufferAttribute(new Uint32Array(buf, 8 + nv * 24, nt * 3), 1));
  return g;
}
const vec = a => new THREE.Vector3(...a);
const arrow = (color, len = 0.15) => new THREE.ArrowHelper(new THREE.Vector3(1, 0, 0), new THREE.Vector3(), len, color, len * 0.25, len * 0.13);
const line = (pts, color, opacity = 1, Kind = THREE.Line) => new Kind(new THREE.BufferGeometry().setFromPoints(pts),
  new THREE.LineBasicMaterial({color, transparent: opacity < 1, opacity}));
const circle = (color, opacity) => line(Array.from({length: 121}, (_, i) => new THREE.Vector3(Math.cos(i * Math.PI / 60), Math.sin(i * Math.PI / 60), 0)), color, opacity);

export async function createScene(model) {
  const box = document.getElementById('scene');
  const renderer = new THREE.WebGLRenderer({antialias: true});
  renderer.setPixelRatio(Math.min(devicePixelRatio || 1, 2));
  renderer.localClippingEnabled = true;
  const scene = new THREE.Scene(), camera = new THREE.PerspectiveCamera(23, 1, 0.05, 30);
  scene.background = new THREE.Color('#17191b');
  camera.up.set(0, 0, 1);
  scene.add(new THREE.HemisphereLight('#ffffff', '#555b60', 1.3));
  for (const [p, k] of [[[2, -1.5, 3], 1.8], [[-2, -2, 1.5], 0.7], [[0, 3, 2], 0.7]]) {
    const l = new THREE.DirectionalLight('#ffffff', k);
    l.position.set(...p);
    scene.add(l);
  }
  const controls = new OrbitControls(camera, renderer.domElement);
  controls.minDistance = 1.2;
  const view = n => { camera.position.set(...VIEWS[n][0]); controls.target.set(...VIEWS[n][1]); controls.update(); dirty = true; };

  // 버튼으로 켜고 끄는 묶음
  const layers = {};
  for (const [key, title, color] of [['tcp', 'TCP 축', '#ffffff'], ['base', '베이스 좌표계', '#aab3b9'], ['trail', '이동 궤적', '#f2a600'],
    ['reach', '도달 한계', '#338ced'], ['force', '외력', '#e24d8b'], ['grid', '바닥 격자', '#6b747b']]) {
    const g = layers[key] = new THREE.Group();
    scene.add(g);
    const b = document.createElement('button'), dot = document.createElement('i');
    dot.style.background = color;
    b.append(dot, title);
    b.setAttribute('aria-pressed', 'true');
    b.onclick = () => { g.visible = !g.visible; b.setAttribute('aria-pressed', g.visible); dirty = true; };
    document.getElementById('layers').append(b);
  }
  for (const n of Object.keys(VIEWS)) {
    const b = document.createElement('button');
    b.textContent = n;
    b.onclick = () => view(n);
    document.getElementById('views').append(b);
  }

  // 로봇
  const ids = [...new Set(model.visuals.map(v => v.mesh))];
  const geo = Object.fromEntries(await Promise.all(ids.map(async i => [i, await loadMesh(i)])));
  const robot = new THREE.Group(), mats = [], links = {};
  robot.visible = false;
  scene.add(robot);
  for (const v of model.visuals) {
    if (!links[v.link]) {
      links[v.link] = new THREE.Group();
      links[v.link].matrixAutoUpdate = false;
      robot.add(links[v.link]);
    }
    const mat = new THREE.MeshStandardMaterial({color: v.color, roughness: 0.55, metalness: 0.05, side: THREE.DoubleSide});
    const m = new THREE.Mesh(geo[v.mesh], mat);
    m.matrixAutoUpdate = false;
    m.matrix.fromArray(v.origin);
    links[v.link].add(m);
    mats.push(mat);
  }

  // 바닥 격자, 베이스 좌표계
  for (const major of [false, true]) {
    const pts = [];
    for (let i = -10; i <= 10; i++) if ((i % 5 === 0) === major) {
      const k = i / 10;
      pts.push(vec([k, -1, 0]), vec([k, 1, 0]), vec([-1, k, 0]), vec([1, k, 0]));
    }
    layers.grid.add(line(pts, major ? '#4a5157' : '#2f3438', 1, THREE.LineSegments));
  }
  layers.grid.position.z = model.floor;
  AX.forEach((c, i) => { const a = arrow(c, 0.19); a.setDirection(new THREE.Vector3().setComponent(i, 1)); layers.base.add(a); });

  // TCP 축
  const tcp = new THREE.Group(), drop = line([vec([0, 0, 0]), vec([0, 0, 1])], '#9aa4ab');
  tcp.matrixAutoUpdate = false;
  AX.forEach((c, i) => { const a = arrow(c); a.setDirection(new THREE.Vector3().setComponent(i, 1)); tcp.add(a); });
  const ball = new THREE.Mesh(new THREE.SphereGeometry(0.01, 20, 14), new THREE.MeshBasicMaterial({color: '#ffffff', depthTest: false}));
  ball.renderOrder = 5;
  tcp.add(ball);
  layers.tcp.add(tcp, drop);

  // 외력 화살표
  const force = arrow('#e24d8b', 0.2);
  layers.force.add(force);

  // 도달 한계
  const clip = [new THREE.Plane(new THREE.Vector3(0, 0, 1), -model.floor)], dome = new THREE.Group();
  dome.add(new THREE.Mesh(new THREE.SphereGeometry(model.r_max, 64, 40),
    new THREE.MeshBasicMaterial({color: '#338ced', transparent: true, opacity: 0.09, side: THREE.BackSide, depthWrite: false, clippingPlanes: clip})));
  for (let k = 0; k < 12; k++) {
    const a = k * Math.PI / 12, pts = [];
    for (let i = 0; i <= 120; i++) {
      const t = i * Math.PI / 60;
      pts.push(vec([Math.cos(t) * Math.cos(a), Math.cos(t) * Math.sin(a), Math.sin(t)]).multiplyScalar(model.r_max));
    }
    const l = line(pts, '#338ced', 0.16);
    l.material.clippingPlanes = clip;
    dome.add(l);
  }
  const level = circle('#338ced', 1), foot = circle('#338ced', 0.6);
  layers.reach.add(dome, level, foot);

  // 이동 궤적
  const tg = new THREE.BufferGeometry(), arr = new Float32Array(TRAIL_MAX * 3);
  tg.setAttribute('position', new THREE.BufferAttribute(arr, 3));
  const trail = new THREE.Line(tg, new THREE.LineBasicMaterial({color: '#f2a600'}));
  trail.frustumCulled = false;
  layers.trail.add(trail);
  let pts = [], calibrated = null;

  for (const o of [tcp, drop, force, dome, level, foot, trail]) o.visible = false;

  let dirty = true;
  controls.addEventListener('change', () => { dirty = true; });
  const resize = () => {
    const w = box.clientWidth, h = box.clientHeight;
    if (!w || !h) return;
    renderer.setSize(w, h);
    camera.aspect = w / h;
    camera.zoom = Math.min(1, w / h / 1.1);      // 세로로 긴 화면(휴대폰)에서 로봇이 잘리지 않게
    camera.updateProjectionMatrix();
    dirty = true;
  };
  box.append(renderer.domElement);
  new ResizeObserver(resize).observe(box);
  resize();
  view('입체');
  renderer.setAnimationLoop(() => { if (dirty) { dirty = false; renderer.render(scene, camera); } });

  function ring(o, r, z) {
    const rr = model.r_max ** 2 - (z - r.center[2]) ** 2;
    o.visible = rr > 0;
    if (rr > 0) { o.position.set(r.center[0], r.center[1], z); o.scale.setScalar(Math.sqrt(rr)); }
  }

  return {
    update(s) {         // s가 null이면 서버와 끊긴 상태
      dirty = true;
      const live = !!s?.connected;
      for (const m of mats) { m.opacity = live ? 1 : 0.35; if (m.transparent === live) { m.transparent = !live; m.needsUpdate = true; } }
      if (!live) { force.visible = false; pts = []; trail.visible = false; }
      if (!s) return;
      robot.visible = !!s.fk;
      for (const [n, g] of Object.entries(links)) if (s.fk?.[n]) { g.matrix.fromArray(s.fk[n]); g.matrixWorldNeedsUpdate = true; }
      tcp.visible = drop.visible = !!s.tcp;
      dome.visible = !!s.reach;
      if (!s.tcp) { level.visible = foot.visible = false; return; }
      const p = vec(s.tcp.slice(12, 15));
      tcp.matrix.fromArray(s.tcp);
      tcp.matrixWorldNeedsUpdate = true;
      drop.position.set(p.x, p.y, model.floor);
      drop.scale.z = Math.max(0.001, p.z - model.floor);
      if (s.reach) { dome.position.fromArray(s.reach.center); ring(level, s.reach, p.z); ring(foot, s.reach, model.floor + 0.001); }
      force.visible = live && s.force_fresh && s.force_mag >= 1;
      if (force.visible) {
        const len = Math.min(0.45, 0.12 + s.force_mag / 50 * 0.24);
        force.position.copy(p);
        force.setDirection(vec(s.force.slice(0, 3)).normalize());
        force.setLength(len, 0.06, 0.035);
      }
      if (s.tcp_calibrated !== calibrated) { pts = []; calibrated = s.tcp_calibrated; }   // TCP 기준이 바뀌면 잇지 않는다
      if (live && (!pts.length || p.distanceTo(pts[pts.length - 1].p) > 0.002)) pts.push({t: s.t, p});
      while (pts.length && (s.t - pts[0].t > TRAIL_SEC || pts.length > TRAIL_MAX)) pts.shift();
      pts.forEach((q, i) => q.p.toArray(arr, i * 3));
      tg.attributes.position.needsUpdate = true;
      tg.setDrawRange(0, pts.length);
      trail.visible = pts.length > 1;
    },
  };
}
