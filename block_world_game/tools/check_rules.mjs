// block-world/index.html 의 규칙 로직을 그대로 꺼내 브라우저 없이 검사합니다.
// 사용: node tools/check_rules.mjs   (Node 18+)
//  1) 예시 집을 게임과 같은 판정(plan)으로 하나씩 놓아 검사하고 examples/sample-house.json 을 다시 만듭니다.
//  2) 기록된 사례를 기대 결과와 비교합니다. 하나라도 다르면 종료 코드 1.
// 규칙을 바꾸면 이 파일의 기대 결과도 같이 고칩니다.
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
const root = path.join(path.dirname(fileURLToPath(import.meta.url)), '..');
const src = fs.readFileSync(path.join(root, 'block-world/index.html'), 'utf8');
const cut = (a, b) => { const i = src.indexOf(a), j = src.indexOf(b, i); if (i < 0 || j < 0) throw new Error('marker not found: ' + a); return src.slice(i, j); };
const code = [
  cut('// ── 실물 규격', '// ── 3D 기본'),
  cut('// ── 설치 판정', '// 고스트'),
  cut('// 저장 형식', 'function save()'),
  cut('function fromData', '// 모달'),
  cut('function sampleHouse', "$('sample')"),
].join('\n');
const api = new Function(`${code}
return {TYPES,RULES,plan,sampleHouse,exportData,fromData,sel,
  add(b){blocks.set(b.id,b);nextId=Math.max(nextId,b.id+1);for(const[x,y]of cells(b)){const k=ck(x,y);if(!col.has(k))col.set(k,new Set());col.get(k).add(b.id)}},
  reset(){blocks.clear();col.clear();nextId=1;for(const r of RULES)r.on=true;reorder()},reorder};`)();

// 게임의 마우스 설치와 같은 판정 경로(plan)로 놓기. 통과하면 판에 추가
const place = o => {
  Object.assign(api.sel, { type: o.type, color: o.color || 'red', rot: o.rot || 0 });
  const r = o.rot || 0, w = o.type === '3x2' ? (r === 90 ? 2 : 3) : 2, d = o.type === '3x2' && r === 90 ? 3 : 2;
  const { c, why } = api.plan(o.x + w / 2, o.y + d / 2);
  if (!why.length) { delete c.sol; api.add(c); api.reorder(); }
  return { c, why };
};
// 규칙 검사 없이 판에 넣기 (옛 저장본·손으로 고친 JSON 흉내)
const inject = list => { for (const b of api.fromData(list)) api.add(b); api.reorder(); };
const rule = id => api.RULES.find(r => r.id === id);

let pass = 0, fail = 0;
const check = (name, ok, got) => { if (ok) pass++; else { fail++; console.log(`✗ ${name}\n   결과: ${got}`); } };

// ── 1. 예시 집 ──
api.reset();
const house = api.sampleHouse();
const blocked = house.map(b => place({ type: b.type, color: b.color, x: b.x, y: b.y, rot: b.rot })).filter(q => q.why.length);
const out = api.exportData();
check('예시 집 42개 모두 설치', house.length === 42 && !blocked.length, blocked.map(q => q.why[0]).join(' / ') || house.length + '개');
check('예시 집 robot_ready', out.robot_ready && !out.violations.length, JSON.stringify(out.violations ?? '(violations 없음)'));
fs.mkdirSync(path.join(root, 'examples'), { recursive: true });
fs.writeFileSync(path.join(root, 'examples/sample-house.json'), JSON.stringify(out, null, 1) + '\n');

// ── 2. 설치 판정 ──
// steps: [type, x, y, rot]. expect: 단계별 'ok' 또는 차단 이유에 들어 있어야 할 글자. 생략한 단계는 'ok'
// press: 마지막 블록의 press 칸 수
const P = [
  { name: 'ㅁ자 벽을 귀퉁이로 마무리', steps: [['2x2',4,4],['2x2',6,4],['2x2',8,4],['2x2',8,6],['2x2',8,8],['2x2',6,8],['2x2',4,8],['2x2',4,6]] },
  { name: '2×2 네 개로 꽉 찬 4×4', steps: [['2x2',4,4],['2x2',6,4],['2x2',4,6],['2x2',6,6]], expect: { 4: '어떤 순서로 놓아도' } },
  // 아래층 지붕(1.5층 높이)이 이미 놓인 2층 블록의 손가락 자리를 X 양쪽과 Y 한쪽에서 막음 (지붕이 먼저 조립되므로)
  { name: '아래층 지붕이 위층 블록 파지를 막음', steps: [['2x2',4,4],['2x2',4,4],['slope',2,4,0],['slope',6,4,0],['slope',4,2,0]], expect: { 5: '2층 블록을 잡을 공간을 막아요' } },
  // 지붕: 돌기 2칸만 받침, 경사면 2칸은 받침 아님
  // 지붕 1개 위 2×2는 돌기 2칸(한 변)만 받쳐짐 → 맨 위 블록으로는 허용
  { name: '지붕 1개 위 2×2 (돌기 2개, 맨 위)', steps: [['slope',4,4,0],['2x2',4,4]], press: 2 },
  { name: '지붕 1개(90°) 위 2×2 (돌기 2개, 맨 위)', steps: [['slope',4,4,90],['2x2',4,4]], press: 2 },
  { name: '지붕 1개 위 3×2 (경사면 2칸)', steps: [['slope',4,4,0],['3x2',4,4]], expect: { 2: '지붕 경사면' } },
  { name: '등 맞댄 지붕(Y) 위 2×2', steps: [['slope',4,4,0],['slope',4,6,180],['2x2',4,5]] },
  { name: '등 맞댄 지붕(X) 위 2×2', steps: [['slope',4,4,90],['slope',6,4,270],['2x2',5,4]] },
  { name: '골짜기(경사면끼리 마주봄) 위 2×2', steps: [['slope',4,4,270],['slope',6,4,90],['2x2',5,4]], expect: { 3: '돌기 2칸을 모두 덮어야' } },
  { name: '지붕 위 2×2를 경사면 쪽으로 비켜 놓기 (돌기 2개, 맨 위)', steps: [['slope',4,4,0],['slope',4,6,180],['2x2',4,4]], press: 2 },
  // 돌기 4개 이상 받침: 걸쳐 놓기
  { name: '2×2 위 3×2 한 칸 내밀기', steps: [['2x2',4,4],['3x2',4,4]], press: 4 },
  { name: '2×2 위 3×2(세로) 한 칸 내밀기', steps: [['2x2',4,4],['3x2',4,4,90]], press: 4 },
  { name: '엇갈린 2×2 두 개 위 3×2', steps: [['2x2',4,4],['2x2',6,5],['3x2',4,4]], press: 5 },
  { name: '한 칸 틈 위 3×2 다리', steps: [['2x2',4,4],['2x2',7,4],['3x2',5,4]], press: 4 },
  // 맨 위 2×2·지붕은 한 변 돌기 2개 받침 허용 (조건: 한 변, 지붕은 돌기 쪽, 그 위에 못 올림)
  { name: '2×2 위 2×2 한 칸 비켜 놓기 (돌기 2개, 맨 위)', steps: [['2x2',4,4],['2x2',5,4]], press: 2 },
  { name: '비켜 놓은 2×2 위에 또 올리기', steps: [['2x2',4,4],['2x2',5,4],['2x2',5,4]], expect: { 3: '받쳐진 칸 바로 위에만' } },
  // 2칸만 걸친 블록 위는 받쳐진 칸 바로 위만 밟으면 허용 (사용자 사진: 파란 2×2 기둥 위 노란 지붕 2개 + 2×2)
  { name: '기둥 위 등 맞댄 지붕 2개(각 2칸 걸침) 위 2×2', steps: [['slope',4,4,90],['slope',6,4,270],['2x2',5,4],['2x2',5,4],['slope',4,4,90],['slope',6,4,270],['2x2',5,4]] },
  { name: '그 2×2 위에 2×2 하나 더', steps: [['slope',4,4,90],['slope',6,4,270],['2x2',5,4],['2x2',5,4],['slope',4,4,90],['slope',6,4,270],['2x2',5,4],['2x2',5,4]] },
  { name: '걸친 2×2의 받쳐진 쪽 위 2×2', steps: [['2x2',4,4],['2x2',5,4],['2x2',4,4]], press: 2 },
  { name: '걸친 2×2의 떠 있는 쪽 위 2×2', steps: [['2x2',4,4],['2x2',5,4],['2x2',6,4]], expect: { 3: '받쳐진 칸 바로 위에만' } },
  { name: '비켜 놓은 2×2 위에 3×2 올리기', steps: [['2x2',4,4],['2x2',5,4],['3x2',5,4]], expect: { 3: '받쳐진 칸 바로 위에만' } },
  { name: '두 블록에 걸친 2×2(돌기 4개) 위에는 올리기 가능', steps: [['2x2',4,4],['2x2',6,4],['2x2',5,4],['2x2',5,4]] },
  { name: '대각선 2칸만 받쳐진 2×2', steps: [['2x2',4,4],['2x2',6,6],['2x2',5,5]], expect: { 3: '대각선' } },
  { name: '2×2 위 지붕 돌기 쪽 걸치기', steps: [['2x2',4,4],['slope',4,5,180]], press: 2 },
  { name: '2×2 위 지붕 경사면 쪽 걸치기', steps: [['2x2',4,4],['slope',4,5,0]], expect: { 2: '돌기 쪽 2칸' } },
  { name: '1칸만 받쳐진 2×2', steps: [['2x2',4,4],['2x2',5,5]], expect: { 2: '받쳐진 칸이 1개' } },
  { name: '2×2 위 3×2 두 칸 내밀기', steps: [['2x2',4,4],['3x2',5,4]], expect: { 2: '받쳐진 칸이 2개' } },
  // 높이 제한: 윗면 실제 높이 (일반 7층 = 133 mm)
  { name: '2×2 기둥 8개', steps: Array.from({ length: 8 }, () => ['2x2',4,4]), expect: { 8: '133 mm' } },
  { name: '6층 지붕 (윗면 123.5 mm)', steps: [...Array.from({ length: 5 }, () => ['2x2',4,4]), ['slope',4,4,0]] },
  { name: '7층 지붕 (윗면 142.5 mm)', steps: [...Array.from({ length: 6 }, () => ['2x2',4,4]), ['slope',4,4,0]], expect: { 7: '142.5 mm' } },
  { name: '5층 등 맞댄 지붕 위 2×2 두 개', steps: [...Array.from({ length: 4 }, () => [['2x2',4,4],['2x2',4,6]]).flat(), ['slope',4,4,0],['slope',4,6,180],['2x2',4,5],['2x2',4,5]], expect: { 12: '142.5 mm' } },
];
for (const t of P) {
  api.reset();
  const res = t.steps.map(([type, x, y, rot]) => place({ type, x, y, rot }));
  const bad = res.map((q, i) => {
    const want = (t.expect || {})[i + 1] || 'ok';
    const got = q.why.length ? q.why.join(', ') : 'ok';
    return want === 'ok' ? (got === 'ok' ? null : `${i + 1}번 차단: ${got}`) : (got.includes(want) ? null : `${i + 1}번 기대 "${want}", 결과 "${got}"`);
  }).filter(Boolean);
  if (t.press != null) { const n = (api.exportData().blocks.at(-1).press ?? []).length; if (n !== t.press) bad.push(`press ${n}칸 (기대 ${t.press})`); }
  check(t.name, !bad.length, bad.join(' / '));
}

// ── 3. 전체 재검사 (꺼 둔 규칙 포함, 규칙 없이 들어온 블록) ──
// why: violations 중 하나에 들어 있어야 할 글자. ready: robot_ready 기대값
const V = [
  { name: '돌기4 규칙 끄고 3×2 두 칸 내민 뒤 다시 켬', run() { rule('studs4').on = false; place({type:'2x2',x:4,y:4}); place({type:'3x2',x:5,y:4}); rule('studs4').on = true; }, why: '받쳐진 칸이 2개' },
  { name: '돌기4 규칙을 끈 채로 둬도 위반', run() { rule('studs4').on = false; place({type:'2x2',x:4,y:4}); place({type:'3x2',x:5,y:4}); }, why: '받쳐진 칸이 2개' },
  { name: '옛 저장본: 지붕 1개 위 3×2', run() { place({type:'slope',x:4,y:4}); inject([{id:2,type:'3x2',color:'red',x:4,y:4,layer:3,base_mm:28.5,rotation:0}]); }, why: '지붕 경사면' },
  { name: '옛 저장본: 걸친 2×2 위에 2×2', run() { place({type:'2x2',x:4,y:4}); place({type:'2x2',x:5,y:4}); inject([{id:3,type:'2x2',color:'red',x:5,y:4,layer:3,base_mm:38,rotation:0}]); }, why: '받쳐진 칸 바로 위에만' },
  { name: '손으로 고친 JSON: 공중 2×2', run() { inject([{id:1,type:'2x2',color:'red',x:4,y:4,layer:2,base_mm:19,rotation:0}]); }, why: '높이가 맞지 않아요' },
  { name: '판 밖 3×2', run() { inject([{id:1,type:'3x2',color:'red',x:22,y:4,layer:1,base_mm:0,rotation:0}]); }, why: '판 밖' },
  { name: '옛 저장본: 8층 2×2', run() { inject(Array.from({ length: 8 }, (_, i) => ({id:i+1,type:'2x2',color:'red',x:4,y:4,layer:i+1,base_mm:i*19,rotation:0}))); }, why: '133 mm' },
  { name: '그리퍼 규칙 끄고 꽉 찬 4×4', run() { rule('grip').on = false; for (const [x, y] of [[4,4],[6,4],[4,6],[6,6]]) place({type:'2x2',x,y}); }, why: '그리퍼가 들어갈 공간', ungrip: 4 },
  { name: '정상: 한 칸 내민 3×2', run() { place({type:'2x2',x:4,y:4}); place({type:'3x2',x:4,y:4}); }, ready: true },
];
for (const t of V) {
  api.reset(); t.run();
  const d = api.exportData(); d.violations ??= []; d.ungrippable ??= []; const ready = t.ready ?? false, bad = [];
  if (d.robot_ready !== ready) bad.push(`robot_ready ${d.robot_ready} (기대 ${ready})`);
  if (t.why && !d.violations.some(v => v.why.some(w => w.includes(t.why)))) bad.push(`"${t.why}" 위반 없음`);
  if (t.ungrip != null && d.ungrippable.length !== t.ungrip) bad.push(`ungrippable ${d.ungrippable.length}개 (기대 ${t.ungrip})`);
  if (d.blocks.some(b => d.ungrippable.includes(b.id) !== (b.grip === null))) bad.push('grip null과 ungrippable이 맞지 않음');
  check(t.name, !bad.length, bad.join(' / ') + ' · ' + JSON.stringify(d.violations));
}

console.log(`\n검사 ${pass + fail}개: 통과 ${pass}, 실패 ${fail}`);
if (fail) process.exitCode = 1;
