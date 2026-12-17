// parity_runner.mjs — 구 분류기(status_model.js)를 node(ES module)로 실행해 픽스처별 출력을 반환.
// 용도: parity 픽스처의 `old_output` 스냅샷 **재생성** 전용 (test_cell_state.py는 더 이상 실행하지 않음,
//       스냅샷을 임베드된 `old_output`과 비교). 구 분류기는 Stage 3에서 어댑터로 축소되므로
//       실행하려면 축소 이전(원본) status_model.js가 필요 — git revert로 복원한 뒤 사용.
// 사용: node parity_runner.mjs <fixtures.json> <status_model.js 경로(원본)>
// 출력: stdout에 JSON 배열 [{id, old}] (old = deriveStatusModel(inputs) 평면 객체)
import { readFileSync } from 'node:fs';
import { resolve } from 'node:path';

const [fixturesPath, modelPath] = process.argv.slice(2);
if (!fixturesPath || !modelPath) {
  process.stderr.write('usage: node parity_runner.mjs <fixtures.json> <status_model.js>\n');
  process.exit(2);
}

const fixtures = JSON.parse(readFileSync(fixturesPath, 'utf8'));
// status_model.js는 .js 확장자 + package.json type:module 부재 → CJS로 해석되어 export 구문 오류.
// 소스를 읽어 base64 data:text/javascript URL로 import하면 ES module로 강제 로드된다.
const src = readFileSync(resolve(modelPath), 'utf8');
const dataUrl = 'data:text/javascript;base64,' + Buffer.from(src, 'utf8').toString('base64');
const { deriveStatusModel } = await import(dataUrl);

const all = [...(fixtures.invariant || []), ...(fixtures.intentional || [])];
const results = all.map((f) => ({ id: f.id, old: deriveStatusModel(f.inputs) }));
process.stdout.write(JSON.stringify(results));