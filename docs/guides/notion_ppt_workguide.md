# 노션 & 발표자료(PPT) 작업 요령

> 이 문서는 hyeopdong-1 HMI 프로젝트의 **노션 정리**와 **발표자료(PPT) 작성**할 때
> 참고하는 작업 요령 모음이다. (2026-12-18 기준 합의 내용 정리)

---

## 1. 노션 작업 요령

### 1.1 자료 성격·범위
- **시연(demo) 지향**, **실제 구현 우선**(설계 문서가 아니라 코드에서 검증된 사실 기준).
- **디버깅/테스트 내용은 제외**.
- **MoveIt는 비강조** (시연에 포함되지 않음).
- PC는 **역할 기반 명명**: 메인 PC / 사용자 PC / 운영자 PC.
- 구조: **발표용 자료(이미지) + 상세 설명은 하위 페이지**.

### 1.2 페이지 구조 (현재)
- 루트: `hyeopdong-1` (`4394bff1-2b56-8001-918d-e939783bc148`)
- 개요: `시스템 아키텍처 (To-Be v2.0)` (`4394bff1-2b56-81f7-8ea6-ef651d67cfe5`)
- 하위: 노드 토폴로지 / 하드웨어 / 안전 / RBAC / 인터페이스 / **플로우차트(전용)**

### 1.3 플로우차트 규칙 (옵션 A 확정)
- 차트는 **평어(쉬운 말) 흐름만**: HTTP 코드·함수명·상태 용어·임계값 넣지 않음.
- 기술 세부사항은 각 차트 아래 **"🔧 구현 메모"** 섹션으로 분리.
- 개발자 메모는 인라인 유지("일단 그냥 두자").
- 소스: `/tmp/opencode/notion_arch/diagrams/*.mmd` (평어화 8개: 시나리오 4 + 알고리즘 4).

### 1.4 Notion API 사용 팁
- `replace_content`: **`new_str` 필수**(`content` 아님). `<page>` 태그 미보존 시 하위페이지 삭제됨.
- `update_content`: `content_updates:[{old_str, new_str}]`.
- `insert_content`: `content` + `position:{type, anchor}`.
- `notion-create-pages`: `pages:[{properties:{title}, content, icon, full_width}]` + `parent:{page_id}`.
- 마크다운 `**bold**`는 `<b>`로 변환됨. 인라인 코드는 `<code>` 태그 사용
  (템플릿 리터럴에서 백틱 회피).

### 1.5 이미지 업로드 파이프라인
1. mermaid 렌더:
   ```bash
   cd /tmp/opencode/notion_arch/mmd
   ./node_modules/.bin/mmdc -i ../diagrams/X.mmd -o ../diagrams/X.png \
     -p puppeteer-config.json -b white -s 2
   ```
2. 로컬 HTTP 서버: diagrams 디렉토리에서 `python3 -m http.server 8765`.
3. `notion-create-file-upload` → **수동 multipart POST**
   (Code Mode에 FormData/Blob 없음 → TextEncoder로 boundary 바이트 조립).
4. 결과 마크다운: `<image source="file-upload://<id>" />` (`suggested_markdown`).
5. 작업 후 서버 종료(포트 8765 반환).

---

## 2. 발표자료(PPT) 작업 요령

### 2.1 프레임
- **노션 = 정리용/참고**. **PPT = 나중에 노션 현재 내용을 바탕으로 + 설명·근거(실행 이력)·이미지**로 확장.
- PPT 작업 때 아래 이미지·근거 자료를 붙일 것.

### 2.2 계층별 상태 (PPT에서 다루는 핵심 토픽)
이 시스템의 상태 머신은 **3계층**:
| 계층 | 상태 머신 | 예 |
|---|---|---|
| 드라이버·제어기 | `DsrState` | STANDBY / EMERGENCY_STOP(6) / SAFE_OFF(3) / SAFE_STOP(5) … |
| 아비터 | `PackML` + `Lease` | IDLE / EXECUTE / HELD / ABORTING / ABORTED |
| 공정(FSM) | `block_fsm` | IDLE / PICKING / PLACING / VERIFYING … |

- **물리 E-STOP vs HMI E-STOP 구분은 별도 플로우차트가 아니라 이 "계층별 상태"에서 다룬다.**
  - 물리: 안전회로가 상태 변경 → 게이트웨이 `GetRobotState` 폴링으로 감지 (`on_dsr_state`).
  - HMI: 소프트웨어 정지 명령 직접 호출 (`gateway.estop(owner='hmi')`).
  - 도착지(ABORTED→복구)는 같되 트리거 경로가 다름.
- E-STOP 트리거(물리 버튼·안전 회로·안전 알람·연결 끊김·SW 정지)는 **"계층 간 전이"** 로 그리면 깔끔:
  `물리 버튼 → DsrState=6 → PackML ABORTED → FSM 중단 → 복구(수동)`.

### 2.3 발표용 이미지 후보 + 재현 방법
| 이미지 | 출처 자료 | 재현 방법 |
|---|---|---|
| 계층별 상태 다이어그램 | 로봇 상태/아키텍처 | mermaid (위 mmdc→PNG 파이프라인 그대로) |
| E-STOP 전파 시퀀스 | 안전/상태 | mermaid `sequenceDiagram` |
| 실행 이력·타임라인 | 근거/시연 | 실제 로그 발췌 (`~/.ros/log`, arbiter `_record` 이벤트) |
| HMI·웹 스크린샷 | 시연 | `:8609`/`:8610` 실행 후 캡처 (가상 브링업으로 충분) |

### 2.4 시연 5단계 모니터링
- `:8610/watch` 반영 (노션 시연 페이지에 이미 포함).

---

## 3. 공통 주의
- 코드는 **별도 브랜치**(`feat/group-bc-state-authority`)에 커밋, push 금지.
- `git add -A` 금지, 파일 명시적 스테이징. `config/station.yaml`은 커밋에서 의도적 제외.
- 미확정 항목은 "구현 시 확인" 검증 항목으로 기록.
- 사용자(협업자)가 스택을 직접 실행함 → 포트 12345/컨테이너명 선점하지 말 것.
