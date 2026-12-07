# Selective Hybrid 재호출 정책 분석 · 개선 · 규모 확장 파일럿 — 최종 연구 결과 보고서 (2026-12-07)

> **모두 개발용(DEV) 근거입니다.** 로봇 수마다 DEV 인스턴스가 1개(64대는 STRESS 1개)뿐입니다. 같은 인스턴스를 반복 실행한 것은 wall-clock 편차를 재기 위한 것이고 독립 표본으로 세지 않았습니다. Validation과 held-out Test 데이터는 만들지도, 실행하지도 않았습니다. 이 보고서의 어떤 수치도 성공률이나 일반화 성능이 아닙니다.

- 작업 위치: worktree `../MAPF_eval_selective8`, 로컬 브랜치 `analysis/selective8-recall` (팀원 커밋 `b7fa608` 기준)
- **미커밋**입니다. upstream은 해제해 두었습니다(`git branch --unset-upstream`).
- 실행 환경
  - IL: `checkpoints/cnn_navhint.pt` (sha256 `eb92f2f7…`)
  - CBS: atb033 `89f69e1` (clean)
  - `PYTHONHASHSEED=0`, venv `../alpha2_test_env` (Python 3.13.14)
- 증거: `docs/evidence/dec07_followup/` (요약 CSV/JSON, 배치별 runs/manifest/log, 그래프, 분석 JSON, provenance)
  - 원본 실행 로그 전체: `docs/evidence/dec07_followup_final_logs.zip` (F1~F5, 1677개 파일)
  - 개발 이력과 재현 로그: `docs/evidence/dec07_followup_dev_history_logs.zip` (2204개 파일)
- 결과 전체 표(83개 설정, 177회 실행): `docs/evidence/dec07_followup/summary_tables.md`, `summary.csv`, `summary.json`

---

## 0. 한눈에 보기

| 질문 | 답 (근거) |
|---|---|
| 기존 8대 Selective는 왜 실패했나 | 에피소드 전체 기준 호출 한도 2회 때문입니다. 서로 무관한 국소 교착이 3번 생겼습니다 (§2) |
| 개선 Selective는 왜 성공했나 | **쿨다운 유예**와 한도 4 이상이 함께 있어서입니다. 한도만 올리면 7/8, 진행 인지 정책만으로도 7/8입니다 (§2, §3) |
| 8대에서 Global보다 나은가 | 재계획 로봇 수 합만 적습니다(10 vs 16). Makespan 25 vs 21, 누적 CBS 시간 1283 vs 734 ms로 **Global이 낫습니다** (§3) |
| 16대 | WH16-A는 개선 Selective가 24 step, 같은 예산의 Global이 32 step으로 성공했습니다. WH16-B(통로 폭 1)는 CBS를 쓰는 방법이 모두 solver timeout이었습니다 (§4) |
| 32대, 64대 | 모든 방법이 실패했습니다. CBS 방법은 첫 요청에서 solver timeout, IL과 Safety-only는 160 step TIMEOUT입니다 (§4) |
| 큰 첫 그룹(14/16, 30/32)의 원인 | 작고 독립적인 WFG 그룹 여러 개를 **L0에서 합집합**으로 묶었기 때문입니다. 확장이나 연쇄 때문이 아닙니다 (§5) |
| 실제로 실행된 충돌 | 177회 실행 모두 **0** (vertex와 edge 모두) |

---

## 1. 최종 실험 검증

### 1.1 종료 상태
`docs/evidence/dec07_followup/status.txt`에 `F1 exit 0 … F5 exit 0, ALL_DONE`이 기록되어 있습니다.

| 배치 | 내용 | 인스턴스 | 설정 수 × 반복 | 실행 수 | 실행 오류 |
|---|---|---|---|---|---|
| F1 | 8대 호출 한도·정책 민감도 | WH8-A | 23 × 3 | 69 | 0 |
| F2 | 2·4·8대 알고리즘 비교 | corridor_bay n2, bottleneck n4, WH8-A | 8 × 3 × 3 | 72 | 0 |
| F3 | 16대 | WH16-A, WH16-B | 8 × 2 | 16 | 0 |
| F4 | 32대 | WH32-A, WH32-B | 7 × 2 | 14 | 0 |
| F5 | 64대 STRESS | WH64-A | 6 | 6 | 0 |

- 3회 반복한 설정은 모두 동작이 완전히 같았습니다(`behaviour_consistent=True`). 종료 상태, step, 그룹, 시도 순서가 같고 latency만 달랐습니다.
- 반복 실행은 **표본 수에 넣지 않았습니다.**

### 1.2 지표 정의
| 지표 | 정의 |
|---|---|
| Makespan | SUCCESS일 때의 step 수. 실패한 실행의 "종료 t"는 makespan과 다른 의미이므로 따로 표기 |
| 실행 충돌 | 궤적에서 실제로 같은 칸을 차지했거나 자리를 맞바꾼 횟수 |
| 차단 | 시뮬레이터가 막은 예상 충돌 수(vertex/edge) |
| 요청 | 에피소드 단위의 재계획 요청 수 |
| 시도 | L0/L1/G 단계별 solver 호출 수 |
| 누적 CBS ms | `replan_with_status`의 wall-clock 구간 합. 실패한 시도와 프로세스·입출력 비용 포함 (§5.6) |

### 1.3 핵심 결과 표 (전체는 `summary_tables.md`)

**F2 — 2·4·8대 비교** (3회 반복, 누적 CBS ms는 중앙값 [최소–최대])

| 로봇 | 방법 | 결과 | 도달 | Makespan | 요청/시도 | 부분/G | 요청당 재계획 | 시도 로봇 합 | 누적 CBS ms | 전체 실행 ms |
|---|---|---|---|---|---|---|---|---|---|---|
| 2 | IL-only | TIMEOUT | 0/2 | – | 0 | – | – | 0 | 0 | 647 |
| 2 | Safety-only | TIMEOUT | 0/2 | – | 0 | – | – | 0 | 0 | 591 |
| 2 | Pure CBS | SUCCESS | 2/2 | 12 | 1/1 | 전체 | 2 | 2 | 461 [359–488] | 975 |
| 2 | Global | SUCCESS | 2/2 | 13 | 1/1 | 전체 | 2 | 2 | 513 [354–532] | 1082 |
| 2 | Selective 기존 | SUCCESS | 2/2 | 13 | 1/1 | **0/1 (G)** | 2 | 2 | 385 [371–418] | 830 |
| 2 | Selective 개선 | SUCCESS | 2/2 | 13 | 1/1 | **0/1 (G)** | 2 | 2 | 376 [370–381] | 735 |
| 4 | IL-only / Safety-only | TIMEOUT | 0/4 | – | 0 | – | – | 0 | 0 | 877 / 921 |
| 4 | Pure CBS | SUCCESS | 4/4 | 14 | 1/1 | 전체 | 4 | 4 | 2846 [2763–2934] | 3306 |
| 4 | Global | SUCCESS | 4/4 | 16 | 2/2 | 전체 | 4,4 | 8 | 2696 [2601–2751] | 3160 |
| 4 | Selective 기존 | SUCCESS | 4/4 | 16 | 2/2 | **0/2 (G)** | 4,4 | 8 | 2724 [2536–2781] | 3114 |
| 4 | Selective 개선 | SUCCESS | 4/4 | 16 | 2/2 | **0/2 (G)** | 4,4 | 8 | 2719 [2662–2782] | 3142 |
| 8 | IL-only / Safety-only | TIMEOUT | 1/8 | – | 0 | – | – | 0 | 0 | 799 / 750 |
| 8 | Pure CBS | SUCCESS | 8/8 | 13 | 1/1 | 전체 | 8 | 8 | 1327 [1279–1402] | 1615 |
| 8 | Global | SUCCESS | 8/8 | 21 | 2/2 | 전체 | 8,8 | 16 | 734 [722–785] | 1140 |
| 8 | Selective 기존 | **SAFE_STOP** (호출 한도 초과) | 6/8 | – (종료 t=17) | 2/2 | 2/0 | 3,3 | 6 | 766 [692–785] | 1132 |
| 8 | **Selective 개선** | **SUCCESS** | 8/8 | 25 | 4/4 | **4/0** | 3,3,2,2 | 10 | 1283 [1271–1303] | 1607 |
| 8 | Global, 같은 예산 (PA6+유예) | SUCCESS | 8/8 | 21 | 2/2 | 전체 | 8,8 | 16 | 740 [706–754] | 1117 |

- **2대와 4대의 Selective(기존·개선 모두)는 부분 재계획을 하지 않았습니다.** ladder의 G 단계, 즉 전체 로봇 CBS를 실행했습니다. 로그로 다시 확인한 결과 L0이 전체 로봇과 같아서(`EQUALS_ALL_AGENTS`) 건너뛰었습니다.

---

## 2. 8대: 기존 Selective의 실패 원인과 개선 Selective의 성공 원인

그림: `figures/fig5_n8_event_panels.png`(사건별 위치와 그룹), `fig6_goal_reach_over_time.png`(왼쪽 패널), `fig1_n8_call_cap_sensitivity.png`

| t | 사건 (로그 재구성과 실행 기록 일치) | 기존 (한도 2) | 개선 (PA6+유예) |
|---|---|---|---|
| 4 | 3열 통로에서 1·2·5가 마주침. WFG 그룹 {1,2,5} | L0 CBS 성공 | 같음 |
| 12 | 도착 행에서 1·3이 경합. 3의 목표 칸에 0이 있어 L0 SKIP | L1 {0,1,3} 성공 | 같음 |
| 12 | 상단 행에서 4·6이 IL로 정면 진입. 2회차 실행 중에는 그룹 밖이라 대기 | – | – |
| 17 | 4↔6 자리 교환이 partial trigger로 감지됨 | **호출 한도 2 초과 → SAFE_STOP (6/8)** | L0 {4,6} CBS 성공. 단 `h_exec=3`이라 6은 (1,2)까지만 이동 |
| 21 | 6이 5의 목표 칸 (0,2)로 가려다 막힘(5가 이미 그 칸에 서 있음). 1 step 만에 전체 상태 반복 | – | 쿨다운(2) 안의 트리거 → 기존 규칙이면 SAFE_STOP, **유예 시 보류** |
| 22 | 쿨다운이 끝난 뒤 기존 검사를 모두 다시 적용 | – | L0 {5,6} CBS 성공 |
| 25 | | | **SUCCESS 8/8** |

- 한도만 올렸을 때(F1)
  - 한도 3: t=21에서 한도 초과로 정지 (7/8)
  - 한도 4·6·8: t=21에서 쿨다운 위반으로 정지 (7/8)
- 유예를 켜고 한도를 4·6·8로 두면 SUCCESS(25 step)입니다. 한도 2·3이면 유예가 있어도 한도에 걸립니다.
- 진행 인지 정책(PA6, PA8) 단독은 7/8로 **효과가 없었습니다**.
- 따라서 이 인스턴스에서 결과를 바꾼 것은 **쿨다운 유예와 한도 4 이상**의 조합입니다. 최소 한도 4는 인스턴스 1개로 정한 값입니다.

---

## 3. 개선 정책 정의 (모두 DEV opt-in, 기본값 꺼짐)

| 항목 | 기존 | 진행 인지 `progress_recall` (`src/hybrid/progress_recall.py`) | 쿨다운 유예 `defer_cooldown` |
|---|---|---|---|
| 적용 값 | `max_cbs_calls=2`, 쿨다운 2, 누적 60 s | 절대 상한 `max_cbs_calls` = 6(또는 8), 무진전 연속 호출 ≤ 2, 사건당 ≤ 2 | on/off |
| 진전 판정 | – | 모든 로봇의 정적 BFS 목표거리 합이 **이전 호출 시점들의 최솟값보다 엄격히 작을 때만** 진전 | – |
| 무한 루프 방지 | – | 왕복·상태 반복으로는 최솟값을 깰 수 없음. 목표 이탈은 거리 합을 키움. 절대 상한·누적 시간·같은 상태 금지 검사는 그대로 유지 | 보류는 한 번에 1개, 쿨다운이 끝날 때 한 번만 다시 검사 |
| 사건 구분 | – | (트리거 종류, 그룹 로봇). FULL_REPEAT은 (종류, 아직 목표에 못 간 로봇) | – |
| 안전장치 | – | 기존 검사 **뒤에** 거부를 추가만 함 | 쿨다운 안에서는 호출하지 않음 |

- 기존 Path Guard, 충돌 검증, 외부 로봇 WAIT, SAFE_STOP 시 무이동 규칙은 **변경하지 않았습니다**. 기존 줄 삭제 4줄은 모두 같은 호출에 선택 인자를 추가한 형태로 대체한 것입니다.
- 비교 기준: "같은 예산의 Global" = `GLOBAL_PA6_DEFER` (같은 가드와 같은 유예)
  - 8대: Global N2와 동작이 같습니다 (21 step, 호출 2).
  - 16대 WH16-A: 기존 Global은 15/16에서 한도 초과로 정지했고, 같은 예산의 Global은 SUCCESS 32 step(호출 3)입니다.
  - **즉 WH16-A에서는 개선 예산만으로도 Global이 성공합니다.**

---

## 4. 규모 확장 결과 (F3~F5, 각 1회 실행)

인스턴스는 생성 **전에** 사전 등록했습니다(`scenarios/warehouse_v3_scale_dev/prereg_scale_v0.json`, seed 31/32, 교체 금지). 같은 seed로 다시 생성하면 바이트까지 동일했습니다.

| 인스턴스 | 역할 | 격자 | 장애물 비율 | 로봇 밀도 | 통로 폭 | 폭 1 칸 수 | IL OOD | 최단 makespan 하한 |
|---|---|---|---|---|---|---|---|---|
| WH8-A | DEV | 9×8 | 8.3% | 12.1% | 2 | 0 | IN_RANGE | (기존) |
| WH16-A | DEV | 9×11 | 9.1% | 17.8% | 2 | 0 | OOD_TAIL | 15 |
| WH16-B | DEV | 11×9 | 20.2% | 20.3% | **1** | 25 | OOD_TAIL | 16 |
| WH32-A | DEV | 10×17 | 11.8% | 21.3% | 2 | 0 | OOD_TAIL | 23 |
| WH32-B | DEV | 11×17 | 21.4% | 21.8% | **1** | 45 | OOD_TAIL | 23 |
| WH64-A | STRESS | 10×32 | 12.5% | 22.9% | 2 | 0 | OOD_TAIL | 36 |

| 인스턴스 | IL-only | Safety-only | Pure CBS | Global (기존) | Global (같은 예산) | Selective 기존 | Selective 개선 |
|---|---|---|---|---|---|---|---|
| WH16-A | T/O 2/16 | T/O 2/16 | SAFE_STOP solver timeout | 한도 초과 정지 **15/16** (t=28) | **SUCCESS 32** | 한도 초과 정지 11/16 (t=15) | **SUCCESS 24** |
| WH16-B | T/O 0/16 | T/O 0/16 | solver timeout | solver timeout (t=8) | 같음 | G solver timeout (t=2) | 같음 |
| WH32-A | T/O 2/32 | T/O 2/32 | solver timeout | solver timeout (t=15) 2/32 | 같음 | L0 30대 timeout → G timeout (t=5) | 같음 |
| WH32-B | T/O 0/32 | T/O 0/32 | solver timeout | solver timeout (t=5) | 같음 | G solver timeout (t=2) | 같음 |
| WH64-A | T/O 0/64 | (실행 안 함) | solver timeout | solver timeout (t=4) | 같음 | G solver timeout (t=4) | 같음 |

**WH16-A 비교** (그림 `fig6` 오른쪽 패널)

| 방법 | 결과 | 요청 / 시도 | 누적 CBS |
|---|---|---|---|
| 개선 Selective | SUCCESS 24 step | 요청 4, 시도 5 | 22.1 s |
| 같은 예산 Global | SUCCESS 32 step | 호출 3 | 5.5 s |

- 개선 Selective는 Makespan이 더 짧고, 같은 예산 Global은 CBS 시간이 1/4입니다.
- Selective 시간의 대부분은 첫 요청에서 쓰였습니다. L0 14대가 timeout(약 9.6 s)된 뒤 G 16대가 성공(약 11~13 s)했습니다. 이후 요청의 그룹은 5·5·4대이고 각 0.3~0.5 s였습니다.

**실패 원인 요약**
- 32대와 64대: CBS를 쓰는 방법은 모두 **첫 요청에서 solver timeout**입니다(Pure·Global 30 s, Selective L0 10 s / G 20 s). 첫 요청이 사실상 전체 로봇 문제였기 때문입니다(§5).
- IL-only와 Safety-only는 8대부터 이미 실패합니다(WH8-A는 IN_RANGE인데도 1/8). 따라서 32·64대의 IL 실패를 OOD만으로 설명할 수는 없습니다.
- WH16-B: Selective의 L0는 2대로 작았지만 `GOAL_UNREACHABLE_WITH_OUTSIDE_HELD` 판정으로 건너뛰었습니다(§5.4). 그 뒤 G 16대가 timeout되었습니다.

그림: `fig4_scale_goal_reach.png`, `fig3_replan_ratio.png`

---

## 5. 병목 분석 (코드 변경 없이, 기존 로그만 사용)

방법: `scripts/analyze_wfg_groups_dev.py` (읽기 전용)
- 각 실행의 `*_steps.csv`에서 트리거 시점의 이전 위치, 의도 위치, `blocked`(conflict_type ≠ none)를 읽었습니다. 이는 ShadowMonitor 입력과 같습니다.
- **수정하지 않은** `build_wfg`와 `SelectivePlanner._level_plans`로 WFG와 L0/L1/G를 다시 계산했습니다.
- 재구성한 트리거 88개 중 solver가 호출된 76개가 **모두 실제 기록된 그룹과 일치**했습니다. 나머지 12개는 거부되거나 보류된 트리거입니다.
- 결과 파일: `analysis` → `docs/evidence/dec07_followup/wfg_group_analysis.json`, `trigger_group_vs_union.json`

### 5.1 WFG 구성 규칙 (`src/hybrid/wfg.py`, rule `wfg-candidate-v0`)
- 노드는 로봇입니다.
- edge 종류
  - `swap`: 두 로봇이 자리를 맞바꾸려 함
  - `occupy`: a가 b의 칸으로 가려 함. b가 움직이는 중이어도 edge를 만들며, 코드에 PENDING T7로 표시된 보수적 규칙입니다
  - `contest`: 두 로봇이 같은 칸을 노림
- **그룹** = 무방향 edge 그래프의 연결 성분 중 2대 이상이고 막힌 로봇이 하나 이상 있는 것
- **L0** = 모든 그룹의 **합집합** (`selective_safety.l0_union_group`)
- **L1** = L0에, L0 로봇의 목표 칸에 서 있는 외부 로봇을 1단계 추가
- 단계 skip 조건: 그룹이 비었을 때, 전체 로봇과 같을 때, 이전 단계와 같을 때, 목표 칸이 외부 로봇에 막혔을 때, 외부 로봇을 세워 둔 상태로 목표에 갈 수 없을 때(BFS)

### 5.2 초기 그룹이 큰가, 확장에서 커지나 → **둘 다 아니고 "합집합" 때문입니다**

| 트리거 | 로봇 | 막힌 로봇 | edge (종류별) | WFG 그룹 수 | 그룹 크기 | 트리거가 지목한 그룹 | L0 (합집합) | L1 | 실제 첫 solver 호출 |
|---|---|---|---|---|---|---|---|---|---|
| WH8-A t=4 | 8 | 3 | contest 1, occupy(이동 중) 1 | 1 | 3 | {2,5} ⊂ {1,2,5} | 3 | 동일 | L0 3대 성공 |
| WH16-A t=4 | 16 | 14 | contest 5, swap 2, occupy(이동 중) 2 | **6** | 3,3,2,2,2,2 | {5,13} = 그룹 {5,13} | **14** | 동일 (추가 0) | L0 14대 timeout → G 16대 |
| WH32-A t=5 | 32 | 30 | swap 10, occupy(이동 중) 9, contest 8 | **11** | 4,4,4,3,3,2×6 | {6,23} ⊂ {6,7,23} | **30** | 동일 | L0 30대 timeout → G 32대 timeout |
| WH64-A t=4 | 64 | 64 | swap 22, occupy(이동 중) 20, contest 20 | **22** | 4×4, 3×12, 2×6 | FULL_REPEAT (그룹 없음) | **64** = 전체 → skip | – | G 64대 timeout |
| WH16-B t=2 | 16 | 2 | occupy(이동 중) 2, contest 1 | 1 | 2 | {3,4} | 2, **외부 대기 시 도달 불가** → skip | skip | G 16대 timeout |
| WH32-B t=2 | 32 | 4 | occupy(이동 중) 3, contest 2 | 2 | 2,2 | {7,9} | 4, **외부 대기 시 도달 불가** → skip | skip | G 32대 timeout |

- 독립 그룹 하나의 크기는 **최대 4대**입니다. 가장 긴 `occupy` 연쇄도 모든 트리거에서 1이라, 줄지어 따라가는 로봇 때문에 그룹이 커진 것이 아닙니다.
- L1 확장은 추가한 로봇이 0이었습니다(`SAME_AS_PREVIOUS_LEVEL`).
- **16대의 14대, 32대의 30대는 같은 시점에 동시에 생긴 독립 그룹 6개·11개를 L0에서 합친 결과입니다.** 트리거가 지목한 그룹은 2~3대였습니다.
**세 지표의 관계 (재구성한 트리거 88개 전체 기준)**
- `longest occupy chain = 1`: 한 그룹 **내부**에서 "a가 b를 기다리고, b가 c를 기다리는" 연쇄가 2단계 이상 이어진 경우가 없었습니다. 줄지어 따라가는 로봇 때문에 그룹 하나가 길게 커지는 현상은 없었다는 뜻입니다.
- `largest single group = 4`: 연결 성분 하나, 즉 서로 실제로 얽힌 로봇 집합은 **최대 4대**였습니다.
- `L0 = 14 / 30 / 64`: 이것은 그룹 하나의 크기가 아니라, 같은 step에 **서로 edge가 없는(독립) 그룹 6 / 11 / 22개를 합친 크기**입니다.
- 결론적으로 첫 solver 호출이 커진 원인은 **교착 구조(그룹 내부)**가 아니라 **선택 규칙(그룹 간 합집합)**입니다. L1 확장이 실제로 로봇을 추가한 경우는 88개 중 WH8-A t=12(로봇 0 추가)뿐이고, 큰 그룹에서는 0이었습니다.
- 따라서 그룹 판정을 더 정교하게 바꾸는 것(T7, SCC)만으로는 첫 호출 크기가 거의 줄지 않습니다. **L0 선택 단위를 바꾸는 것**이 우선입니다 (§5.7).

- 동시 다발 교착이 생기는 이유는 생성기 배치에 있습니다. 상단 시작 행의 로봇들과 하단 시작 행의 로봇들이 출발 직후 같은 cross aisle에서 동시에 마주칩니다(t=2~5).

### 5.3 SCC와 엄격한 edge 규칙으로 바꿔 보면 (계산만 함)
- `occupy`(이동 중인 상대) edge를 빼거나(T7), 방향 그래프의 비자명 SCC(실제 순환 대기)만 그룹으로 보면 그룹이 조금 작아지거나 수가 줄어듭니다.
  - 예: WH16-A t=4는 [3,3,2,2,2,2]에서 [3,2,2,2,2,2]
- **하지만 L0을 합집합으로 만드는 한 크기는 거의 줄지 않습니다.** 병목은 edge 규칙이 아니라 합집합 규칙입니다.

### 5.4 외부 로봇 WAIT 제약의 영향 (로그로 확인)
- 통로 폭 1 구조(WH16-B, WH32-B)에서는 작은 L0(2~4대)가 외부 로봇을 S_t에 세워 둔 BFS 검사에서 **목표 도달 불가**로 판정되어 건너뛰어졌습니다. 그 결과 바로 G(전체)로 갔고 timeout되었습니다.
- 8대에서도 2회차 실행 동안 4·6이 외부 대기로 묶여 있었고, 그 때문에 교착 감지가 t=17까지 늦어졌습니다.

### 5.5 요인 구분 (확인한 것과 확인하지 못한 것)

| 요인 | 이번 데이터로 말할 수 있는 것 | 말할 수 없는 것 |
|---|---|---|
| IL 분포 이탈 (OOD) | 16대 이상 인스턴스는 모두 OOD_TAIL(goal_col, goal_row, other_goal_count) | IL-only 실패에 대한 OOD의 기여도. IN_RANGE인 WH8-A에서도 IL-only가 1/8이므로 OOD만의 문제는 아님 |
| 로봇 밀도 | A 계열 밀도가 17.8% → 21.3% → 22.9%로 오르는 동안 첫 트리거의 독립 그룹 수가 1 → 6 → 11 → 22로 늘어남 | 밀도와 지도 크기를 분리한 효과 (인스턴스 1개씩이고 두 값이 함께 변함) |
| 지도 구조 (통로 폭 1) | 외부 대기 시 도달 불가 → L0/L1 skip → G로 감. 메커니즘은 로그로 확인 | 통로 폭 1 자체의 CBS 난이도와 분리한 효과 |
| 외부 로봇 WAIT | 위 메커니즘 + 8대 감지 지연 | 다른 외부 로봇 정책(P2/P3, 미구현)과의 비교 |

### 5.6 CBS 계산 시간 분리 가능성 → **현재 로그로는 불가능**
- 기록된 `latency_ms`는 `src/replan_status.replan_with_status`의 `perf_counter` 구간입니다. 이 구간에는 다음이 모두 들어 있습니다.
  - `src/cbs_adapter.run_atb033_cbs`가 `subprocess.run([sys.executable, "cbs.py", ...])`로 **매 호출마다 새 Python 프로세스를 띄우는 시간**
  - YAML 입출력
  - 탐색
- solver 출력(`output.yaml`)에는 cost와 schedule만 있고 내부 시간이 없습니다.
- 간접 상한: 가장 작은 성공 호출(2대)이 257~290 ms였으므로, 호출당 고정 비용은 그 이하입니다.
- 분리하려면 (a) `cbs.py`가 탐색 시간을 출력하게 하거나 (b) 빈 문제 호출로 기준 비용을 재야 합니다. 둘 다 코드나 실험이 필요해서 이번에는 하지 않았습니다.

### 5.7 독립 교착 사건을 구분하는 개선 방향 (제안, 검증하지 않음)
1. **L0을 합집합 대신 "트리거 그룹이 속한 연결 성분"으로 바꾸기**
   - 16A는 2대, 32A는 3대가 됩니다.
   - 나머지 그룹은 같은 요청 안에서 순서대로 처리하거나 다음 트리거로 넘깁니다.
2. **그룹별 독립 CBS**
   - 각 그룹은 다른 로봇을 장애물로 두고 계산하고, 결과는 `compose_selective_plan`의 전체 로봇 검사로 확인합니다.
   - 서로 다른 그룹이 동시에 움직이면 그룹 사이 충돌이 생길 수 있습니다. 공간적으로 떨어진 그룹만 동시에 실행하거나, 실행 창마다 한 그룹씩 처리해야 합니다.
   - 현재 atb033 CBS는 정적 장애물만 받기 때문에 우선순위 기반 동적 제약은 바로 쓸 수 없습니다.
3. **L0 그룹 크기 상한**: 상한을 넘으면 G로 가기 전에 그룹을 나눠 시도합니다.
4. **통로 폭 1 구조**: 외부 로봇 고정 대신 L1 확장 규칙(경로를 막는 외부 로봇 추가, PATH_BLOCKED)을 쓰거나 확장을 반복 적용(closure)합니다. 현재는 PENDING입니다.
5. 위 방안은 모두 동일 예산 조건에서 DEV 인스턴스 여러 개로 먼저 검증해야 합니다(§8).

---

## 6. 그래프 (300 dpi PNG와 SVG, 실제 측정값만, 각 제목에 DEV와 표본 수 표기)
`docs/evidence/dec07_followup/figures/`

| 파일 | 내용 |
|---|---|
| `fig1_n8_call_cap_sensitivity` | 8대 호출 한도별 목표 도달 수 (Global / Selective / Selective+유예) |
| `fig2_cbs_time_n2_n4_n8` | 2·4·8대 누적 CBS 시간, 중앙값과 최소–최대 |
| `fig3_replan_ratio` | solver 시도 1회당 재계획 로봇 비율 (실패한 시도 포함) |
| `fig4_scale_goal_reach` | 규모별 목표 도달 비율 (8~64대) |
| `fig5_n8_event_panels` | 8대 기존/개선 사건별 위치, CBS 그룹, 목표 |
| `fig6_goal_reach_over_time` | 시간에 따른 목표 도달 수 (WH8-A, WH16-A Global/Selective) |
| `fig7_first_trigger_group_composition` | 첫 트리거의 최대 독립 그룹 / L0 합집합 / 실제 solver 호출 크기 |

색은 방법별로 모든 그림에서 고정했고(Global 주황, Selective 기존 청록, Selective 개선 보라, Pure CBS 파랑, IL 분홍), dataviz 팔레트 검증기를 통과했습니다.

---

## 7. 코드와 Git 검수

### 7.1 브랜치 보존
- 인아 작업 tree: `feature/ina-partial-trigger-dev` @ `23ba47d`. 미커밋 4개와 untracked 파일 모두 **변경 없음**.
- 원격 `origin/feature/yoonji-selective-cbs-safety`와 `origin/feature/final-mapf-evaluation`: **변경 없음** (fetch만 함).
- 분석 worktree: `analysis/selective8-recall` @ `b7fa608` (미커밋, upstream 없음).
- 주의: 인아 tree의 미커밋 `src/hybrid/global_hybrid.py`와 이번 변경이 **같은 파일**이라 나중에 병합할 때 충돌을 확인해야 합니다.

### 7.2 변경 파일 구분

| 구분 | 파일 | 성격 |
|---|---|---|
| **공통 Runner 확장** (Global에도 적용 가능, 기본 off) | `src/hybrid/global_hybrid.py` (+47/−0) | `recall_guard`, `defer_cooldown` 옵션 |
| 공통 실행 경로 | `src/compare/common_runner.py` (+43/−2) | `RunSpec.rearm_overrides / progress_recall / defer_cooldown` (Global H3_REARM과 Selective에만 허용), 적용값·트리거 기록 |
| Selective 전용 연결 | `src/compare/selective_bridge.py` (+18/−2) | 옵션을 그대로 전달 |
| 정책 (신규) | `src/hybrid/progress_recall.py` | 진행 인지 가드 |
| 데이터 관리 | `src/data/inventory.py` (+1) | 새 사전 등록 경로를 DEV로 인식. 등록하지 않으면 데이터 분리 테스트 2개가 UNKNOWN으로 실패 |
| 공통 오류 수정 (실험 스크립트) | `scripts/run_recall_policy_dev.py` | 같은 초 run_id 충돌을 변형별 하위 폴더로 회피 |
| 정책 결함 수정 (가드 내부) | `progress_recall.py` | FULL_REPEAT 사건 key를 "전체 로봇"에서 "미도달 로봇"으로 (F1~F5 전에 수정) |
| 분석·재현 도구 (신규) | `scripts/summarize_recall_policy_dev.py`, `plot_recall_policy_dev.py`, `plot_poster_extra_dev.py`, `analyze_wfg_groups_dev.py`, `warehouse_v3_scale_dev.py` | 실행 결과에는 영향 없음 |
| 시나리오 (신규) | `scenarios/warehouse_v3_scale_dev/` (사전 등록 1개, npy 5개, json 5개, 64 KB) | |
| 테스트 (신규) | `tests/test_progress_recall.py` (23개) | |

- 기존 안전장치: Path Guard, `replan_boundary`, `compose_selective_plan`, 외부 로봇 WAIT, SAFE_STOP 시 무이동 규칙 모두 **수정 없음**.
- 공유 기본값 `DEV_REARM_MAX_CBS_CALLS=2`도 **변경 없음**이고, 테스트로 확인합니다.

### 7.3 테스트

| 시점 | 테스트 수 | 실패 | skip |
|---|---|---|---|
| 변경 전 `b7fa608` | 1181 | 4 | 23 |
| 최종 | 1204 | 4 | 23 |

신규 23개 (`tests/test_progress_recall.py`)는 모두 통과합니다. 다루는 내용:
- 설정에 기본값이 없음
- 첫 호출은 진전 없음으로 계산, 진전 시 리셋
- 왕복 이동으로 예산이 갱신되지 않음
- 목표 이탈을 진전으로 보지 않음
- 사건 구분
- 거부된 평가는 commit할 수 없음
- Runner 거부가 SAFE_STOP이고 이동이 없음
- 절대 상한이 먼저 적용됨
- 유예 시 한 번만 다시 검사하고 쿨다운 안에서는 호출하지 않음
- 다른 거부 사유는 유예 뒤에도 그대로 SAFE_STOP
- override가 공유 기본값으로 새지 않음

기존 실패 4개 (변경 전과 동일, 이번 변경과 무관):
- `test_selective_solver_input_sha` 3개: Windows 경로 구분자(`\`)를 `/`로 비교
- `test_d2_second_cbs_fault_dev` 1개: `third_party/` submodule 아래 `cbs.py`를 기대하는데 submodule이 초기화되지 않음

참고: 변경 전 baseline 실행 도중 코드 수정을 시작했습니다. 실패 원인이 모두 환경 문제라 영향은 없다고 판단하지만, clean checkout에서 다시 확인하는 것을 권합니다.

### 7.4 로그와 코드 버전 대응 (`dec07_followup/provenance.json`)
- 모든 manifest에 기록된 값: 커밋 `b7fa608`, 추적 파일 diff sha256, solver `89f69e1` (clean).
- **F1~F5의 diff sha `3e469bf2…`는 현재 worktree와 같습니다.**
- 실행에 영향을 주는 untracked 코드(`progress_recall.py` 등)는 F1 시작(20:28:37) 전에 마지막으로 수정됐습니다. 그 뒤에 수정된 것은 분석·그래프 스크립트뿐입니다.
- 개발 이력 배치(3A/3B/4/5_scale_n16)는 이전 코드(diff sha `c95747d6…`, `910ea531…`, 가드 v0)로 실행됐습니다.

### 7.5 Commit 대상 제안 (아직 하지 않음)
**포함**
- 코드 4개 수정 + 신규 `src/hybrid/progress_recall.py`
- 테스트 `tests/test_progress_recall.py`
- 스크립트 6개 (`run_recall_policy_dev`, `summarize_recall_policy_dev`, `plot_recall_policy_dev`, `plot_poster_extra_dev`, `analyze_wfg_groups_dev`, `warehouse_v3_scale_dev`)
- `scenarios/warehouse_v3_scale_dev/` 전체 (64 KB; 기존 WH8-A npy도 추적 중이므로 같은 방식)
- 보고서 2개: 이 문서, `docs/evidence/dec07_handoff_yoonji.md`
- `docs/evidence/dec07_followup/` (2.8 MB, 그래프 포함)
- `docs/evidence/dec07_followup_final_logs.zip` (2.0 MB)
- `docs/evidence/dec07_followup_dev_history_logs.zip` (2.4 MB)

**제외**
- `outputs/dec07_eval/`, `outputs/repro_dec07/` (55 MB, 약 3,900개 파일, 원본은 zip으로 보존). 이 경로는 현재 .gitignore에 없어서 `git add -A`를 쓰면 **들어가 버리므로 경로를 지정해서 add**해야 합니다.
- `__pycache__` (gitignore 처리됨)
- scratchpad 파일

---

## 8. 다음 단계: 공정 비교와 독립 시나리오 검증 계획
1. **DEV 다중 인스턴스**: 같은 생성기와 파라미터로 seed 0~99 범위에서 규모(8/16/32)×통로 폭(1/2)별로 여러 개를 사전 등록하고 생성합니다. 성공 여부를 인스턴스 단위로 집계합니다(반복 실행은 표본으로 세지 않음).
2. **같은 예산 비교**: 모든 Hybrid에 같은 `max_cbs_calls`, 쿨다운 정책, 누적 시간 예산, `h_exec`를 적용합니다. 요청 수와 시도 수, 로봇 수 합, 누적 CBS 시간, Makespan을 함께 보고합니다.
3. **Validation (`docs/data_split_plan_v1.md` 9절)**
   - V2에서 후보와 선택 기준을 사전 등록합니다: 호출 상한 {2,3,4,6}, 쿨다운 {0,2,4}, 유예 on/off, 진행 인지 on/off, `h_exec` {1,3,5,8,FULL}, L0 규칙 {합집합, 트리거 성분}.
   - Validation은 seed 1000~1999로 새로 생성합니다.
   - V4에서 정책을 동결하고 commit SHA를 기록합니다.
4. **Test**: 동결한 뒤 seed 2000~2999로 생성하고, 한 번만 실행하며, 결과를 본 뒤에는 수정하지 않습니다.
5. 모든 정식 배치는 **clean tree**에서 실행합니다(`fair_batch=True`). 현재 모든 결과는 dirty로 표시되어 있습니다.
