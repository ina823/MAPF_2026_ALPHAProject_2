# 인수인계: Selective Hybrid 재호출 정책 · 확장 파일럿 (2026-12-07 → 윤지)

자세한 근거와 전체 표는 `docs/evidence/dec07_selective_recall_followup.md`(연구 결과 보고서)에 있습니다. 이 문서는 **바로 이어서 작업하기 위한 요약과 작업 순서**입니다.

> 모든 결과는 DEV 근거입니다(로봇 수당 인스턴스 1개). 같은 인스턴스를 반복 실행한 것은 표본이 아닙니다. Validation과 Test는 만들지도 실행하지도 않았습니다. 아직 **미커밋** 상태입니다.

---

## 1. 작업 환경

| 항목 | 값 |
|---|---|
| worktree | `C:/Users/ina05/Desktop/MAPF/MAPF_eval_selective8` |
| 브랜치 | `analysis/selective8-recall` (로컬 전용, upstream 해제) |
| 기준 커밋 | `b7fa608` (= `origin/feature/final-mapf-evaluation`) |
| Python | `../alpha2_test_env/Scripts/python.exe` (3.13.14). 시스템 python은 쓰지 말 것 |
| CBS solver | `C:/Users/ina05/Desktop/MAPF/MAPF_ALPHA2_CBS_CHECK/third_party/multi_agent_path_planning/centralized/cbs` (atb033 `89f69e1`) |
| IL | `checkpoints/cnn_navhint.pt` (sha256 `eb92f2f7…`) |
| 필수 환경변수 | `PYTHONHASHSEED=0`. 테스트에는 `ALPHA2_CBS_SOLVER_ROOT=<위 solver 경로>`도 필요 |
| 그래프 | matplotlib이 venv에 없으므로 시스템 Python 3.14(matplotlib 3.11.2)로 그림. 그래프 스크립트는 JSON만 읽음 |

주의: 인아 tree(`feature/ina-partial-trigger-dev`)의 미커밋 `src/hybrid/global_hybrid.py`와 이번 변경이 같은 파일입니다. 병합할 때 충돌을 확인해 주세요.

---

## 2. 지금까지 완료한 것
1. 팀원 Dec 7 결과를 다시 실행해 보았고, 궤적·action·그룹·종료 사유가 모두 같았습니다(latency만 다름).
2. 8대 Selective 실패 원인을 분석했습니다. 에피소드 전체 기준 `max_cbs_calls=2`에 독립 교착 3건이 걸린 것입니다.
3. 호출 한도 민감도(2/3/4/6/8)를 Selective와 Global 모두에서 3회씩 측정했습니다.
4. 진행 인지 재호출(`progress_recall`)과 쿨다운 유예(`defer_cooldown`)를 DEV 옵션으로 구현하고, 테스트 23개를 추가했습니다.
5. 2·4·8대에서 6가지 방법과 같은 예산의 대조군을 비교했습니다(3회 반복).
6. 16·32·64대 DEV/STRESS 인스턴스 5개를 사전 등록하고 생성해서 파일럿을 실행했습니다.
7. 트리거 88개의 WFG/L0/L1/G 결정을 로그만으로 재구성했습니다. solver가 호출된 76개가 모두 실제 기록과 일치했습니다.
8. 그래프 7종(300 dpi PNG/SVG), 요약 CSV/JSON, 원본 로그 zip, provenance를 만들었습니다.

---

## 3. 이번에 추가한 정책과 설정값 (모두 opt-in, 기본값 꺼짐 → 기존 결과 불변)

| 옵션 | 어디서 켜나 | 값 (이번 "개선 Selective" = `SEL_PA6_DEFER`) |
|---|---|---|
| 호출 한도 override | `RunSpec(rearm_overrides={"max_cbs_calls": N})` | 6 |
| 진행 인지 가드 | `RunSpec(progress_recall={"max_no_progress_calls": 2, "max_calls_per_event": 2})` | 무진전 연속 ≤ 2, 사건당 ≤ 2 |
| 쿨다운 유예 | `RunSpec(defer_cooldown=True)` | on |
| 그대로 둔 값 | – | 쿨다운 2, 누적 CBS 60 s, `h_exec` 3, Selective 요청당 30 s (L0/L1 10 s, G 20 s, 여유분 500 ms, 시도 최대 3), partial trigger K=2, max_steps 160, Pure/Global 호출당 30 s |

- 진행 판정: 모든 로봇의 정적 BFS 목표거리 합이 **이전 호출들의 최솟값보다 엄격히 작을 때만** 진전으로 봅니다. 그래서 왕복 이동이나 목표 이탈로는 예산이 갱신되지 않습니다.
- 사건 구분 key
  - partial trigger: 트리거가 지목한 그룹
  - FULL_REPEAT: 아직 목표에 못 간 로봇 집합
- 유예: 쿨다운 위반으로만 거부된 트리거를 보류하고, 쿨다운이 끝나는 첫 IL step에 **기존 검사를 전부** 다시 적용합니다.
- 안전장치: Path Guard, `replan_boundary`, `compose_selective_plan`, 외부 로봇 WAIT, SAFE_STOP 시 무이동 규칙, 같은 상태 재호출 금지, 누적 시간 예산 **모두 변경 없음**. 가드는 거부를 추가만 할 수 있습니다.
- 공유 기본값 `DEV_REARM_MAX_CBS_CALLS=2`는 그대로입니다.
- 실험 변형 정의는 `scripts/run_recall_policy_dev.py`의 `VARIANTS`에 있습니다(`SEL_N{2,3,4,6,8}`, `SEL_PA{6,8}`, `*_DEFER`, `GLOBAL_*`).

---

## 4. 실제 결과와 한계 (과장 금지)

| 항목 | 결과 | 한계 |
|---|---|---|
| 8대 기존 Selective | SAFE_STOP 6/8 (t=17, 호출 한도 초과) | – |
| 8대 한도만 3~8 | SAFE_STOP 7/8 (한도 초과 또는 쿨다운) | `h_exec=3`이 {4,6} 계획을 자른 뒤 쿨다운 안에 재교착 |
| 8대 진행 인지 단독 | SAFE_STOP 7/8 | **결과 개선 효과 없음** |
| 8대 유예 + 한도 ≥ 4 | **SUCCESS 8/8, 25 step**, 부분 CBS 4회 (3·3·2·2대) | 인스턴스 1개. 최소 한도 4도 이 인스턴스에서만 확인 |
| 8대 Global | SUCCESS 21 step, 누적 CBS 734 ms | 개선 Selective(1283 ms, 25 step)보다 **빠름** |
| 2·4대 Selective | SUCCESS, 단 **G 단계(전체 CBS)** | 부분 재계획이라고 하면 안 됨 |
| WH16-A | 개선 Selective SUCCESS 24 step (CBS 22.1 s), 같은 예산 Global SUCCESS 32 step (CBS 5.5 s) | 기존 Global(15/16)도 예산만 늘리면 성공. Selective 시간은 첫 L0 14대 timeout 때문 |
| WH16-B, WH32-A/B, WH64-A | CBS 방법 모두 첫 요청에서 solver timeout. IL과 Safety-only는 TIMEOUT | 규모 확장 이점은 **확인되지 않음** |
| 실행 충돌 | 177회 모두 0 | – |
| CBS 시간 | wall-clock (새 Python 프로세스 생성 + YAML 입출력 + 탐색) | 순수 탐색 시간과 **분리 불가** |

---

## 5. 핵심 병목: 교착 그룹 과대 확장

트리거 88개 재구성 결과 (`docs/evidence/dec07_followup/wfg_group_analysis.json`, `trigger_group_vs_union.json`, 그림 `fig7`):
- 독립 WFG 그룹(연결 성분)은 **최대 4대**입니다. 그룹 내부 `occupy` 연쇄는 **최대 1**이고, L1이 큰 그룹에 로봇을 추가한 적은 없습니다.
- 그런데 첫 트리거에서 L0은 다음과 같았습니다.

| 인스턴스 | 독립 그룹 수 | 트리거가 지목한 그룹 | L0 (합집합) |
|---|---|---|---|
| WH16-A | 6 | {5,13} | **14** |
| WH32-A | 11 | {6,7,23} | **30** |
| WH64-A | 22 | (FULL_REPEAT) | **64** = 전체 → G |

- 원인은 `selective_safety.l0_union_group`(**모든 그룹의 합집합**)입니다. 교착 구조 자체가 큰 것이 아닙니다.
- 통로 폭 1 구조(WH16-B, WH32-B): L0은 2~4대로 작았지만 외부 로봇을 세워 둔 BFS 검사에서 목표 도달 불가(`GOAL_UNREACHABLE_WITH_OUTSIDE_HELD`)로 skip → 바로 G → timeout.

### 해결 방향 (검증하지 않은 제안)
1. **L0 = 트리거 그룹이 속한 연결 성분 하나** (옵션 플래그로 추가, 기본은 기존 합집합)
2. **그룹별 순차 처리**: 한 요청 안에서 그룹마다 CBS를 따로 돌리고, 결과는 `compose_selective_plan` 전체 검사로 확인합니다. 동시에 실행하면 그룹끼리 충돌할 수 있으므로, 공간적으로 떨어진 그룹만 동시에 움직이거나 실행 창마다 한 그룹만 처리합니다.
3. **L0 크기 상한**: 넘으면 G로 가기 전에 그룹을 나눠서 시도합니다.
4. **통로 폭 1**: 경로를 막는 외부 로봇(`PATH_BLOCKED`)을 L1에 추가하는 규칙과 확장 반복(closure, 현재 PENDING)
5. **h_exec**: 부분 계획이 잘리면서 생기는 재교착을 Validation 후보로 비교 (1/3/5/8/FULL)

---

## 6. 재현 명령어 (worktree 루트, Git Bash 기준)

```bash
export PYTHONHASHSEED=0
SR=C:/Users/ina05/Desktop/MAPF/MAPF_ALPHA2_CBS_CHECK/third_party/multi_agent_path_planning/centralized/cbs
PY=../alpha2_test_env/Scripts/python.exe

# 전체 테스트 (1204개, 기존 실패 4 / skip 23 예상)
ALPHA2_CBS_SOLVER_ROOT=$SR $PY -m unittest discover -s tests -p "test_*.py" -q
# 새 정책 테스트만 (23개)
$PY -m unittest tests.test_progress_recall -v

# 단일 실험 예: 8대 개선 Selective vs Global, 3회 (out-dir는 새 경로여야 함; 기존 경로는 거부됨)
$PY -m scripts.run_recall_policy_dev --solver-root $SR \
  --scenario scenarios/warehouse_v3_dev/scenario_wh8a_9x8.json \
  --variant SEL_N2 --variant SEL_PA6_DEFER --variant GLOBAL_N2 --variant GLOBAL_PA6_DEFER \
  --repeats 3 --out-dir outputs/<새_폴더>

# 정식 F1~F5 전체 (약 30분; outputs/dec07_eval/final 이 이미 있으므로 스크립트의 O= 경로를 새로 바꿔서 실행)
bash outputs/dec07_eval/run_final_batches.sh      # 원본은 docs/evidence/dec07_followup/run_final_batches.sh

# 요약 / 그래프 / WFG 분석 (이미 끝난 결과를 읽기만 함)
$PY -m scripts.summarize_recall_policy_dev <batch_dir ...> --out <dir>
python scripts/plot_recall_policy_dev.py <summary.json> <fig_dir>          # 시스템 Python (matplotlib)
python scripts/plot_poster_extra_dev.py outputs/dec07_eval/final <fig_dir>
$PY -m scripts.analyze_wfg_groups_dev <batch_dir ...> --out <json>

# 확장 시나리오 재생성 검증 (사전 등록 sha 고정; 기존 파일과 바이트가 다르면 거부)
$PY -m scripts.warehouse_v3_scale_dev --out outputs/<새_폴더>
```

---

## 7. 결과 파일 위치

| 경로 | 내용 |
|---|---|
| `docs/evidence/dec07_selective_recall_followup.md` | 연구 결과 보고서 |
| `docs/evidence/dec07_followup/summary.{csv,json}`, `summary_tables.md` | 83개 설정, 177회 실행 요약 |
| `docs/evidence/dec07_followup/F*_runs.{csv,json}`, `F*_manifest.json`, `F*.log` | 배치별 원자료 |
| `docs/evidence/dec07_followup/figures/` | fig1~fig7 (PNG 300 dpi, SVG) |
| `docs/evidence/dec07_followup/wfg_group_analysis.json`, `trigger_group_vs_union.json`, `selective_attempt_groups.json` | 병목 분석 |
| `docs/evidence/dec07_followup/scale_static_report.json` | 확장 인스턴스의 밀도, 장애물 비율, 통로 폭 1 칸 수, OOD |
| `docs/evidence/dec07_followup/provenance.json` | 코드 sha256, diff sha, 배치별 코드 버전 |
| `docs/evidence/dec07_followup_final_logs.zip` | F1~F5 원본 실행 폴더 전체 (1677개 파일) |
| `docs/evidence/dec07_followup_dev_history_logs.zip` | 개발 이력 배치 + 팀원 결과 재현 + 진단 (2204개 파일) |
| `outputs/dec07_eval/`, `outputs/repro_dec07/` | 같은 원본(로컬 전용, 커밋 제외 권장) |

---

## 8. 윤지가 이어서 할 작업 (순서대로)

1. **검토와 커밋**: 인아와 Commit 범위를 확정합니다(보고서 §7.5 목록).
   - `git add`는 경로를 지정해서 하고, `outputs/`는 넣지 않습니다.
   - push는 새 브랜치로만 합니다. `feature/final-mapf-evaluation`에 직접 push하지 않습니다.
2. **기존 실패 테스트 4개 정리**(별도 커밋)
   - `test_selective_solver_input_sha`: 경로 비교를 `Path`나 `as_posix()` 기준으로
   - `test_d2_second_cbs_fault_dev`: `ALPHA2_CBS_SOLVER_ROOT` 우선 사용
3. **CBS 시간 분리**: `cbs.py` 탐색 시간을 출력하거나, 빈 문제(로봇 1대)로 기준 비용을 측정합니다. 이렇게 해야 "부분 재계획이 계산을 줄인다"는 주장을 검증할 수 있습니다.
4. **L0 선택 단위 옵션 구현**(§5의 1·3번): 기본값은 기존 합집합으로 두고, 테스트를 먼저 작성합니다.
   - 트리거 그룹 성분만 선택했을 때 같은 step의 다른 그룹이 어떻게 처리되는지 명시
   - 전체 로봇 검사(compose)는 유지
5. **DEV 다중 인스턴스 사전 등록**: 같은 생성기로 seed 0~99 범위에서 규모(8/16/32)×통로 폭(1/2)마다 여러 개를 만듭니다. 결과를 보고 교체하지 않습니다.
6. **같은 예산 비교 배치**: Global과 Selective(합집합 / 성분), 유예 on/off를 같은 `max_cbs_calls`·쿨다운·누적 예산·`h_exec`로 돌립니다. 인스턴스 단위 성공률, Makespan(성공만), 요청/시도 수, 시도 로봇 합, 누적 CBS 시간을 보고합니다.
7. **통로 폭 1 대책**(§5의 4번)은 6번 결과를 보고 결정합니다.
8. **Validation 사전 등록**(`docs/data_split_plan_v1.md` 9절 V2)
   - 후보: 호출 상한 {2,3,4,6}, 쿨다운 {0,2,4}, 유예, 진행 인지, `h_exec` {1,3,5,8,FULL}, L0 규칙
   - Validation 인스턴스는 seed 1000~1999로 새로 만들고, clean tree에서 실행합니다(`fair_batch=True`).
9. **정책 동결(V4) 후 Test 생성**(seed 2000~2999): 한 번만 실행하고, 결과를 본 뒤에는 수정하지 않습니다.

### 하지 말아야 할 것
- 이번 확장 인스턴스(seed 31/32)를 Validation이나 Test에 쓰기
- 반복 실행을 표본 수로 세기
- 실패한 실행을 빼기
- "Selective가 확장성이 좋다"거나 "계산량이 줄었다"고 쓰기 (이번 데이터는 반대 사례를 포함함)

---

## 9. 2차 작업 추가 (2026-12-08): Component 기반 Selective

자세한 내용은 `docs/evidence/dec08_component_selective_report.md`를 보세요. 이 문서의 §8 작업 순서 중 1번(커밋), 2번(기존 테스트 실패 수정), 4번(L0 선택 단위 옵션), 5번(DEV 다중 인스턴스), 6번(같은 예산 비교)은 완료했습니다.

- **브랜치**: `feature/ina-selective-component-dev`
- **새 옵션** (`SelectiveConfig`, 기본값 = 기존 방식)
  - `group_policy` = `UNION` | `TRIGGER_COMPONENT` | `PRIORITY_PACKING`
  - `max_group_size`
  - `blocker_expansion`, `blocker_depth`
- **실험 실행**: `scripts/run_recall_policy_dev.py`의 `SEL_{COMP,PACK,COMPB,PACKB}_PA{6,12}_DEFER` 변형, `--h-exec {N|FULL}`, `--cbs-calibration K`
- **집계와 그래프**: `scripts/summarize_groups_dev.py`, `scripts/plot_groups_dev.py` (그래프는 시스템 Python의 matplotlib으로)
- **정식 실행 레시피**: `docs/evidence/dec08_groups/run_formal.sh`. 반드시 clean tree에서 실행하고, 출력은 저장소 밖에 두세요.
- **핵심 결과 (DEV)**
  - 16대 통로 폭 2: packing(호출 한도 12)이 4/4 성공, 같은 예산 Global은 2/4. 대신 packing은 Makespan이 더 길었습니다.
  - 통로 폭 1(16·32대)과 32·64대: 모든 방법이 실패했습니다.
- **우선 작업**: 보고서 §6 (요청당 그룹 수 민감도 → 사건당 상한 재검토 → 통로 폭 1 대책 → 적응형 실행 길이 → Validation 사전 등록)

---

## 10. 최종 단계 (2026-12-08): Adaptive Selective의 Validation과 held-out Test

자세한 내용은 `docs/evidence/dec08_final_report.md`를 보세요.

- **동결 정책:** `SEL_PACK_N48_G4_SF_ER`
  - 커밋 `2da2533`에서 동결했고, 동결 기록은 `heldout/validation_v1/policy_freeze_v1.json`에 있습니다.
- **held-out Test 30개 결과:** 20/30 성공. 같은 예산의 Global은 9/30, Pure CBS는 12/30입니다.
  - 32대·통로 폭 2에서 4/5 성공했고, 다른 방법은 0/5였습니다.
  - 통로 폭 1에서는 1/10에 그쳤습니다.
- **held-out 데이터 위치:** `heldout/validation_v1`, `heldout/test_v1`
  - 두 폴더 모두 `scenarios/` 밖에 있어서 DEV 인벤토리에 포함되지 않습니다.
  - **Test는 사용을 마쳤습니다.** 정책을 바꾼 뒤 다시 평가하려면 새 Test 세트를 만들어야 합니다(`validation_test_split_v1.md` 6절).
- **실행 방법:** `scripts/run_guarded_units_dev.py <plan.json>`
  - 순차 실행, checkpoint, 메모리·절전 감시를 합니다.
  - 실행 전에 전원을 연결하고 절전을 끄고, 다른 무거운 프로그램은 정리해 주세요.
- **다음 우선순위**
  1. 통로 폭 1 대책 (외부 로봇 이동 허용 또는 대체 solver, 별도 방법으로 표시)
  2. 외부 로봇 WAIT와 Makespan 비용 줄이기 (적응형 실행 길이)
  3. 구조 3종으로 Validation·Test 확대 (새 seed 범위)
  4. 순수 탐색 시간 측정
