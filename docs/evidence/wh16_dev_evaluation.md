# 16대 MAPF DEV 실험 및 Selective Hybrid 검증 결과

- 작성일: 2026-12-08
- 작업 브랜치: `feature/selective-audit`
- 목적: 16대 창고 지도에서 Global Hybrid, Selective Hybrid, PRIORITY_PACKING의 실행 결과와 안전성·계산 비용을 비교하고, CBS 호출 병목 및 캐시 개선을 기록한다.
- 범위: **16대까지만** 검증한다. 32·64대 확장이나 다른 Solver 통합은 범위 밖이다.

## 1. 실험 조건

- 시나리오: `scenario_d16w1_1.json`, `scenario_d16w2_1.json`, `scenario_d16w2_2.json` (각각 로봇 16대)
- 알고리즘: `GLOBAL_PA6_DEFER`, `SEL_PA6_DEFER`, `SEL_PACK_PA6_DEFER`
- 반복 횟수: 각 지도·방식당 1회 (총 9회, DEV)
- `PYTHONHASHSEED=0`, `max_steps=160`, `h_exec=3`, 재계획 요청 설정 `max_cbs_calls=6`
- CBS 성공 결과 캐시: **비활성화**하여 알고리즘 본래 실행 결과 비교
- 결과 파일: `docs/evidence/wh16_dev_comparison.csv`
- 결과 폴더: `outputs/wh16_w1_final_02/`, `outputs/wh16_w2_compare_01/`, `outputs/wh16_w2_compare_02/`

## 2. 16대 실험 결과

`CBS 시간`은 기록된 CBS 누적 지연시간이다. `시도`는 실험 러너가 기록한 계획 시도 수이며, 실제 자식 프로세스 생성 횟수와 항상 같다고 볼 수 없다.

| 지도 | 알고리즘 | 종료 | 최종 목표 도착 | Step | CBS 요청 | 기록된 시도 | CBS 시간 (ms) | 중단 원인 |
| --- | --- | --- | ---: | ---: | ---: | ---: | ---: | --- |
| D16W1-1 | Global | SAFE_STOP | 1/16 | 11 | 1 | 1 | 30049.520 | CBS_TIMEOUT |
| D16W1-1 | Selective | SAFE_STOP | 0/16 | 2 | 1 | 1 | 19555.327 | CBS_TIMEOUT |
| D16W1-1 | Packing | SAFE_STOP | 0/16 | 2 | 1 | 1 | 19542.851 | CBS_TIMEOUT |
| D16W2-1 | Global | SAFE_STOP | 5/16 | 25 | 2 | 2 | 41691.335 | CBS_TIMEOUT |
| D16W2-1 | Selective | **SUCCESS** | **16/16** | 36 | 6 | 7 | 32861.073 | 없음 |
| D16W2-1 | Packing | SAFE_STOP | 10/16 | 35 | 6 | 11 | 2953.451 | RECALL_LIMIT_EXCEEDED |
| D16W2-2 | Global | **SUCCESS** | **16/16** | 38 | 4 | 4 | 14521.884 | 없음 |
| D16W2-2 | Selective | SAFE_STOP | 15/16 | 37 | 6 | 7 | 23038.768 | RECALL_LIMIT_EXCEEDED |
| D16W2-2 | Packing | SAFE_STOP | 13/16 | 34 | 6 | 12 | 8903.435 | RECALL_LIMIT_EXCEEDED |

**안전성 확인:** 위 9회 실행 전부에서 기록된 `executed_vertex_collisions=0`, `executed_edge_collisions=0`이었다. 이는 관찰된 실행의 충돌 결과이지 모든 환경의 안전성을 증명하지는 않는다.

## 3. 결과 해석

1. 통로 폭 1의 D16W1-1에서는 세 방식 모두 첫 CBS 재계획 과정에서 시간 초과로 중단됐다.
2. D16W2-1에서는 Selective가 16대 모두 목표에 도달했지만 Global은 CBS 시간 초과로 중단됐다.
3. D16W2-2에서는 Global이 16대 모두 목표에 도달했지만 Selective는 15대 도착 후 재호출 제한으로 중단됐다.
4. PRIORITY_PACKING은 두 통로 폭 2 시나리오에서 CBS 누적시간이 짧게 기록됐지만, 두 경우 모두 재호출 한도에 도달해 전체 도착에 실패했다. **미완료 실행의 짧은 시간만으로 성공한 방법보다 효율적이라고 결론 내릴 수 없다.**
5. 세 알고리즘은 내부 호출 구조와 적용되는 시간 예산이 동일하지 않을 수 있다. CBS 시간만으로 엄밀한 성능 우열을 주장하지 않는다.

**요약:** 16대 환경에서 전체 목표 도착에 성공한 사례를 확보했고, 지도 구조·그룹 선택·재호출 한도에 따라 성공 여부와 계산 비용이 달라짐을 관찰했다. 이는 소수 DEV 시나리오의 결과이며 일반화된 성공률은 아니다.

## 4. PRIORITY_PACKING 안전성 검증

- 기존 관련 테스트 89개가 통과한 결과를 확인했다.
- 추가 Packing 안전성 테스트를 포함한 관련 테스트 묶음에서 `OK` 결과를 확인했다. 최종 정확한 총 테스트 수는 테스트 실행 로그를 근거로 확정한다.
- 기존 Path Guard 및 전체 로봇 경로 합성 검사를 유지하며, 테스트 통과만으로 모든 위험 상황을 검증했다고 주장하지 않는다.

## 5. CBS 호출 병목 측정과 선택적 중복 호출 개선

- 단순 CBS 문제 5회 실행 중앙값: **158.625ms** (`calls=5`).
- 파이프라인 5회 실행 중앙값: 전체 **147.197ms**, 자식 프로세스 구간 **134.518ms**, 입력 YAML 생성 **1.553ms**, Solver 래퍼 YAML·검사 **4.132ms**, 출력 YAML 읽기 **2.198ms**, 기타 Adapter·검증 **3.310ms**.
- 별도 측정한 Python 시작 + CBS 관련 모듈 import 5회 중앙값: **122.95ms**. 다른 측정과 직접 차감하여 순수 CBS 탐색 시간으로 해석하지 않는다.
- 선택적으로 활성화하는 **동일한 성공 입력 결과 재사용(캐시)** 기능을 추가했다. 실 CBS 동일 입력 2회 검증에서 최초 호출은 `149.64ms` (`called=True`, `cache_hit=False`), 두 번째는 `0.22ms` (`called=False`, `cache_hit=True`)였다.
- 이 개선은 **동일 입력이 다시 들어오는 경우**에만 효과가 있으며, 일반적인 16대 실행 속도 향상을 입증하지 않는다. 위 16대 실험에서는 캐시를 비활성화했다.
- 신규 기능의 실제 적용과 안전성은 기존 검증 절차·테스트 결과 범위 안에서만 주장한다.

## 6. 발표와 후속 작업에서의 주의점

- **성공:** 16대 전체 도착 성공 사례, 9회 실행 중 기록된 실제 vertex/edge 충돌 0건.
- **한계:** 특정 지도에서 CBS_TIMEOUT 또는 RECALL_LIMIT_EXCEEDED 발생. PRIORITY_PACKING은 이번 실험에서 전체 성공하지 못함.
- 32대 이상 확장, 장기 실행 안정성, 통계적 일반화, 캐시 사용 시 16대 개선 효과는 이번 결과의 검증 범위 밖이다.
- 최종 공유 전 코드 변경 Diff, Git 작업 트리, Solver 버전과 체크포인트 해시를 보존·확인한다.
