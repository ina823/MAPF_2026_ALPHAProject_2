# MAPF Final Simulation Results - 2026-12-07

## 1. Experiment Overview
- Branch: feature/final-mapf-evaluation
- Base commit: bc4ffd4
- Methods: IL-only, Safety-only, Pure CBS, Global Hybrid H3_REARM, Selective Hybrid
- Robot counts: 2, 4, 8
- PYTHONHASHSEED: 0
- Max steps: 160
- Experiment type: DEV / Exploratory
- Reproducibility: PASS
- Fair batch: FALSE (dirty project repository)

## 2. Simulation Results

| Robots | IL-only | Safety-only | Pure CBS | Global Hybrid | Selective Hybrid |
|---|---|---|---|---|---|
| 2 | TIMEOUT | TIMEOUT | SUCCESS (12) | SUCCESS (13) | SUCCESS (13) |
| 4 | TIMEOUT | TIMEOUT | SUCCESS (14) | SUCCESS (16) | SUCCESS (16) |
| 8 | TIMEOUT | TIMEOUT | SUCCESS (13) | SUCCESS (21) | SAFE_STOP (17) |

Numbers in parentheses indicate simulation steps.

Each robot count was tested on one DEV scenario. These are not held-out test success rates.

## 3. Global vs Selective (8 Robots)

| Metric | Global Hybrid | Selective Hybrid |
|---|---|---|
| Termination | SUCCESS | SAFE_STOP |
| CBS calls | 2 | 2 |
| Total CBS latency | 1152.21 ms | 1073.11 ms |
| Replanned agents per call | 8 | 3 |

Selective CBS calls:
- Call 1: L0, group {1,2,5}, 772.36 ms, success
- Call 2: L1, group {0,1,3}, 300.75 ms, success

Selective final stop reason:
RECALL_LIMIT_EXCEEDED

Both CBS calls succeeded, but Selective Hybrid did not reach all goals.

## 4. Interpretation
- CBS-based methods succeeded in the 2-robot and 4-robot scenarios.
- In the 8-robot scenario, Pure CBS and Global Hybrid succeeded.
- Selective replanned 3 of 8 robots per CBS call, but stopped after reaching its recall limit.
- The measured Selective CBS latency was lower, but this does not establish a performance advantage because its episode did not finish successfully.
- The compared methods do not have identical trigger and CBS budget policies.
- Results are DEV evidence, not a formal fair or held-out evaluation.

## 5. Raw Evidence
- 2 robots: compare_20261207_175142
- 4 robots: compare_20261207_175327
- 8 robots (IL, Selective): compare_20261207_175551
- 8 robots (Safety, Pure CBS, Global): compare_20261207_180215

Archive: docs/evidence/dec07_mapf_simulation_logs.zip
