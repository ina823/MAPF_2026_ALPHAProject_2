#!/bin/bash
# Formal DEV batches on clean commit; outputs outside the repository. Run from the worktree root.
set -u
export PYTHONHASHSEED=0
PY=../alpha2_test_env/Scripts/python.exe
SR=C:/Users/ina05/Desktop/MAPF/MAPF_ALPHA2_CBS_CHECK/third_party/multi_agent_path_planning/centralized/cbs
O=C:/Users/ina05/Desktop/MAPF/alpha2_runs/dec08_formal
M="IL_ONLY SAFETY_ONLY PURE_CBS GLOBAL_N2 GLOBAL_PA6_DEFER SEL_N2 SEL_PA6_DEFER SEL_COMP_PA6_DEFER SEL_PACK_PA6_DEFER SEL_PACKB_PA6_DEFER GLOBAL_PA12_DEFER SEL_PA12_DEFER SEL_COMP_PA12_DEFER SEL_PACK_PA12_DEFER SEL_PACKB_PA12_DEFER"
vs() { for v in $1; do printf -- "--variant %s " "$v"; done; }
echo "commit $(git rev-parse HEAD) dirty=$(git status --porcelain --untracked-files=no | wc -l)" >> $O/status.txt
$PY -m scripts.run_recall_policy_dev --solver-root $SR --scenario scenarios/warehouse_v3_dev/scenario_wh8a_9x8.json \
  $(vs "$M") --repeats 3 --cbs-calibration 5 --out-dir $O/G1a_wh8a_r3 > $O/G1a.log 2>&1; echo "G1a exit $?" >> $O/status.txt
SC=""; for s in wh16a wh16b wh32a wh32b wh64a; do SC="$SC --scenario scenarios/warehouse_v3_scale_dev/scenario_$s.json"; done
$PY -m scripts.run_recall_policy_dev --solver-root $SR $SC $(vs "$M") --repeats 1 --cbs-calibration 5 \
  --out-dir $O/G1b_scale_existing > $O/G1b.log 2>&1; echo "G1b exit $?" >> $O/status.txt
for n in 8 16 32; do
  SC=""; for w in 2 1; do for k in 1 2 3; do SC="$SC --scenario scenarios/warehouse_v3_multi_dev/scenario_d${n}w${w}_$k.json"; done; done
  $PY -m scripts.run_recall_policy_dev --solver-root $SR $SC $(vs "$M") --repeats 1 --cbs-calibration 5 \
    --out-dir $O/G2_multi_n$n > $O/G2_n$n.log 2>&1; echo "G2_n$n exit $?" >> $O/status.txt
done
H="GLOBAL_PA6_DEFER SEL_PA6_DEFER SEL_COMP_PA12_DEFER SEL_PACK_PA12_DEFER GLOBAL_PA12_DEFER"
SC="--scenario scenarios/warehouse_v3_dev/scenario_wh8a_9x8.json --scenario scenarios/warehouse_v3_scale_dev/scenario_wh16a.json"
for w in 2 1; do for k in 1 2 3; do SC="$SC --scenario scenarios/warehouse_v3_multi_dev/scenario_d16w${w}_$k.json"; done; done
for h in 5 8 FULL; do
  $PY -m scripts.run_recall_policy_dev --solver-root $SR $SC $(vs "$H") --repeats 1 --h-exec $h --cbs-calibration 3 \
    --out-dir $O/G3_hexec_$h > $O/G3_h$h.log 2>&1; echo "G3_h$h exit $?" >> $O/status.txt
done
echo ALL_DONE >> $O/status.txt
