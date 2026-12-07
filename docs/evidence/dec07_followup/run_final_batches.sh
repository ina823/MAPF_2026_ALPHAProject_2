#!/bin/bash
# Canonical final batches (frozen code). Run from the worktree root.
set -u
export PYTHONHASHSEED=0
PY=../alpha2_test_env/Scripts/python.exe
SR=C:/Users/ina05/Desktop/MAPF/MAPF_ALPHA2_CBS_CHECK/third_party/multi_agent_path_planning/centralized/cbs
O=outputs/dec07_eval/final
mkdir -p $O
vs() { for v in "$@"; do printf -- "--variant %s " "$v"; done; }
$PY -m scripts.run_recall_policy_dev --solver-root $SR --scenario scenarios/warehouse_v3_dev/scenario_wh8a_9x8.json \
  $(vs SEL_N2 SEL_N3 SEL_N4 SEL_N6 SEL_N8 SEL_PA6 SEL_PA8 SEL_N2_DEFER SEL_N3_DEFER SEL_N4_DEFER SEL_N6_DEFER SEL_N8_DEFER SEL_PA6_DEFER SEL_PA8_DEFER \
       GLOBAL_N2 GLOBAL_N3 GLOBAL_N4 GLOBAL_N6 GLOBAL_N8 GLOBAL_PA6 GLOBAL_PA8 GLOBAL_N6_DEFER GLOBAL_PA6_DEFER) \
  --repeats 3 --out-dir $O/F1_n8_recall_sweep > $O/F1.log 2>&1; echo "F1 exit $?" >> $O/status.txt
$PY -m scripts.run_recall_policy_dev --solver-root $SR --scenario scenarios/controlled/scenario_corridor_bay_n2.json \
  --scenario scenarios/controlled/scenario_bottleneck_n4.json --scenario scenarios/warehouse_v3_dev/scenario_wh8a_9x8.json \
  $(vs IL_ONLY SAFETY_ONLY PURE_CBS GLOBAL_N2 SEL_N2 SEL_PA6_DEFER SEL_N6_DEFER GLOBAL_PA6_DEFER) \
  --repeats 3 --out-dir $O/F2_compare_n2_n4_n8 > $O/F2.log 2>&1; echo "F2 exit $?" >> $O/status.txt
$PY -m scripts.run_recall_policy_dev --solver-root $SR --scenario scenarios/warehouse_v3_scale_dev/scenario_wh16a.json \
  --scenario scenarios/warehouse_v3_scale_dev/scenario_wh16b.json \
  $(vs IL_ONLY SAFETY_ONLY PURE_CBS GLOBAL_N2 GLOBAL_PA6_DEFER SEL_N2 SEL_PA6_DEFER SEL_N6_DEFER) \
  --repeats 1 --out-dir $O/F3_scale_n16 > $O/F3.log 2>&1; echo "F3 exit $?" >> $O/status.txt
$PY -m scripts.run_recall_policy_dev --solver-root $SR --scenario scenarios/warehouse_v3_scale_dev/scenario_wh32a.json \
  --scenario scenarios/warehouse_v3_scale_dev/scenario_wh32b.json \
  $(vs IL_ONLY SAFETY_ONLY PURE_CBS GLOBAL_N2 GLOBAL_PA6_DEFER SEL_N2 SEL_PA6_DEFER) \
  --repeats 1 --out-dir $O/F4_scale_n32 > $O/F4.log 2>&1; echo "F4 exit $?" >> $O/status.txt
$PY -m scripts.run_recall_policy_dev --solver-root $SR --scenario scenarios/warehouse_v3_scale_dev/scenario_wh64a.json \
  $(vs IL_ONLY PURE_CBS GLOBAL_N2 GLOBAL_PA6_DEFER SEL_N2 SEL_PA6_DEFER) --data-role STRESS \
  --repeats 1 --out-dir $O/F5_stress_n64 > $O/F5.log 2>&1; echo "F5 exit $?" >> $O/status.txt
echo ALL_DONE >> $O/status.txt
