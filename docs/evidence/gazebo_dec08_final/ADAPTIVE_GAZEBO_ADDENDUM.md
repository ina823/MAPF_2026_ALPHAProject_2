# Frozen Adaptive Selective — Gazebo Supplemental Validation

Date: 2026-12-08

## Experiment identity
- Policy freeze: 2da2533
- Runtime code: 1cc8e1f
- Variant: SEL_PACK_N48_G4_SF_ER
- Scenario: supplemental 3-robot P3F-derived DEV demonstration
- This is NOT the held-out Test experiment.

## Results
- Gazebo: PASS
- Python termination: SUCCESS
- Python all at goal: True
- Python steps: 9
- Adaptive requests: 1
- Partial CBS groups: [[0, 1]]
- IL steps: 6
- CBS execution steps: 3
- Trigger timestep: 3
- Robot-to-robot contacts: 0
- Contact packets: 2699702
- Blue final odometry error: 0.040244 m
- Green final odometry error: 0.047915 m
- Yellow final odometry error: 0.048256 m
- Gazebo state.tlog bytes: 369426432

## Scope and limitations
- Offline Python trajectory generation followed by staged Gazebo replay.
- Not real-time IL/CBS execution.
- MAPF walls were not physical Gazebo obstacles.
- Odometry errors are not ground-truth errors.
- No collisions were detected in the monitored contact topics.
- One three-robot run does not establish Adaptive's superiority.
- This run does not reproduce the 8/16/32-robot held-out Test.

## Source archive
- Original run: /workspace/mapf_results/adaptive_gazebo_20261208_090438
- Original state.tlog remains in the original Gazebo run directory.
- Large state recordings and videos are excluded from Git.
- Algorithm policy and original experiment results are unchanged.
