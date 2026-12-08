# Gazebo Final Audit — evidence only

Source type: offline Python paths -> staged ROS2/Gazebo execution, NOT real-time IL/CBS.
MAPF walls are not modeled as physical obstacles in the Gazebo open floor.
Unknown measurements are labeled 미측정. Values are not inferred from video appearance.

## Pure CBS / 2 robots
- Gazebo PASS: 확인 (PASS: staged CBS run, final poses and stops, and NO ROBOT-TO-ROBOT CONTACT OBSERVED in 8 monitored contact topics)
- Gazebo final odom errors (m): {'vehicle_blue': 0.005153, 'vehicle_green': 0.049369}
- Robot-to-robot contacts: 0; messages: 846310
- Python all at goal: 미측정
- Trigger: 미측정; CBS calls: 미측정
- Selected CBS group: 미측정; outside: 미측정
- IL steps: 미측정; CBS steps: 미측정
- Source: /workspace/MAPF_2026_ALPHAProject_2/docs/evidence/mapf_gazebo_final
- Frames sampled from MP4 (illustrative, not evidence of collision): 미추출

## Global Hybrid DEV / 2 robots
- Gazebo PASS: 확인 (PASS)
- Gazebo final odom errors (m): {'vehicle_blue': 0.041715, 'vehicle_green': 0.04766}
- Robot-to-robot contacts: 0; messages: 1083637
- Python all at goal: True
- Trigger: {'t': 2, 'reason': 'TRIGGER_FULL_REPEAT'}; CBS calls: 1
- Selected CBS group: 미측정; outside: 미측정
- IL steps: 2; CBS steps: 4
- Source: /workspace/mapf_results/hybrid_video_latest
- Frames sampled from MP4 (illustrative, not evidence of collision): 미추출

## Selective Hybrid P3F DEV / 3 robots
- Gazebo PASS: 확인 (PASS)
- Gazebo final odom errors (m): 미측정
- Robot-to-robot contacts: 0; messages: 2683046
- Python all at goal: True
- Trigger: 7; CBS calls: 1
- Selected CBS group: [0, 1]; outside: [2]
- IL steps: 8; CBS steps: 3
- Source: /workspace/mapf_results/selective_video_latest
- Frames sampled from MP4 (illustrative, not evidence of collision): 미추출

## Provenance
GitHub code branch used earlier: feature/ina-ros2-gz-bridge; Pure CBS audit commit ba58683.
Latest Adaptive policy is DIFFERENT: feature/ina-selective-adaptive-dev, frozen at 2da2533, final report 1cc8e1f.
Adaptive at original audit: 미실행/미측정. Supplemental frozen Adaptive 3-robot Gazebo run: PASS; see ADAPTIVE_GAZEBO_ADDENDUM.md.
All generated snapshots are copies; original experiment directories and logs were not modified.
