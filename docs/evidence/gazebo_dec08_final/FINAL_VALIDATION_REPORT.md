# Gazebo Final Validation Report

Date: 2026-12-08

## 1. Experiment Scope

This report documents three Gazebo staged-replay experiments:

1. Pure CBS - 2 robots
2. Global Hybrid DEV - 2 robots
3. Selective Hybrid DEV - 3 robots

The experiments generated robot paths offline using Python
and replayed them through ROS 2 / Gazebo.

These experiments do NOT demonstrate real-time IL/CBS execution.

MAPF map walls were not implemented as physical obstacles
in the Gazebo open-floor environment.

## 2. Gazebo Results

| Metric | Pure CBS | Global Hybrid DEV | Selective Hybrid DEV |
|---|---|---|---|
| Robots | 2 | 2 | 3 |
| Gazebo PASS | PASS | PASS | PASS |
| Python all at goal | Not measured | True | True |
| Robot-to-robot contacts | 0 | 0 | 0 |
| Trigger | Not measured | t=2 | t=7 |
| CBS calls | Not measured | 1 | 1 |
| IL steps | Not measured | 2 | 8 |
| CBS steps | Not measured | 4 | 3 |

Zero contacts means no robot-to-robot contacts were detected
in the monitored Gazebo Contact Sensor topics.

## 3. Position Errors

### Pure CBS

- Blue: 0.005153 m
- Green: 0.049369 m

### Global Hybrid DEV

- Blue: 0.041715 m
- Green: 0.047660 m

### Selective Hybrid DEV

Last logged move odometry errors:

- Blue: 0.0435 m
- Green: 0.0485 m
- Yellow: 0.0485 m

These are odometry-based measurements, not ground truth.

For Selective, final-goal coordinate correspondence
has not been independently audited.

## 4. Selective CBS Recovery

Python execution result:

- Termination: SUCCESS
- All at goal: True
- Total steps: 11
- Trigger: t=7
- Trigger reason: TRIGGER_FULL_REPEAT
- CBS result: EXECUTE:L0
- Selected group: [0, 1]
- Outside group: [2]
- CBS execution: t=8-10
- IL resumed: t=11

Safety validation:

- Partial checks: PASS
- Generic checks: PASS
- Full path guard: PASS
- No vertex conflict
- No edge-swap conflict
- No unplanned movement

The outside robot reached its goal before CBS recovery.

Therefore, this experiment is classified as Class D,
not a moving-outside P3 case.

## 5. Reproducibility and Provenance

Existing Gazebo implementation branch:

feature/ina-ros2-gz-bridge

The evidence directory contains:

- Execution scripts
- Experiment summaries
- Metrics
- Python traces
- Gazebo execution logs
- Replay commands
- Gazebo World files
- ROS 2 Launch file

The scripts use workspace-specific paths and external
ROS 2, Gazebo, Python and CBS dependencies.

The original Gazebo state recordings and MP4 videos
remain outside this evidence package.

The available scripts and evidence have been preserved,
but independent clean-environment reproduction
has not yet been verified.

## 6. Adaptive Selective Hybrid

The newer Adaptive Selective Hybrid is a separate experiment.

Branch:
feature/ina-selective-adaptive-dev

Policy freeze:
2da2533

Final report commit:
1cc8e1f

Adaptive at original audit:
NOT RUN / NOT MEASURED

Later supplemental 3-robot Gazebo run: PASS.
See ADAPTIVE_GAZEBO_ADDENDUM.md.

No Adaptive Gazebo result is inferred
from the older Selective Hybrid DEV experiment.

## 7. Limitations

1. Offline Python path generation followed by staged Gazebo replay.
2. No real-time IL/CBS execution.
3. No physical implementation of MAPF walls.
4. Position errors are odometry-based.
5. Zero detected contacts does not prove safety in all conditions.
6. The Selective experiment is Class D, not a moving-outside P3 case.
7. Adaptive was untested at the initial audit; a later supplemental 3-robot Gazebo run passed.

## 8. Conclusion

All three staged Gazebo replay experiments reported PASS.

No robot-to-robot contacts were detected.

Global Hybrid and Selective Hybrid Python traces
confirmed successful completion.

Selective Hybrid demonstrated partial-group CBS recovery
followed by IL resumption and successful completion.

These findings support the feasibility of replaying
offline-generated MAPF trajectories in ROS 2 / Gazebo,
within the stated experimental limitations.
