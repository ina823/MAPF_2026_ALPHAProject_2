# Measurement and Evidence Notes

## Selective Position Errors

The following values are last-logged-move odometry errors:

- Blue: 0.0435 m
- Green: 0.0485 m
- Yellow: 0.0485 m

These values are not independently verified
final-goal ground-truth errors.

The original metrics.json retains null
for position_errors_m.

## Selective Experiment Classification

The Selective DEV experiment is Class D.

The outside-group robot reached its goal
before the CBS recovery trigger.

This is not a moving-outside P3 case.

## Evidence Manifest

sha256_manifest.txt belongs to the original
evidence audit snapshot.

Files added afterward are not necessarily
included in that original manifest.

## Experimental Scope

All three Gazebo experiments used offline-generated
Python paths followed by staged ROS 2/Gazebo replay.

No real-time IL/CBS integration is claimed.
