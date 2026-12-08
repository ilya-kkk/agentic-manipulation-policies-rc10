# Composite contact checks, without moving the robot

The reference is [Apple AMP d887c5f](https://github.com/apple-aiml-research/ml-amp/tree/d887c5f2accb258a633cd6d3db308adc677a7a27/src/amp/planning), the revision checked in the running agent image.

- [`assist/predict.py`](https://github.com/apple-aiml-research/ml-amp/blob/d887c5f2accb258a633cd6d3db308adc677a7a27/src/amp/planning/assist/predict.py): `after_pick` retains the measured object-to-TCP offset; `after_place` subtracts a predicted release height. These are predicted states, not proof of a physical grasp or release.
- [`assist/execute.py`](https://github.com/apple-aiml-research/ml-amp/blob/d887c5f2accb258a633cd6d3db308adc677a7a27/src/amp/planning/assist/execute.py) gets that height from `check_place`; it defaults to zero on unavailable/nonfinite results. [`place.py`](https://github.com/apple-aiml-research/ml-amp/blob/d887c5f2accb258a633cd6d3db308adc677a7a27/src/amp/planning/place.py) estimates the height from geometry under the placed object.
- [`motion.py`](https://github.com/apple-aiml-research/ml-amp/blob/d887c5f2accb258a633cd6d3db308adc677a7a27/src/amp/planning/motion.py) uses phase-specific carry/release/retreat rules. RC10 uses its measured jaw geometry and full MoveIt scene, not Apple's Robotiq profile or a blanket gripper/table exemption.

On RC10 only the two distal pad collision solids can touch the selected object. Each proximal carriage, the housing, cameras, support, other objects, octomap and robot self-collision remain checked. The same geometry is present in Gazebo; fixed-joint lumping yields two original-size solids on each physical finger. A 40 mm object centered at the fingertip can legitimately intersect a carriage: the close is refused in that case, not forced through.

Before retreat the predictor keeps the object in world coordinates and checks the column it could occupy in a vertical drop to the known horizontal table. It declines to bound an unsupported/out-of-footprint drop. This does **not** predict bounce, sliding, or a settled pose: `release_settled_pose` remains `NOT CHECKED`. Opening with an occluded object leaves an unresolved release, a conservative collision obstacle, and no confirmed held-object claim. A fresh observation and measured open pads must resolve it before arm motion.

Arm dispatch uses the stored trajectory payload. The read-only test checks byte identity after revalidation and that failed revalidation does not dispatch. Conditional jaw actions still plan against measured finger positions; they are not fixed precomputed joint tracks. Collision checks sample knot-to-knot and the controller spline (≤0.01 rad joint-space travel per interval), not continuous collision proofs.

## Reproduce
From this checkout, using the existing ROS image and the running stack **only** for scene/FK reads:

```bash
docker run --rm --network container:rc10_amp-rc10-1 --ipc container:rc10_amp-rc10-1 \
  -e ROS_DOMAIN_ID=87 -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  --volumes-from rc10_amp-amp-bridge-1:ro -v "$PWD/src:/ws/src:ro" \
  -v "$PWD/tests:/review/tests:ro" --entrypoint bash rc10_amp-rc10 -c '
    source /ws/install/setup.bash && cd /tmp &&
    colcon build --base-paths /ws/src/rc10_collision_snapshot --packages-select rc10_collision_snapshot &&
    source /tmp/install/local_setup.bash &&
    export PYTHONPATH=/ws/src/amp_ros_bridge:/ws/src/rc10_examples:$PYTHONPATH &&
    python3 /review/tests/manipulation/private_pad_checker.py'
```

The private checker uses a unique service name and the worktree URDF/SRDF. Its reader creates no controller clients and allows only FK, scene reads and collision checks. Evidence is printed as `verification fixture` and `timing fixture`: the first is a positive **predicted** lift boundary, not measured physical lift; the second gives failing joint, timestamp, value, limit and minimum duration, with subsequent collision stages `NOT CHECKED`.
