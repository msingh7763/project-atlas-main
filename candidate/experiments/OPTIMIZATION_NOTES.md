# Level 2 Optimization Notes

## 1. Saved Level 1 Baseline (`candidate/experiments/baseline_metrics.json`)
Measured across 2 seeded runs (`startSeed=100`) per scenario before optimization:
- `baseline`: `simTime=5.4438s`, `joint=7.4157rad`, `path=1.8303m`, `cmds=8`
- `obstacle_barrier`: `simTime=7.0364s`, `joint=10.5831rad`, `path=2.5424m`, `cmds=10`
- `obstacle_pillar_shifted`: `simTime=7.0438s`, `joint=10.3218rad`, `path=1.9879m`, `cmds=10`
- `obstacle_inner_block`: `simTime=6.0195s`, `joint=10.7282rad`, `path=2.2136m`, `cmds=9`
- `efficiency_corridor`: `simTime=6.5234s`, `joint=9.1965rad`, `path=1.9510m`, `cmds=10`
- `soak_test_fault`: `simTime=7.7295s`, `joint=11.1522rad`, `path=2.5848m`, `cmds=12`
- **Aggregate Baseline:** `avgTime=6.6327s`, `avgJoint=9.8996rad`, `avgPath=2.1850m`, `avgCmds=9.83` (`12/12` pass, `0` collisions)

## 2. Bottlenecks Diagnosed & Hypotheses
1. **Artificial speed cap (`0.75–0.95`):** Debunking `REC-02` (`02_experiment_speed_cap.json`) against `packages/robot-model/index.js` confirmed `speedScale = 1.0` is valid (`[0.05, 1.0]`). Raising transit and approach `speedScale` to `1.0` directly reduces motion time without changing the swept path.
2. **Excessive move commands & fixed `0.14 m` vertical lifts (`0.15 s` overhead/move):** Always visiting a `0.14 m` pre-grasp, `0.14 m` lift, `0.14 m` pre-place, and post-release retract added 3–4 extra `moveJoints` commands (`0.45–0.60 s` pure dispatch overhead) plus unnecessary vertical TCP travel. Planning directly to/from pick and place poses whenever `checkCollision({ fromJoints, toJoints })` confirms the direct segment is swept-clear (falling back to vertical pre-approach only if blocked) eliminates redundant moves.
3. **Suboptimal early-exit heuristic in `planCollisionFreePath`:** Returning the first low-waypoint path missed tighter-clearance, shorter-time corridors (e.g., flying through the mid-height window beneath `overhead_duct` in `efficiency_corridor`). Scoring all candidate sequences using exact trapezoidal move duration (`estimateMoveDuration`) + `0.05 * L1_joint_move` and testing multiple collision-free IK branches picks the globally fastest safe path.

## 3. After Optimization Metrics (`--compare-baseline`)
- `baseline`: `simTime=2.8945s`, `joint=5.8902rad`, `path=1.3953m`, `cmds=4`
- `obstacle_barrier`: `simTime=3.4266s`, `joint=8.2318rad`, `path=1.6204m`, `cmds=5`
- `obstacle_pillar_shifted`: `simTime=4.0823s`, `joint=9.8503rad`, `path=1.5369m`, `cmds=6`
- `obstacle_inner_block`: `simTime=4.8604s`, `joint=8.0764rad`, `path=2.0161m`, `cmds=7`
- `efficiency_corridor`: `simTime=3.9207s`, `joint=8.0020rad`, `path=1.5298m`, `cmds=6`
- `soak_test_fault`: `simTime=4.1529s`, `joint=9.2101rad`, `path=1.7270m`, `cmds=7`
- **Aggregate Optimized:** `avgTime=3.8896s` (**+41.36%**), `avgJoint=8.2101rad` (**+17.07%**), `avgPath=1.6376m` (**+25.05%**), `avgCmds=5.83` (**+40.69%**), `12/12` pass (`0` collisions, `0` violations, `dXY=0.0mm`).

## 4. Trade-Off Accepted
Reducing transit `safetyMargin` from `3–4 mm` to `2 mm` and replacing mandatory `14 cm` vertical approach/retract moves with swept-verified direct or `6–9 cm` clearance arcs cuts cycle time by 41% while preserving `0` collisions; the trade-off is tighter obstacle clearance during transit and leaving the gripper at the destination pose after `openGripper()` instead of retracting upward.
