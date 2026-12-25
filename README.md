# KURA NHRC Striker – Booster T1

Brain package (ROS 2, BehaviorTree.CPP v4) for our **striker** robot in the **KURA National Humanoid Robotics Competition (NHRC) at Khalifa University, December 2026**. The format was **2 vs 2 plus 1 substitute** on Booster T1 humanoids.

This is the `brain` package from the **KURA_1.6_Firmware** stack (based on the Booster `robocup_demo`), with our team's tuning for the striker role.

## What the striker does

The striker runs the `StrikerPlay` behavior tree (`behavior_trees/subtrees/subtree_striker_play.xml`). On every tick:

1. **SelfLocate.** Estimates its position on the field from field lines and goalposts.
2. **CamFindAndTrackBall.** Tracks the ball with the head, or scans when the ball is not visible.
3. **CalcKickDir.** Computes the kick direction with a potential field: attraction to the goal, repulsion from field edges and opponents.
4. **StrikerDecide.** Picks one decision: `chase`, `adjust`, `kick`, `shoot` or `find`, plus the lead/support role between field robots.
5. **Actions.** `Chase`, `Adjust` (circle the ball to line up with the kick direction), `Kick` (walking push) or `KickLeg` (leg shot).

## Our tuning

| Area | File | Change |
|---|---|---|
| Near-goal leg shot | `src/brain_tree.cpp` | Leg shot when ≤ 1.5 m from goal, facing goal, ball at feet (3 s cooldown) |
| Chase / adjust switch | `subtree_striker_play.xml` | `chase_threshold` 1.5 → 1.2 m |
| Leg-shot node | `subtree_striker_play.xml` | `KickLeg` enabled for `decision == 'shoot'` outside kick-off |
| High press | `config/config.yaml` | Opponent possession acquire / release 1.0/1.5 → 1.3/1.8 m |
| Walk-back speed in ball search | `subtree_find_ball.xml` | `vx_limit` 0.7 → 1.0 |

## Build and run (on the robot)

```bash
cd ~/Workspace/NHRC/KURA_1.6_Firmware
./scripts/build.sh
./scripts/start.sh tree:=game      # official match (listens to the GameController)
./scripts/stop.sh
```

The robot clock resets on reboot. Set it before a C++ build so make does not skip changed files:

```bash
sudo date -s "YYYY-MM-DD HH:MM:SS"
```

## Not included

- `third_party/booster_sdk_1_6`: the Booster SDK headers (see `CMakeLists.txt`). Get them from the Booster T1 firmware 1.6 release.
- The vision package and model weights, and the other firmware packages.

## License

Apache License 2.0. See `brain/LICENSE`, inherited from the upstream code.
