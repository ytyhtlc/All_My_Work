# DynamicX robot control workspace

This repository contains the complete ROS Noetic catkin workspace used for the
Hero chassis controller, `rm_hw`, robot descriptions, virtual C620 bench and
browser dashboard.

## Main components

| Path | Purpose |
|---|---|
| `src/hero_chassis_controller` | Hero four-wheel and single-joint position controllers |
| `src/rm_control/rm_hw` | Current SocketCAN hardware interface |
| `src/rm_control/rm_msgs` | ROS control messages |
| `src/rm_description` | Hero/chassis robot descriptions and mechanisms |
| `src/rm_description_for_task` | Display-oriented descriptions and RViz configurations |
| `src/virtual_c620` | SocketCAN virtual C620/M3508 drives |
| `src/c620_bench_msgs` | Virtual bench messages and services |
| `src/bench_dashboard` | Browser-based ROS/CAN dashboard |
| `src/rm_hw_bench_bringup` | Hero/single-motor virtual and real CAN launches |

## Build

```bash
scripts/build_bench.sh
```

The bench build intentionally limits itself to the motion-control and virtual
bench packages. The navigation package is independent and may require
additional system packages such as `gmapping`.

## Run

```bash
# Hero controller + four virtual motors + teleop + dashboard
scripts/run_bench.sh mode:=virtual controller:=hero

# One C620 in position mode
scripts/run_bench.sh mode:=virtual controller:=position motor_id:=4

# Real SocketCAN
sudo scripts/setup_real_can.sh can0 1000000
scripts/run_bench.sh mode:=real bus:=can0 controller:=position motor_id:=4
```

`teleop` and `dashboard` default to `true`. Use `teleop:=false` or
`dashboard:=false` to disable them.

## Version history

The original package repositories were imported into this monorepo with their
commit histories retained:

```text
src/hero_chassis_controller
src/rm_control
src/rm_description
src/rm_description_for_task
src/rm_template
src/simple_chassis_controller
```

Inspect the full history with:

```bash
git log --oneline --decorate --all
```

Create a feature branch for each assessment change and tag verified
demonstration versions:

```bash
git switch -c feature/my-change
git add <paths>
git commit -m "Describe the change"
git push -u origin feature/my-change

git tag -a assessment-demo-v1 -m "Verified assessment demonstration"
git push origin assessment-demo-v1
```
