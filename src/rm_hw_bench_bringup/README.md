# rm_hw virtual/real CAN bench

This package launches the controllers, hardware interface, robot description and
display stack from this workspace:

```text
hero_chassis_controller
    -> rm_hw
    -> SocketCAN
    -> virtual_c620 or a real C620 bus
```

## Build

Run from the workspace root:

```bash
scripts/build_bench.sh
```

This intentionally builds only the bench packages. The unrelated `navigation`
package is not required and may have extra system dependencies.

## Start

Hero mode, four virtual motors:

```bash
scripts/run_bench.sh mode:=virtual controller:=hero
```

`run_bench.sh` rebuilds the required packages before launching so C++ and
message changes are not left stale. Use `--no-build` for a faster launch when
the workspace is already current.

Single-motor position mode:

```bash
scripts/run_bench.sh mode:=virtual controller:=position motor_id:=4
```

Real CAN:

```bash
sudo scripts/setup_real_can.sh can0 1000000
scripts/run_bench.sh mode:=real bus:=can0 controller:=position motor_id:=4
```

`teleop` and `dashboard` default to `true`. Disable either explicitly:

```bash
scripts/run_bench.sh teleop:=false dashboard:=false
```

Dashboard URL: <http://127.0.0.1:8620/>

## Arguments

| Argument | Values | Meaning |
|---|---|---|
| `mode` | `virtual`, `real` | Start or omit the virtual C620 |
| `bus` | `vcan0`, `can0`, `can1` | SocketCAN interface |
| `controller` | `hero`, `position` | Four-wheel velocity or single-joint position control |
| `motor_id` | `1..8` | C620 ID used by position mode |
| `teleop` | `true`, `false` | Keyboard node, default true |
| `dashboard` | `true`, `false` | Browser dashboard, default true |
| `rviz` | `true`, `false` | Optional RViz |
| `record` | `true`, `false` | Optional rosbag recording |
| `position_step` | floating point | Position-mode R/F increment |
| `mechanical_reduction` | floating point | Single-joint direction/gear sign and ratio |

`can_source` and `can_interface` are accepted as aliases for `mode` and `bus`.

## Keyboard

Hero mode:

```text
W/S, A/D, Q/E: translation and rotation
Tab: chassis/global frame
```

Position mode:

```text
R: target position += position_step
F: target position -= position_step
```

The first `/joint_states` sample initializes the position target. The node
publishes absolute `std_msgs/Float64` targets to
`/controller/single_joint_position_controller/command`.

## CAN parameter override

`bus` is not only a display label. The launch files override all relevant
SocketCAN parameters:

```text
/rm_hw/bus
/rm_hw/actuators/*/bus
/virtual_c620/can_interface
/bench_dashboard/can_interface
```

The actuator bus fields are important because `rm_hw` groups actuators by their
individual `bus` field when it creates the hardware data maps.
