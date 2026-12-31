# Delta Robot ROS 2 Control Stack

[![ROS 2 Jazzy](https://img.shields.io/badge/ROS_2-Jazzy-22314E?logo=ros&logoColor=white)](https://docs.ros.org/en/jazzy/)
[![Ubuntu 24.04](https://img.shields.io/badge/Ubuntu-24.04-E95420?logo=ubuntu&logoColor=white)](https://releases.ubuntu.com/noble/)
[![C++17](https://img.shields.io/badge/C%2B%2B-17-00599C?logo=cplusplus&logoColor=white)](https://en.cppreference.com/w/cpp/17)
[![Arduino UNO](https://img.shields.io/badge/Arduino-UNO-00878F?logo=arduino&logoColor=white)](firmware/Control_Delta.ino)
[![Tests](https://github.com/Boggiiii/Delta-Robot-ROS2/actions/workflows/test.yml/badge.svg?branch=main)](https://github.com/Boggiiii/Delta-Robot-ROS2/actions/workflows/test.yml)
[![License](https://img.shields.io/github/license/Boggiiii/Delta-Robot-ROS2)](LICENSE)

A ROS 2 (Jazzy) workspace for controlling a **3-DOF delta robot** over a serial link to an Arduino. Built during the [RWTH Aachen International Academy ROS2 Summer School](https://www.academy.rwth-aachen.de/) (June–July 2026).

The stack includes serial communication, inverse/forward kinematics, a trajectory planning action server with cubic spline interpolation, and a pseudo-Arduino node for hardware-free simulation.

<p align="center">
  <img src="figures/delta_robot_photo.png" width="70%" alt="Fully assembled delta robot wired to the Arduino UNO"/>
</p>
<p align="center">
  <em>Fully assembled delta robot.</em>
</p>

---

## Features

- **Open-loop control**: Cartesian goals → inverse kinematics → serial → Arduino → serial read → forward kinematics → joint state visualization in RViz. The commanded trajectory is feedforward — measured joint states drive visualization and a final convergence check, not a correction term (the servos have no position feedback to close the loop on)
- **Multi-point trajectory planning**: pass `n` via points; a natural cubic spline with quintic smoothstep timing generates a smooth, C²-continuous path
- **Simulation without hardware**: a `pseudo_arduino` node stands in for the Arduino over a virtual serial link (`socat`), so the entire stack runs on a computer alone
- **Modular launch structure**: clean `{Pseudo, Arduino} × {base, +Traj}` launch matrix

---

## Architecture

```mermaid
flowchart TD
  A["ros2 action send_goal /trajectory_plan<br/>x[ ] y[ ] z[ ] — n via points, mm"]
  B["trajectory_plan_server<br/>cubic spline + quintic time law"]
  C["ikin_server<br/>x,y,z → 3 motor angles (deg)"]
  D["serial write<br/>m1, m2, m3 + LF"]
  E["Arduino / pseudo_arduino<br/>reject outside 0–90°, writeMicroseconds"]
  F["delta_joint_pub<br/>J:AA.A,BB.B,CC.C — 18-byte frame"]
  G["direct_kinematics<br/>3 angles → 12 joint values"]
  H["/joint_states (m, rad)"]
  I["robot_state_publisher → RViz"]

  A --> B --> C --> D --> E --> F --> G --> H --> I
  H -.->|"start knot + convergence check"| B
  B -.->|"feedback: setpoint, via_index"| A

  linkStyle 0,1,2,3 stroke:chocolate
  linkStyle 4,5,6,7 stroke:lightseagreen
  linkStyle 8,9 stroke:lightseagreen
```

Orange is the command path (setpoints out); teal is the state path (measurement back). The dashed edges are read-only — the measured position seeds the spline's start knot and decides convergence, but never corrects a command in flight, which is what makes the control open-loop.

### Packages

| Package | Role |
|---------|------|
| `delta_robot_serial` | Nodes, custom `srv`/`action`, kinematics headers |
| `delta_robot_description` | URDF, meshes, RViz config, launch files |
| `serial` | Vendored [wjwwood/serial](https://github.com/wjwwood/serial) library |

### Nodes

| Node | Description |
|------|-------------|
| `ikin_server` | Provides the `/ikin_server` service. Computes inverse kinematics per arm (α = 0°, 120°, 240°) using a Weierstrass half-angle substitution. Writes motor angles to serial. Unreachable positions return NaN and send nothing. |
| `delta_joint_pub` | Reads motor angles from serial, runs forward kinematics, publishes `sensor_msgs/JointState` on `/joint_states`. |
| `trajectory_plan_server` | Action server for `/trajectory_plan`. Fits a natural cubic spline through via points, samples it with a quintic smoothstep time law (`s(τ) = 10τ³ − 15τ⁴ + 6τ⁵`), and streams setpoints through the IK service. |
| `pseudo_arduino` | Simulation-only. Creates a `socat` PTY pair and emulates the Arduino, following commands at up to 50°/s. |

### Interfaces

**Service** — `srv/Ikin.srv`
```
float64 x, y, z          # Request: Cartesian position (mm)
---
float64 phi_11, phi_21, phi_31  # Response: motor angles (deg)
```

**Action** — `action/PosTraj.action`
```
float64[] x, y, z        # Goal: n via points (mm)
---
float64 x, y, z          # Result: final measured position (mm)
---
float64 x, y, z          # Feedback: current setpoint (mm)
uint32 via_index          # which via point it heads toward
```

---

## Design Decisions

The course stopped at single-target motion: send one Cartesian point, move there, stop. Everything below extends that into smooth multi-point trajectories.

### Via points instead of a single target

The action Goal was widened from three scalars to three parallel arrays (`float64[] x, y, z` in [`action/PosTraj.action`](src/delta_robot_serial/action/PosTraj.action)), so one goal describes a whole route rather than one destination. Feedback gained a `via_index` field alongside the commanded setpoint, so a client can tell which leg of the route is executing, not just where the tool is.

The original behaviour is preserved rather than replaced: a single-element goal has exactly one knot beyond the start, the spline degenerates to a straight line, and the move is the point-to-point one from before. Malformed goals — empty arrays, or `x`/`y`/`z` of unequal length — are rejected up front in `handle_goal` instead of failing partway through execution.

### A cubic spline through the via points, not a chain of moves

Chaining point-to-point moves would make the tool stop dead at every intermediate point. Instead the via points are treated as knots of a **natural cubic spline** ([`include/spline_trajectory.h`](src/delta_robot_serial/include/spline_trajectory.h)), which is C²-continuous and passes *through* every one of them without pausing. The header is self-contained and solves the tridiagonal system with a Thomas-algorithm pass.

The spline is parameterised by **cumulative chord length** rather than knot index. This keeps the sampling density uniform in space, so a route with one short hop and one long sweep is sampled evenly along its whole length instead of crowding samples into the short leg.

One honest caveat: a cubic spline can overshoot the convex hull of its knots. An intermediate sample can therefore land outside the reachable workspace even when every via point you supplied is comfortably inside it — the server finds this before moving and aborts the goal. Keeping via points away from the workspace boundary avoids this.

### Quintic smoothstep timing, applied once over the whole path

Motion along the spline is timed by a quintic smoothstep, `s(τ) = 10τ³ − 15τ⁴ + 6τ⁵`, rather than a trapezoidal velocity profile. Its first *and* second derivatives vanish at both ends, so the servos see no step change in acceleration when the move starts or finishes. A trapezoidal profile is jerk-discontinuous at its corners, which geared SG90s transmit as an audible jolt.

The time law is applied once across the entire path, not per segment — so the tool accelerates once at the start and decelerates once at the end, gliding through the intermediate via points instead of easing in and out of each. Setpoints are sent at 30 Hz for the whole duration of the move.

The duration comes from two parameters of `trajectory_plan_server`:

| Parameter | Default | Meaning |
|---|---|---|
| `move_duration_s` | 3.0 | Shortest streaming time of a move, in seconds |
| `max_joint_speed_deg_s` | 45.0 | Highest planned motor speed, in degrees per second |

Before moving, the server runs the inverse kinematics over the whole path. If a motor would exceed the speed limit, the move is stretched and a warning is logged. If a point is unreachable or a motor would be more than 0.5° outside its 0–90° range, the goal is aborted before anything is sent to the robot.

---

## Hardware

- **Microcontroller**: Arduino UNO — firmware in [`firmware/Control_Delta.ino`](firmware/Control_Delta.ino)
- **Actuators**: 3× SG90 servo motors (limited to 0–90°, pulses of 544–1472 µs)
- **Robot**: 3-DOF delta parallel mechanism
- **Serial protocol**: 115200 baud, host sends `"m1, m2, m3\n"` (deg), Arduino echoes `J:AA.A,BB.B,CC.C\r\n`

Geometry constants: proximal link 50 mm, distal link 93 mm, base offset 28 mm, platform offset 20 mm. The kinematics read these from [`include/delta_geometry.h`](src/delta_robot_serial/include/delta_geometry.h).

---

## Getting Started

### Prerequisites

- Ubuntu 24.04
- ROS 2 Jazzy
- `colcon` build tools
- `socat` (for simulation mode): `sudo apt install socat`
- ROS 2 packages: `robot_state_publisher`, `joint_state_publisher_gui`, `rviz2`, `rqt_gui`, `xacro`

The ROS dependencies are declared in each `package.xml`, so the simplest way to install them is from the workspace root:

```bash
rosdep install --from-paths src --ignore-src -r -y
```

Or explicitly:

```bash
sudo apt install ros-jazzy-robot-state-publisher ros-jazzy-joint-state-publisher-gui \
                 ros-jazzy-rviz2 ros-jazzy-rqt-gui ros-jazzy-xacro
```

The `serial` library needs no callout — it is vendored in `src/` and built by `colcon` along with everything else.

### Build

```bash
cd Delta-Robot-ROS2    # the folder you cloned
colcon build
source install/setup.bash    # required in every terminal after building
```

If you built an older version, delete `build/`, `install/` and `log/` first: some programs were renamed, and the old ones would stay behind.

### Test

```bash
colcon test --packages-select delta_robot_serial delta_robot_description
colcon test-result --verbose
```

The tests check the kinematics in both directions, the spline, the planner's checks before a move and the serial messages, including the Arduino firmware's side of them. They also check that every goal in [`example_trajectories.md`](example_trajectories.md) stays within the motor range and speed limit. They need no hardware or simulator. GitHub also runs them on every push.

To look for likely bugs with `clang-tidy` (rules in [`test/clang-tidy.yaml`](src/delta_robot_serial/test/clang-tidy.yaml)):

```bash
colcon build --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
clang-tidy -p build/delta_robot_serial --config-file=src/delta_robot_serial/test/clang-tidy.yaml --quiet \
  src/delta_robot_serial/src/*.cpp src/delta_robot_serial/test/*.cpp
```

### Run (simulation — no hardware needed)

```bash
ros2 launch delta_robot_description PseudoArduinoTraj.launch
```

Send a trajectory goal with multiple via points:
```bash
ros2 action send_goal /trajectory_plan delta_robot_serial/action/PosTraj \
  "{x: [30,30,-30,-30], y: [0,30,30,0], z: [-110,-112,-112,-110]}" --feedback
```

The server runs one goal at a time and rejects any goal sent while another is running. To redirect the robot, cancel the current goal and wait for its result before sending the new one.

More tested goals are in [`example_trajectories.md`](example_trajectories.md).

Call the IK service directly. This also moves the robot, without the path check:
```bash
ros2 service call /ikin_server delta_robot_serial/srv/Ikin "{x: 0.0, y: 0.0, z: -110.0}"
```

### Run (real robot)

**Flash [`firmware/Control_Delta.ino`](firmware/Control_Delta.ino) to the Arduino first**, and again whenever it changes: older firmware uses a message format that this version ignores. On power-up it moves all three motors to 0°, so keep the arms clear. Then **check which port it enumerated on** — the launch files assume `/dev/ttyUSB0`, but a second USB serial device (or a board using a CH340 clone chip) can push it to `ttyUSB1`, `ttyACM0`, and so on:

```bash
ls /dev/ttyUSB* /dev/ttyACM*
```

If it is on `/dev/ttyUSB0` the defaults are correct:

```bash
ros2 launch delta_robot_description ArduinoTraj.launch
```

Otherwise pass the port explicitly:

```bash
ros2 launch delta_robot_description ArduinoTraj.launch serial_port:=/dev/ttyUSB1 baudrate:=115200
```

### Launch files

| Launch file | Description |
|-------------|-------------|
| `PseudoArduino.launch` | Simulated base stack (no trajectory server) |
| `PseudoArduinoTraj.launch` | Simulated stack + trajectory action server |
| `Arduino.launch` | Real robot base stack |
| `ArduinoTraj.launch` | Real robot + trajectory action server |
| `JointStatePublisher.launch` | URDF visualization only (no serial) |

---

## Units

| Quantity | Unit |
|----------|------|
| Action goal/result/feedback `x, y, z` | mm |
| IK service request `x, y, z` | mm |
| IK service response `phi_*` | degrees |
| Serial protocol angles | degrees |
| `/joint_states` prismatic (platform x, y, z) | metres |
| `/joint_states` revolute | radians |

---

## Housekeeping

Stopping a launch with Ctrl-C also stops the `socat` process behind the virtual serial link. If a program was killed or a launch did not stop cleanly, clean up before relaunching:

```bash
pkill -f trajectory_plan_server; pkill -f pseudo_arduino; pkill socat
ros2 daemon stop
```

---

## Troubleshooting

### The robot appears in RViz with its links detached

The arms float unattached to the base because no transforms are being published, which means `delta_joint_pub` is not publishing `/joint_states`. Check whether it is still running — if it exited during startup, the launch log will show it, since a dead node does not stop the rest of the stack from coming up:

```bash
ros2 topic hz /joint_states     # should report ~50 Hz
ros2 node list | grep delta_joint_pub
```

On the real robot, old firmware causes the same symptom — see [below](#the-real-robot-does-not-move).

### RViz and rqt crash when launched from VS Code

If VS Code is installed as a snap, its built-in terminal passes its own library paths to the programs it starts, and RViz fails with an error such as `symbol lookup error: /snap/core20/...`. Launch from a normal terminal instead.

### `Unable to open port ... after 50 attempts`

The port never appeared within the retry window. In simulation, confirm `socat` is installed (`command -v socat`) and that no stale process is holding the PTY pair — see Housekeeping above. On real hardware, check the device actually exists and that you have permission:

```bash
ls /dev/ttyUSB*                    # confirm the port, and pass it as serial_port:=
groups | grep dialout              # if absent: sudo usermod -aG dialout $USER, then re-login
```

All real-robot launch files default to `/dev/ttyUSB0`. If your board enumerated elsewhere, pass the right one with `serial_port:=`.

### The real robot does not move

- **Every goal aborts with `No new /joint_states`:** the flashed firmware is probably out of date. Firmware that echoes whole degrees (`J:AA,BB,CC`) no longer matches `delta_joint_pub`, so flash the current [`firmware/Control_Delta.ino`](firmware/Control_Delta.ino).
- **Positions are reported but the arms stand still:** the Arduino echoes the angles it was sent, not measured ones, so this looks the same as a working robot. Check that the servos are on pins 5, 6 and 7 with adequate power — an UNO's 5 V rail cannot drive three SG90s under load, so use a separate supply with a common ground.

---

## License

This project is licensed under the MIT License — see [LICENSE](LICENSE) for details.

## Acknowledgements

Developed during the RWTH Aachen International Academy ROS2 Summer School, July 2026.
