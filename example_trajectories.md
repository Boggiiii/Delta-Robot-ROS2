# Example trajectories

Five tested goals for the `/trajectory_plan` action (`delta_robot_serial/action/PosTraj`). All positions are in millimetres.

The robot passes through every via point without stopping, on a smooth curve (a cubic spline). It therefore **never makes sharp corners**: it rounds them, and can swing wider than the points themselves. The shapes below describe the path the robot really follows, not straight lines between the points.

| Goal | Path | Via points | Ends near |
|---|---|---|---|
| [1](#1-wide-arch) | Wide arch | 4 | (−30, 0, −110) |
| [2](#2-hook) | Hook | 3 | (−28, −20, −112) |
| [3](#3-s-curve) | S-curve | 4 | (30, 0, −110) |
| [4](#4-u-shaped-dip) | U-shaped dip | 3 | (−30, 0, −108) |
| [5](#5-diagonal-climb) | Diagonal climb | 3 | (−25, −25, −90) |

## Before you start

Start the simulator:

```bash
ros2 launch delta_robot_description PseudoArduinoTraj.launch
```

Then send the goals from a second terminal, in the workspace folder:

```bash
source install/setup.bash
```

Every path starts at the robot's current position. The shapes below are for a start from home, about (0, 0, −72.7); from another position, mainly the first part looks different.

With `--feedback`, `via_index` shows which via point the robot is heading toward, counting from 0.

## 1. Wide arch

The four points are the corners of a rectangle, but the path is an arch: up one side, around the top and down the other. Between the two far corners it swings out to about y = 42, although the points stop at y = 30.

```bash
ros2 action send_goal /trajectory_plan delta_robot_serial/action/PosTraj \
  "{x: [30,30,-30,-30], y: [0,30,30,0], z: [-110,-112,-112,-110]}" --feedback
```

## 2. Hook

The three points form a triangle. The path runs from the first to the second, turns in a wide curve and ends at the third, so the triangle is not closed.

```bash
ros2 action send_goal /trajectory_plan delta_robot_serial/action/PosTraj \
  "{x: [0,28,-28], y: [30,-20,-20], z: [-112,-112,-112]}" --feedback
```

## 3. S-curve

Crosses the workspace from left to right in a smooth S, swinging to y = 25 and then to y = −25, slightly lower in the middle.

```bash
ros2 action send_goal /trajectory_plan delta_robot_serial/action/PosTraj \
  "{x: [-30,-10,10,30], y: [0,25,-25,0], z: [-110,-114,-114,-110]}" --feedback
```

## 4. U-shaped dip

Moves along x and dips 14 mm in the middle, like a shallow U seen from the side.

```bash
ros2 action send_goal /trajectory_plan delta_robot_serial/action/PosTraj \
  "{x: [30,0,-30], y: [0,0,0], z: [-108,-122,-108]}" --feedback
```

## 5. Diagonal climb

Goes down to the lowest point, curves out along the x-y diagonal, then turns back and climbs to the opposite side.

```bash
ros2 action send_goal /trajectory_plan delta_robot_serial/action/PosTraj \
  "{x: [0,20,-25], y: [0,20,-25], z: [-120,-110,-90]}" --feedback
```

## Writing your own goals

- `x`, `y` and `z` must have the same length and at least one value. Otherwise the goal is rejected.
- Keep the points within ±30 mm in x and y, and between −108 and −122 mm in z. Goal 5 ends above that range on purpose and still works.
- The whole path is checked before the robot moves. If any part of it is unreachable, the goal is aborted, even when every point is reachable on its own.
- One point is enough: the robot then moves there in a straight line.
