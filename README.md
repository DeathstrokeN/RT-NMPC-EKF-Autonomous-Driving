# Safety-Aware NMPC Autonomous Driving - MATLAB + ROS2 C++

This repository contains a clean autonomous-driving control demo suitable for a GitHub portfolio or research prototype.

The project includes:

- MATLAB simulation of a nonlinear dynamic bicycle model.
- Safety-aware NMPC-style control for path following and obstacle avoidance.
- Explicit adaptive braking using time-to-collision.
- Noisy GPS / yaw / wheel-speed measurements.
- EKF state estimation.
- Static and moving obstacles.
- Regression test verifying obstacle clearance.
- LaTeX report and generated PDF.
- ROS2 C++ package skeleton for deployment.

## Quick Start: MATLAB

From the repository root:

```matlab
main
```

Run the safety regression test:

```matlab
run('tests/verify_no_collision.m')
```

Expected output:

```text
PASS: no collision and clearance margin respected.
```

Generated artifacts:

```text
results/figures/
results/videos/urban_nmpc_ros2_matlab_demo.gif
```

## Simulation Features

The demo shows an ego vehicle that:

- follows a curved urban road,
- avoids parked cars, road works and a moving slow vehicle,
- changes lane when lateral clearance is available,
- brakes before obstacles when needed,
- uses an EKF estimate instead of the true state,
- respects steering, acceleration and road constraints.

## Report

The technical report is in:

```text
docs/report.tex
docs/report.pdf
```

It contains sections on:

- dynamic bicycle model,
- Frenet-like road coordinates,
- EKF state estimation,
- obstacle prediction,
- safety-aware NMPC formulation,
- terminal cost and terminal set,
- braking supervisor,
- simulation results,
- ROS2 deployment.

## ROS2 C++ Package

The ROS2 package is located in:

```text
ros2_ws/src/nmpc_autonomous_controller
```

Build:

```bash
cd ros2_ws
colcon build --symlink-install
source install/setup.bash
```

Run:

```bash
ros2 run nmpc_autonomous_controller ekf_node
ros2 run nmpc_autonomous_controller nmpc_controller_node
```

Topics:

```text
/measurements/odom_noisy   nav_msgs/Odometry
/state/ekf                 nav_msgs/Odometry
/reference/path            nav_msgs/Path
/control/steering_accel    geometry_msgs/TwistStamped
```

The command message uses:

- `twist.angular.z` as steering angle in radians,
- `twist.linear.x` as acceleration in m/s².

## Repository Structure

```text
NMPC_Autonomous_Driving_ROS2_MATLAB/
├── main.m
├── README.md
├── docs/
│   ├── report.tex
│   ├── report.pdf
│   └── figures/
├── src/
│   ├── models/
│   ├── estimation/
│   ├── control/
│   ├── planning/
│   ├── visualization/
│   └── utils/
├── scenarios/
├── tests/
├── results/
│   ├── figures/
│   └── videos/
└── ros2_ws/
    └── src/nmpc_autonomous_controller/
```

## Notes

The MATLAB controller is dependency-free and designed to run without CasADi. The report formulates the full NMPC problem. The provided controller implements a real-time safe approximation with the same structure: Frenet tracking, input constraints, obstacle-aware speed adaptation and braking. A CasADi/acados nonlinear program can replace `src/control/safety_aware_nmpc_controller.m` while preserving the rest of the architecture.

## License

MIT.
