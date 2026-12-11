# GP2: Patrol and Inspect in Gazebo

This folder is the starter for GP2. The assignment page (Read the Docs,
Assignments, GP2) says what to build. This file says what is already here
and where your team starts.

## Build

From your workspace root (the folder that holds `src/`):

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to gp2_patrol
source install/setup.bash
```

## Run
The system can be ran with
```
ros2 launch gp2_patrol gp2_launch.py
```
For the swapped world, run
```
ros2 launch gp2_patrol gp2_launch.py world:=patrol_doors_swapped
```

## Member A: Interfaces, Parameter YAML Files, Patrol Status Node, Operator Node, and Checkpoint Frames Node (Jacob Collier-Tenison)

## Member B: Controller Node (Andrew Schug)
Make sure to include gains

## Member C: Mission Node and Launch File (Vinay Agarwal)
Make sure to include door and room ranges
