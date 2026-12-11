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
The gp2_interfaces package provides the seven custom message types used by the patrol system. These interfaces can be include with
```
#include "gp2_interfaces/msg/[interface_name].hpp"
```
and declared with
```
gp2_interfaces::msg::[InteraceName]
```
CheckPointFeedback represents a robots progress towards a checkpoint. CheckpointGoal represents a command for the robot to head towards a given checkpoint. CheckpointResult represents the outcome of the robot in regards to a checkpoint. DetectedObject represents an object detected by a robot at a checkpoint. InspectionReport represents the result of the robot inspecting a checkpoint. PatrolCommand represents a pause or resume command sent by the operator. PatrolStatus represents whether the patrol is currently paused or not.

The nodes of gp2_patrol are run with one of two parameter files depending on the robot being used. If the stand in robot from gp1_patrol is being used, each node should be run with config/params_stand_in and, if the gazebo rosbot is being used, each node should be run with config/params_gazebo.yaml.

The Operator Node publishes pause and resume commands for the robot. The initial resume is sent after 30 seconds, allowing time for the Gazebo world to fully initialize. Then, ten seconds later, a pause command is sent, followed by a resume after another ten seconds.
The Operator Node can be run independently with
```
ros2 run gp2_patrol operator_exe
```

The Patrol Status Node continually publishes the current status of the patrol (paused or not). The patrol always starts paused until a resume command is received.
The Patrol Status Node can be run independently with
```
ros2 run gp2_patrol patrol_status_exe
```

The Checkpoint Frames Node publishes the static transform to each checkpoint.
The Checkpoint Frames Node can be run independently with
```
ros2 run gp2_patrol checkpoint_frames_exe
```

## Member B: Controller Node (Andrew Schug)
Make sure to include gains

## Member C: Mission Node and Launch File (Vinay Agarwal)
Make sure to include door and room ranges
