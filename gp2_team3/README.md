# GP2: Patrol and Inspect in Gazebo

## AI Usage

### Member A Usage
I did not use any AI tools in the preperation of this project.

### Member B usage

I used ChatGPT to fix and make the proportional controller more effective with stopping thresholds and the cosine based scaling factor to reduce linear velocity while the heading error is large. I also used to understand the forward cone lidar concepts and how to handle and average the valid range measurments. While troubleshooting the lidar obstacle detection ogic, I used ChatGPT to figure out the lidar's orientation and inrepreting the sensor measurements. Additionally, I used ChatGPT to fix the controller node constructor with initializing the subscribers, publishers, timers, and retriveing the declared parameters. Finally, I did also use it to differentiate between the stand-in and ROSbot with the use_stamped_cmd_vel logic.


### Member C usage
The tools I used to get the code working were claude code integrated into VS code, and the assignment was for the GP2

The AI explain concept such as large arguments and no parameters. Yeah I'm select sections. What a TF2 buffer and listener is frames and then how a Launch configuration works.

I also went over interpreted errors, compiler, linker, launch Yamel parcel errors
Also reviewed my code pointing out bugs mostly as hints
Gave me a large chunk of skeletons this to help me structure my code properly
Give me line fixes for camera just as for TF buffer transforms how to push back data
The AI system gave me edits such as adapt code for front_ range_average
Help me run test and fix issues that came about and also I couldn't run gazebo so it helped me mimic gazebo

## Build

From your workspace root (the folder that holds `src/`):

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to gp2_patrol
source install/setup.bash
```

## Run
The demo can be run with
```bash
bash src/gp2_team3/run_demo.sh
```

The system can be run with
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

The controller_node is repsonsible for navigating the robot to checkpoints using proportoinal control. It receives checkpoint goals, uses odometry to get the robot's position and orientation, and then publishes velocity commands to drive toward the desired checkpoint. The node also handles obstacle detection using the lidar sensor while also handling cancellation, timeouts, and feedback.

The controller subscirbes to /checkpoint_goal and gets the corresponding checkpoint position and heading from the parameters yaml. The robot's pose comes from odometry/filtered. The control timer operates at 20 Hz. It calculates the distance and heading errors relative to the checkpoint and then uses those errors to calculate the linear and angular velocity commands. The linear and angular velocity commands are proportional to the remaining distance and heading error. Both velocities are also clamped by their maximum values of 0.5 m/s and 1 rad/s respectively. The linear velocity is also reduced while the heading error increases, preventing the robot from moving forward when it is not even close to facing the right direction.

Once the robot reaches within the distance tolerance of the checkpoint of 4 cm, it stops moving and rotates to match the heading of the checkpoint within the tolerance of 0.025 radians. Once it aligns to the checkpoint heading, the controller publishes OUTCOME_REACHED through /checkpoint_result.

Navigation feedback also gets published at 2 Hz through /checkpoint_feedback. That message includes the remaning distance and heading error. Additionally, the controller also rehects invalid checkpoint IDs and cancels an existing goal when a new one is received.

Obstacle detection is ipmolements using measurements from /scan. It calculates the average of the all the valid lidar measurements within the forward detction cone with a half-angle of 10 degrees, meaning a width of 20 degrees. If the avergae forward distance falls below the stop_range_m of 0.35 m, the controller tells the robot to stop and OUTCOME_CANCELLED is published. 

A goal timeout is implemented using the ROS 2 node clock, the timber begins once an active goal has odometry. If the elapsed time exceeds the goal_timeout_s, the robot stops and publishes OUTCOME_TIMED_OUT.

The controller was adapted to support both the stand-in robot and the ROSbot. The stand-in robot needs Twist velocity commands and the ROSbot needs TwistStamped velocity commands. The use_stamped_cmd_vel parameter determines which message type is used.

The controller uses the straight_ahead_index parameter to identify which lidar measurement corresponds to the robot's forward direction. When the first scan is received, the controller calculates the corresponding forward angle using the scan's minimum angle and angular increment, this angle is then used to select measurements within the forward detection cone.

The controller can be tested independently by manually publishing checkpoint goals while Gazebo is running.

Launch controller with gazebo parameters:
```
ros2 run gp2_patrol controller_exe --ros-args \
  --params-file gp2_patrol/config/params_gazebo.yaml \
  -p use_sim_time:=true \
  -p use_stamped_cmd_vel:=true

```

Publish a goal:
```
ros2 topic pub --once /checkpoint_goal \
  gp2_interfaces/msg/CheckpointGoal \
  "{checkpoint_id: 1}"

```

Monitor navigation feedback and checkpoint results:
```
ros2 topic echo /checkpoint_feedback

ros2 topic echo /checkpoint_result

```

Cancel an active goal:
```
ros2 topic pub --once /cancel_goal std_msgs/msg/Empty "{}"

```


## Member C: Mission Node and Launch File (Vinay Agarwal)
My section covers Mission node, camera objects, and launch files

### For the Mission Node, the code does the following

It's subscribes to scan patrol status check out results and logical camera.
	Scan constructor takes a copy of the last scanned item
	The image constructor also takes the last image and stores it within the
	Patrol status checks first if the message is pause, if the message is paused, then we just return and we don't do anything with it, but if the message isn't paused, then we pause ourselves so that we do not we do not keep publishing goals. And we also logged that we paused and canceled that goal once it happens.

If the message from the published node is not paused then we just returned because we're waiting for it to be. We also indicate that the to the class that the message is paused, so we keep track in the mission note. If the message is not pause and we have said it to pause then we just return nothing the same thing we did when both the message was paused, and we paused if we haven't set it to paused then we check the current checkpoint ID is equal to zero we never have started it yet and if that's the case, then we start then I can grab the first column ID. We used the helper function current goal to understand what the goal of the whole current checkpoint is asked, and we stored that and then we published it to our checkpoint goal publisher.

We then use the subscriber call back to subscribe to the checkpoint result. This allows us to keep track of the current checkpoint ID and be able to send the results of where and what the mission is. So looking at the topic names, we kept track of the most recent camera frame that was recorded, and we compared it to each of the models that were in the object these models were shown within the Ross topic that were recorded when running the command. If those objects were found, we do not Record anything to the report what we do report is everything else just like current timestamp an object that that keeps track of the detected model and the object position all of those gets pushed back to the objects report and that gets published out.

After that, we decide what is actually needed to be logged and reported, and that is depending on the checkpoint results and the outcome that was reached so if there was an outcome that was reached, we then look into the parameters depend depending on if first of all if it was a door and then second of all, if the door was within the tolerance ass if it wasn't a door, then we blocked check the blocked range and see if the range is less than the range asked. But before doing any of this, we needed to get the average of the cone head from its last scanned and I used a helper code from Andrew to calculate the average of the last scan once I get that range then I can figure out what is the best message that I need to publish back to the user. Lastly, I clean it up by checking out if there was anything to report back and if they if they're there should be something in the report that should be published and then I log all that information and I also keep track of the current checkpoints that I have just revised over.

### What did I do for the launch files?

For the launch files, I simply took the last project launch file as a template I sent. You broke it down into the main notes that I need to operate the code at one time once I did that then I was able to break down and figure out which conditions I needed for that code. Specifically, a lot of the nodes some of them needed to use conditions such as what is the we need to start the operator note or we wanna start the SIM or we wanted to have a custom world and that was based off of whether or not my VM needed to not run the gazebo because it will break the whole system so now actually I said it to false

## Gazebo Parameters
The following parameters were found to work in the Gazebo world:

kp_linear            : 0.8

kp_angular           : 1.5

max_linear_mps       : 0.5

max_angular_rps      : 1.0

distance_tolerance_m : 0.04

yaw_tolerance_rad    : 0.025

stop_range_m         : 0.35

door_tolerance_m     : 0.4

blocked_range_m      : 1.0