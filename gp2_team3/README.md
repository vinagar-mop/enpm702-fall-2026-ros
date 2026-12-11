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


## AI Usage

### Member C usage
The tools I used to get the code working were claude code integrated into VS code, and the assignment was for the GP2

The AI explain concept such as large arguments and no parameters. Yeah I'm select sections. What a TF2 buffer and listener is frames and then how a Launch configuration works.

I also went over interpreted errors, compiler, linker, launch Yamel parcel errors
Also reviewed my code pointing out bugs mostly as hints
Gave me a large chunk of skeletons this to help me structure my code properly
Give me line fixes for camera just as for TF buffer transforms how to push back data
The AI system gave me edits such as adapt code for front_ range_average
Help me run test and fix issues that came about and also I couldn't run gazebo so it helped me mimic gazebo


