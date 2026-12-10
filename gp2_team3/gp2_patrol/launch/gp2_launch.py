from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, LogInfo, DeclareLaunchArgument
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource

def  generate_launch_description():
    ld = LaunchDescription()
    demo_share = FindPackageShare("gp2_bringup")
    gp2_patrol = FindPackageShare("gp2_patrol")

    ## we want to point to this file to the gp2_sim.launch.py
    robot = PathJoinSubstitution(
        [demo_share, "launch", "gp2_sim.launch.py"]
    )

    gp2 = PathJoinSubstitution(
        [gp2_patrol, "config", "params_gazebo.yaml"]
    )

    with_operator = DeclareLaunchArgument(
        "with_operator",
        default_value="true",
        description="Start the operator node"
    )

    with_sim = DeclareLaunchArgument(
        "with_sim",
        default_value="true",
        description="Start Gazebo and the ROSbot"
    )

    with_world = DeclareLaunchArgument(
        "world",
        default_value="patrol",
        description="Start with a world model"
    )    

    operator = Node(
        package="gp2_patrol",
        executable="operator_exe",
        condition=IfCondition(LaunchConfiguration("with_operator")),
        parameters=[gp2],
    ) 

    controller = Node(
        package="gp2_patrol",
        executable="controller_exe",    
        parameters=[gp2]
    ) 

    patrol_status = Node(
        package="gp2_patrol",
        executable="patrol_status_exe",    
        parameters=[gp2]
    ) 

    checkpoint_frames = Node(
        package="gp2_patrol",
        executable="checkpoint_frames_exe",
        parameters=[gp2]
    ) 

    mission = Node(
        package="gp2_patrol",
        executable="mission_exe",    
        parameters=[gp2]
    ) 

    robot_runner = IncludeLaunchDescription(robot,condition=IfCondition(LaunchConfiguration("with_sim")), launch_arguments={ "world" : LaunchConfiguration("world") }.items())

    log = LogInfo(msg=[ ", with_operator = ", LaunchConfiguration("with_operator"), ", world = ", LaunchConfiguration("world")])

    ld.add_action(with_operator)
    ld.add_action(with_sim)
    ld.add_action(with_world)
    ld.add_action(controller)
    ld.add_action(patrol_status)
    ld.add_action(checkpoint_frames)
    ld.add_action(mission)    
    ld.add_action(robot_runner)
    ld.add_action(log)
    ld.add_action(operator)
    
    return ld