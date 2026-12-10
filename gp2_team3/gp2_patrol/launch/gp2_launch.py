from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, LogInfo, DeclareLaunchArgument
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration

def  generate_launch_description():
    ld = LaunchDescription()
    demo_share = FindPackageShare("gp2_bringup")

    ## we want to point to this file in the folder
    robot = PathJoinSubstitution(
        [demo_share, "launch", "gp2_launch.py"]
    )


    with_operator = DeclareLaunchArgument(
        "with_operator",
        default_value="true",
        description="Start the operator node"
    )

    operator = Node(
        package="gp2_patrol",
        executable="operator_exe",
        condition=IfCondition(LaunchConfiguration("with_operator"))
    ) 

    controller = Node(
        package="gp2_patrol",
        executable="controller_exe",    
    ) 

    ## configuration of patrol_status nod

    patrol_status = Node(
        package="gp2_patrol",
        executable="patrol_status_exe",    
    ) 

    ## checkpoint_frames status nod

    checkpoint_frames = Node(
        package="gp2_patrol",
        executable="checkpoint_frames_exe",    
    ) 


    robot_runner = IncludeLaunchDescription(robot)

    log = LogInfo(msg=[ ", with_operator = ", LaunchConfiguration("with_operator")])

    ld.add_action(with_operator)
    ld.add_action(controller)
    ld.add_action(robot_runner)
    ld.add_action(patrol_status)
    ld.add_action(checkpoint_frames)
    ld.add_action(log)
    ld.add_action(operator)
    
    return ld