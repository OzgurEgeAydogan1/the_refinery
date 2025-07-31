from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch.substitutions import Command, FindExecutable, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
import os
import sys

def generate_launch_description():
    robot_type = os.getenv("ROBOT_TYPE")

    # Check if the ROBOT_TYPE environment variable is set, otherwise exit with an error
    if not robot_type:
        print("Error: Please set the ROBOT_TYPE using 'export ROBOT_TYPE=<robot_type>'.")
        sys.exit(1)

    # Load the URDF file
    robot_description = Command(
        [
            PathJoinSubstitution([FindExecutable(name="xacro")]),
            " ",
            PathJoinSubstitution(
                [FindPackageShare("pointfoot_gazebo2"), "WF_TRON1A", "xacro", "robot.xacro"]
            ),
            " ",
            "use_gazebo:=true",
        ]
    )

    # Get world file path
    world_file = os.path.join(
        FindPackageShare('pointfoot_gazebo2').find('pointfoot_gazebo2'),
        'worlds',
        'empty_world.world'
    )

    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                PathJoinSubstitution([FindPackageShare("ros_gz_sim"), "launch", "gz_sim.launch.py"])
            ]),
            launch_arguments={
                'world': world_file, 
                'pause': 'false',
                'verbose': 'false'
            }.items(),
            
        ),

        Node(
            package='ros_gz_sim', 
            executable='create', 
            arguments=['-topic', 'robot_description', '-entity', 'pointfoot_entity', 
                      '-x', '0', '-y', '0', '-z', '0.82'],
            output='screen'
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_description}],
        ),
    ])

