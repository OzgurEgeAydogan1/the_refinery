# Launch architecture:
# Using gz_ros2_control's framework for integrating ros2_control and Gazebo: https://control.ros.org/jazzy/doc/gz_ros2_control/doc/index.html
# More details on the architecture can be found here: https://control.ros.org/jazzy/doc/resources/resources.html#images

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, \
    RegisterEventHandler, SetEnvironmentVariable
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, \
    PathJoinSubstitution, TextSubstitution

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # Launch Arguments
    use_sim_time = LaunchConfiguration('use_sim_time', default=True)

    def robot_state_publisher(context):
        # Get URDF or SDF via xacro
        robot_description_content = Command([
            FindExecutable(name='xacro'),
            TextSubstitution(text=' '),
            PathJoinSubstitution([
                FindPackageShare('rr_tron_sim'),
                'description',
                'xacro',
                'rr_tron_sim.xacro',
            ]),
        ])
        robot_description = {
            'robot_description': ParameterValue(robot_description_content, value_type=str)
        }
        node_robot_state_publisher = Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            output='screen',
            parameters=[robot_description]
        )
        return [node_robot_state_publisher]

    robot_controllers = PathJoinSubstitution(
        [
            FindPackageShare('rr_tron_sim'),
            'config',
            'pointfoot_gazebo.yaml',
        ]
    )

    control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[robot_controllers],
        output="both",
    )

    gz_spawn_entity = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        arguments=[
            '-topic', 'robot_description',
            '-name', 'rr_tron_sim',
            '-allow_renaming', 'true',
            '-z', '1.0',
        ],
    )

    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster'],
    )
    tron_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'wheelfoot_controller',
            '--param-file',
            robot_controllers,
        ],
    )

    # Bridge
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
        output='screen'
    )

    # Get world file path
    world_file = os.path.join(
        FindPackageShare('rr_tron_sim').find('rr_tron_sim'),
        'worlds',
        'empty_world.world'
    )

    ld = LaunchDescription([
        # Environment Variables
        SetEnvironmentVariable(
            name='ROBOT_TYPE',
            value='WF_TRON1A'
        ),
        SetEnvironmentVariable(
            name='RL_TYPE',
            value='isaacgym'
        ),
        # Launch gazebo environment
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                [PathJoinSubstitution([FindPackageShare('ros_gz_sim'),
                                       'launch',
                                       'gz_sim.launch.py'])]),
            launch_arguments=[('gz_args', [f'-r -v 1 {world_file}'])]),
        RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action=gz_spawn_entity,
                on_exit=[joint_state_broadcaster_spawner],
            )
        ),
        RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action=joint_state_broadcaster_spawner,
                on_exit=[tron_controller_spawner],
            )
        ),
        bridge,
        gz_spawn_entity,
        control_node,
        # Launch Arguments
        DeclareLaunchArgument(
            'use_sim_time',
            default_value=use_sim_time,
            description='If true, use simulated clock'),
        DeclareLaunchArgument(
            'description_format',
            default_value='urdf',
            description='Robot description format to use, urdf or sdf'),
    ])
    ld.add_action(OpaqueFunction(function=robot_state_publisher))
    return ld
