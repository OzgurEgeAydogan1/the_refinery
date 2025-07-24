import os
from launch import LaunchDescription
from launch.actions import SetEnvironmentVariable
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    pkg_share = get_package_share_directory('pointfoot_gazebo')
    world_file = os.path.join(pkg_share, 'worlds', 'empty_world.sdf')
    robot_desc_file = os.path.join(pkg_share, 'urdf', 'robot.urdf')

    # Extend GZ_SIM_RESOURCE_PATH for models and worlds
    set_gz_path = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=f"{pkg_share}:{os.environ.get('GZ_SIM_RESOURCE_PATH', '')}"
    )

    # Gazebo Ionic server with world
    gz_sim = Node(
        package='ros_gz_sim',
        executable='gz_sim',
        output='screen',
        arguments=['-r', world_file]
    )

    # Robot state publisher
    robot_state_pub = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': open(robot_desc_file).read()}]
    )

    # Joint state publisher
    joint_state_pub = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        output='screen'
    )

    # Controller spawner for joint_state_controller
    controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_controller']
    )

    return LaunchDescription([
        set_gz_path,
        gz_sim,
        robot_state_pub,
        joint_state_pub,
        controller_spawner
    ])
