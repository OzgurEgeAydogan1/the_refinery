# Launch architecture:
# Using gz_ros2_control's framework for integrating ros2_control and Gazebo: https://control.ros.org/jazzy/doc/gz_ros2_control/doc/index.html
# More details on the architecture can be found here: https://control.ros.org/jazzy/doc/resources/resources.html#images

import os

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
    TextSubstitution,
    EnvironmentVariable
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def get_file_paths(context):
    """Resolve and validate model file paths based on environment variables."""
    robot_type = EnvironmentVariable('ROBOT_TYPE', default_value='WF_TRON1A').perform(context)
    rl_type = EnvironmentVariable('RL_TYPE', default_value='isaacgym').perform(context)
    pkg_share = FindPackageShare('rr_tron_sim').find('rr_tron_sim')
    
    def get_model_path(base_path, model_type):
        # Try RL-specific path first
        rl_path = os.path.join(pkg_share, 'config', robot_type, 'policy', rl_type, f'{model_type}.onnx')
        if os.path.exists(rl_path):
            return rl_path
        # Fall back to default path
        return os.path.join(pkg_share, 'config', robot_type, 'policy', f'{model_type}.onnx')
    
    # Get and validate model paths
    policy_file = get_model_path(pkg_share, 'policy')
    encoder_file = get_model_path(pkg_share, 'encoder')
    
    for path, name in [(policy_file, 'Policy'), (encoder_file, 'Encoder')]:
        if not os.path.exists(path):
            raise FileNotFoundError(f"{name} file not found at: {path}")
    
    return policy_file, encoder_file

def generate_launch_description():
    # Launch Arguments
    use_sim_time = LaunchConfiguration('use_sim_time', default=True)
    plot = LaunchConfiguration('plot', default='false')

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
    
    # Get file paths using OpaqueFunction to handle context
    file_paths = OpaqueFunction(function=lambda context: [
        get_file_paths(context)
    ])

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
    imu_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['imu_broadcaster', '--param-file', robot_controllers],
    )
    def create_controller_node(context, *args, **kwargs):
        """Create controller node with dynamic model paths."""
        import yaml
        import tempfile
        
        # Get model paths
        policy_file, encoder_file = get_file_paths(context)
        
        # Load and update config
        config_path = os.path.join(
            FindPackageShare('rr_tron_sim').find('rr_tron_sim'),
            'config',
            'pointfoot_gazebo.yaml'
        )
        
        with open(config_path, 'r') as f:
            config = yaml.safe_load(f)
        
        # Update model paths in config
        if 'wheelfoot_controller' in config and 'ros__parameters' in config['wheelfoot_controller']:
            config['wheelfoot_controller']['ros__parameters'].update({
                'policyFile': policy_file,
                'encoderFile': encoder_file
            })
        
        # Create temporary config file
        with tempfile.NamedTemporaryFile(mode='w', suffix='.yaml', delete=False) as f:
            yaml.dump(config, f)
            temp_config_path = f.name
        
        return [Node(
            package='controller_manager',
            executable='spawner',
            arguments=['wheelfoot_controller', '--param-file', temp_config_path],
        )]
    
    tron_controller_spawner = OpaqueFunction(function=create_controller_node)

    # Bridge
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
        output='screen'
    )

    # World file path
    world_file = os.path.join(
        FindPackageShare('rr_tron_sim').find('rr_tron_sim'),
        'worlds',
        'empty_world.world'
    )

    ld = LaunchDescription([
        # Environment Variables with defaults
        SetEnvironmentVariable(
            name='ROBOT_TYPE',
            value=os.environ.get('ROBOT_TYPE', 'WF_TRON1A')
        ),
        SetEnvironmentVariable(
            name='RL_TYPE',
            value=os.environ.get('RL_TYPE', 'isaacgym')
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
        imu_broadcaster_spawner,
        # Launch Arguments
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='If true, use simulated clock'),
        DeclareLaunchArgument(
            'description_format',
            default_value='urdf',
            description='Robot description format to use, urdf or sdf'),
    ])
    ld.add_action(OpaqueFunction(function=robot_state_publisher))
    return ld
