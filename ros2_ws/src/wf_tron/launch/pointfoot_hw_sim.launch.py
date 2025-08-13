from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import FindExecutable, TextSubstitution, PathJoinSubstitution, \
    Command, EnvironmentVariable
from launch_ros.actions import Node, SetParameter
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    # Declare args
    plot_arg = DeclareLaunchArgument("plot", default_value="false")

    # Common substitutions
    robot_type = EnvironmentVariable("ROBOT_TYPE", default_value="WF_TRON1A")
    rl_type = EnvironmentVariable("RL_TYPE", default_value="isaacgym")

    # Files and parameters
    # robot_description_content = Command([
    #     FindExecutable(name='xacro'),
    #     TextSubstitution(text=' '),
    #     PathJoinSubstitution([
    #         FindPackageShare('wf_tron'),
    #         'description',
    #         'xacro',
    #         'wf_tron.xacro',
    #     ]),
    # ])

    controllers_yaml = PathJoinSubstitution([
        FindPackageShare("wf_tron"),
        "config",
        "controllers.yaml"
    ])

    params_yaml = PathJoinSubstitution([
        FindPackageShare("wf_tron"),
        "config",
        "wf_tron1a_params.yaml"
    ])

    # robot_hw_yaml = PathJoinSubstitution([
    #     FindPackageShare("robot_hw"),
    #     "config",
    #     "robot_hw.yaml"
    # ])

    # joystick_yaml = PathJoinSubstitution([
    #     FindPackageShare("robot_hw"),
    #     "config",
    #     "joystick.yaml"
    # ])

    policy_file = PathJoinSubstitution([
        FindPackageShare("wf_tron"),
        "config",
        robot_type,
        "policy",
        rl_type,
        "policy.onnx"
    ])

    encoder_file = PathJoinSubstitution([
        FindPackageShare("wf_tron"),
        "config",
        robot_type,
        "policy",
        rl_type,
        "encoder.onnx"
    ])

    # Include empty_world.launch.py
    empty_world_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([FindPackageShare("wf_tron"), "launch", "wf_tron.launch.py"])
        ])
    )

    # # Nodes
    # pointfoot_hw_node = Node(
    #     package="robot_hw",
    #     executable="pointfoot_node",
    #     name="pointfoot_hw",
    #     output="screen",
    #     arguments=["127.0.0.1"],
    #     parameters=[robot_hw_yaml, joystick_yaml, {"clear_params": True}],
    #     respawn=False
    # )

    rqt_steering_node = Node(
        package="rqt_robot_steering",
        executable="rqt_robot_steering",
        name="rqt_robot_steering",
        respawn=False
    )

    # plot_include = IncludeLaunchDescription(
    #     PythonLaunchDescriptionSource([
    #         PathJoinSubstitution([FindPackageShare("robot_visualization"), "launch", "pointfoot_plot_sim.launch.py"])
    #     ]),
    #     condition=IfCondition(LaunchConfiguration("plot"))
    # )

    return LaunchDescription([
        plot_arg,
        # Set equivalent params
        SetParameter(name="robot_type", value=robot_type),
        SetParameter(name="use_gazebo", value=True),
        SetParameter(name="policyFile", value=policy_file),
        SetParameter(name="encoderFile", value=encoder_file),
        # SetParameter(name="robot_description", value=ParameterValue(robot_description_content, value_type=str)),
        empty_world_launch,
        # Load YAMLs (ROS 2 style params)
        SetParameter(name="controllers", value=controllers_yaml),
        SetParameter(name="params", value=params_yaml),
        # pointfoot_hw_node,
        rqt_steering_node,
        # plot_include
    ])
