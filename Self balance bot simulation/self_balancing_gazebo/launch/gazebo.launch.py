import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import ExecuteProcess
from launch.actions import IncludeLaunchDescription
from launch.actions import RegisterEventHandler
from launch.conditions import IfCondition
from launch.conditions import UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.substitutions import PathJoinSubstitution

from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    description_pkg = 'self_balancing_description'
    control_pkg = 'self_balancing_control'
    gazebo_pkg = 'self_balancing_gazebo'

    description_pkg_share = get_package_share_directory(description_pkg)
    control_pkg_share = get_package_share_directory(control_pkg)
    gazebo_pkg_share = get_package_share_directory(gazebo_pkg)

    # ----- Resource paths for Gazebo / SDFormat -----
    path_above_share = os.path.dirname(description_pkg_share)
    gz_resource = os.environ.get('GZ_SIM_RESOURCE_PATH', '')
    os.environ['GZ_SIM_RESOURCE_PATH'] = gz_resource + ':' + path_above_share
    sdf_path = os.environ.get('SDF_PATH', '')
    os.environ['SDF_PATH'] = sdf_path + ':' + path_above_share

    # ----- Launch arguments -----
    use_sim_time = LaunchConfiguration('use_sim_time')
    use_rviz = LaunchConfiguration('use_rviz')
    enable_pid = LaunchConfiguration('enable_pid')

    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time', default_value='true',
        description='Use simulation (Gazebo) clock')
    declare_use_rviz = DeclareLaunchArgument(
        'use_rviz', default_value='true',
        description='Launch RViz alongside Gazebo')
    declare_enable_pid = DeclareLaunchArgument(
        'enable_pid', default_value='true',
        description='Start the PID balance controller node')

    # ----- Gazebo Sim -----
    world_path = os.path.join(gazebo_pkg_share, 'worlds', 'self_balancing_world.sdf')
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py'),
        ),
        launch_arguments={
            'gz_args': ['-r ', world_path, ' --verbose'],
            'on_exit_shutdown': 'true',
        }.items(),
    )

    # ----- Spawn robot from /robot_description topic -----
    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-name', 'self_balancing_bot',
            '-topic', '/robot_description',
            '-x', '0.0',
            '-y', '0.0',
            '-z', '0.1217',
        ],
        output='screen',
    )

    # ----- Robot State Publisher (via description.launch.py) -----
    robot_state_publisher = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare(description_pkg),
                'launch',
                'description.launch.py',
            ]),
        ]),
        condition=UnlessCondition(use_rviz),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'use_ros2_control': 'true',
        }.items(),
    )

    # ----- RViz (includes RSP internally) -----
    rviz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare(description_pkg),
                'launch',
                'display.launch.py',
            ]),
        ]),
        condition=IfCondition(use_rviz),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'gui': 'false',
            'use_ros2_control': 'true',
        }.items(),
    )

    # ----- ros2_control: spawn controllers after the robot is spawned -----
    controllers_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster', 'diff_drive_controller'],
        output='screen',
    )

    delayed_controllers_spawner = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=spawn,
            on_exit=[controllers_spawner],
        )
    )

    # ----- Gazebo ↔ ROS Bridge -----
    # Note: Do NOT set use_sim_time on the bridge itself, as it publishes /clock
    gz_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/imu@sensor_msgs/msg/Imu[gz.msgs.IMU',
        ],
        output='screen',
    )

    # ----- PID Balance Controller & Upright Reset -----
    # Triggered once controllers are active so the robot does not fall before control begins
    reset_upright = ExecuteProcess(
        cmd=[
            'gz', 'service',
            '-s', '/world/self_balancing_world/set_pose',
            '--reqtype', 'gz.msgs.Pose',
            '--reptype', 'gz.msgs.Boolean',
            '--timeout', '2000',
            '--req',
            'name: "self_balancing_bot", position: { x: 0.0, y: 0.0, z: 0.1217 }, orientation: { x: 0.0, y: 0.0, z: 0.0, w: 1.0 }'
        ],
        output='screen',
    )

    pid_config = os.path.join(control_pkg_share, 'config', 'pid_controller.yaml')
    pid_controller_node = Node(
        package=control_pkg,
        executable='pid_controller',
        output='screen',
        parameters=[pid_config, {'use_sim_time': use_sim_time}],
        condition=IfCondition(enable_pid),
    )

    delayed_pid_controller = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=controllers_spawner,
            on_exit=[
                reset_upright,
                pid_controller_node,
            ],
        )
    )

    return LaunchDescription([
        declare_use_sim_time,
        declare_use_rviz,
        declare_enable_pid,
        robot_state_publisher,
        rviz,
        gazebo,
        spawn,
        gz_bridge,
        delayed_controllers_spawner,
        delayed_pid_controller,
    ])
