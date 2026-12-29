from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    cmd_vel_topic = LaunchConfiguration('cmd_vel_topic')
    odom_topic = LaunchConfiguration('odom_topic')
    scan_topic = LaunchConfiguration('scan_topic')
    linear_speed = LaunchConfiguration('linear_speed')
    deadzone_px = LaunchConfiguration('deadzone_px')
    window_width = LaunchConfiguration('window_width')
    window_height = LaunchConfiguration('window_height')
    publish_rate_hz = LaunchConfiguration('publish_rate_hz')
    enable_dashboard = LaunchConfiguration('enable_dashboard')
    history_sec = LaunchConfiguration('history_sec')
    dashboard_fps = LaunchConfiguration('dashboard_fps')
    obstacle_warn_m = LaunchConfiguration('obstacle_warn_m')

    click_control_node = Node(
        package='fossbot_control_interface',
        executable='click_control_node',
        name='click_control_node',
        output='screen',
        parameters=[{
            'cmd_vel_topic': ParameterValue(cmd_vel_topic, value_type=str),
            'linear_speed': ParameterValue(linear_speed, value_type=float),
            'deadzone_px': ParameterValue(deadzone_px, value_type=int),
            'window_width': ParameterValue(window_width, value_type=int),
            'window_height': ParameterValue(window_height, value_type=int),
            'publish_rate_hz': ParameterValue(publish_rate_hz, value_type=float),
        }],
    )

    dashboard_node = Node(
        package='fossbot_control_interface',
        executable='dashboard_node',
        name='dashboard_node',
        output='screen',
        condition=IfCondition(enable_dashboard),
        parameters=[{
            'cmd_vel_topic': ParameterValue(cmd_vel_topic, value_type=str),
            'odom_topic': ParameterValue(odom_topic, value_type=str),
            'scan_topic': ParameterValue(scan_topic, value_type=str),
            'history_sec': ParameterValue(history_sec, value_type=float),
            'dashboard_fps': ParameterValue(dashboard_fps, value_type=float),
            'obstacle_warn_m': ParameterValue(obstacle_warn_m, value_type=float),
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'cmd_vel_topic',
            default_value='/cmd_vel',
            description='Topic for publishing/monitoring Twist velocity commands.',
        ),
        DeclareLaunchArgument(
            'odom_topic',
            default_value='/odom',
            description='Odometry topic for the 2D trajectory plot.',
        ),
        DeclareLaunchArgument(
            'scan_topic',
            default_value='/scan',
            description='LaserScan topic for the minimum obstacle distance plot.',
        ),
        DeclareLaunchArgument(
            'linear_speed',
            default_value='0.2',
            description='Linear velocity in m/s for forward/backward movement.',
        ),
        DeclareLaunchArgument(
            'deadzone_px',
            default_value='45',
            description='Half-height of the central STOP zone in pixels.',
        ),
        DeclareLaunchArgument(
            'window_width',
            default_value='640',
            description='Click control window width in pixels.',
        ),
        DeclareLaunchArgument(
            'window_height',
            default_value='480',
            description='Click control window height in pixels.',
        ),
        DeclareLaunchArgument(
            'publish_rate_hz',
            default_value='10.0',
            description='Frequency in Hz for publishing velocity commands.',
        ),
        DeclareLaunchArgument(
            'enable_dashboard',
            default_value='true',
            description='Whether to launch the real-time telemetry dashboard node.',
        ),
        DeclareLaunchArgument(
            'history_sec',
            default_value='15.0',
            description='Time window in seconds for dashboard line plots.',
        ),
        DeclareLaunchArgument(
            'dashboard_fps',
            default_value='15.0',
            description='Refresh rate in Hz for the telemetry dashboard.',
        ),
        DeclareLaunchArgument(
            'obstacle_warn_m',
            default_value='0.5',
            description='Obstacle warning distance threshold in meters.',
        ),
        click_control_node,
        dashboard_node,
    ])
