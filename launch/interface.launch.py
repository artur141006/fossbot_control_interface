from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    cmd_vel_topic = LaunchConfiguration('cmd_vel_topic')
    linear_speed = LaunchConfiguration('linear_speed')
    deadzone_px = LaunchConfiguration('deadzone_px')
    window_width = LaunchConfiguration('window_width')
    window_height = LaunchConfiguration('window_height')
    publish_rate_hz = LaunchConfiguration('publish_rate_hz')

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

    return LaunchDescription([
        DeclareLaunchArgument(
            'cmd_vel_topic',
            default_value='/cmd_vel',
            description='Topic for publishing Twist velocity commands.',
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
        click_control_node,
    ])
