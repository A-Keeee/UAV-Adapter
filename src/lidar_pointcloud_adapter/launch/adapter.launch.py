from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    input_topic = LaunchConfiguration("input_topic")
    fixed_frame = LaunchConfiguration("fixed_frame")
    use_sim_time = ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool)
    rviz_config = PathJoinSubstitution(
        [FindPackageShare("lidar_pointcloud_adapter"), "config", "lidar.rviz"]
    )
    return LaunchDescription([
        DeclareLaunchArgument("input_topic", default_value="/driver/points"),
        DeclareLaunchArgument("fixed_frame", default_value="lidar_link"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("relay", default_value="true"),
        DeclareLaunchArgument("rviz", default_value="true"),
        Node(
            package="lidar_pointcloud_adapter",
            executable="pointcloud_adapter",
            parameters=[{
                "input_topic": ParameterValue(input_topic, value_type=str),
                "use_sim_time": use_sim_time,
            }],
            condition=IfCondition(LaunchConfiguration("relay")),
            output="screen",
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            arguments=["-d", rviz_config, "-f", fixed_frame],
            parameters=[{"use_sim_time": use_sim_time}],
            condition=IfCondition(LaunchConfiguration("rviz")),
            output="screen",
        ),
    ])
