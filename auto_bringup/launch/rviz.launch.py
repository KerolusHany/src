from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue
import os


def generate_launch_description():
    pkg_share = FindPackageShare('auto_description').find('auto_description')

    default_model_path = os.path.join(pkg_share, 'urdf', 'auto.urdf.xacro')
    default_rviz_config_path = os.path.join(pkg_share, 'rviz', 'fanan.rviz')

    # ✅ Robot State Publisher
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{
            'robot_description': ParameterValue(
                Command([
                    FindExecutable(name='xacro'), ' ',   # ← space via FindExecutable
                    LaunchConfiguration('model')
                ]),
                value_type=str
            )
        }]
    )

    # ✅ Joint State Publisher (non-GUI)
    joint_state_publisher_node = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher',
        parameters=[{
            'robot_description': ParameterValue(
                Command([
                    FindExecutable(name='xacro'), ' ',   # ← space via FindExecutable
                    default_model_path
                ]),
                value_type=str
            )
        }],
        condition=UnlessCondition(LaunchConfiguration('gui'))
    )

    # ✅ Joint State Publisher GUI
    joint_state_publisher_gui_node = Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        name='joint_state_publisher_gui',
        condition=IfCondition(LaunchConfiguration('gui'))
    )

    # ✅ RViz
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', LaunchConfiguration('rvizconfig')],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            name='gui',
            default_value='True',
            description='Enable joint_state_publisher_gui'
        ),

        DeclareLaunchArgument(
            name='model',
            default_value=default_model_path,
            description='Path to URDF/XACRO file'
        ),

        DeclareLaunchArgument(
            name='rvizconfig',
            default_value=default_rviz_config_path,
            description='Path to RViz config file'
        ),

        joint_state_publisher_node,
        joint_state_publisher_gui_node,
        robot_state_publisher_node,
        rviz_node
    ])