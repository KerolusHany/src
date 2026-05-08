from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch.substitutions import Command, FindExecutable
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():

    pkg_share   = get_package_share_directory('auto_description')
    model_path  = os.path.join(pkg_share, 'urdf',   'auto.urdf.xacro')
    world_path  = os.path.join(pkg_share, 'worlds', 'task1_world.sdf')
    rviz_config = os.path.join(pkg_share, 'rviz',   'auto_robot.rviz')

    robot_description = ParameterValue(
        Command([FindExecutable(name='xacro'), ' ', model_path]),
        value_type=str
    )

    # ── 1. Robot State Publisher ──────────────────────────────────────
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': True
        }],
        output='screen'
    )

    # ── 2. Joint State Publisher ──────────────────────────────────────
    joint_state_publisher = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        parameters=[{'use_sim_time': True}],
        output='screen'
    )

    # ── 3. Gazebo ─────────────────────────────────────────────────────
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('ros_gz_sim'),
                'launch', 'gz_sim.launch.py'
            )
        ),
        launch_arguments={
            'gz_args': f'-r {world_path}',
            'on_exit_shutdown': 'True'
        }.items(),
    )

    # ── 4. Bridge ─────────────────────────────────────────────────────
    # NOTE: tf_static removed from bridge — robot_state_publisher
    #       publishes it directly with correct transient_local QoS.
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',

            # IMU  (gz LaserScan → ROS LaserScan for range sensors)
            '/imu/data@sensor_msgs/msg/Imu[gz.msgs.IMU',

            # Ultrasonics  (gz LaserScan → ROS LaserScan)
            '/ultrasonic/front_center/range@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            '/ultrasonic/front_left/range@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            '/ultrasonic/front_right/range@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',

            # Camera
            '/front_camera/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
            '/front_camera/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
        ],
        output='screen'
    )

    # ── 5. Spawn robot ────────────────────────────────────────────────
    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-topic', 'robot_description',
            '-name',  'auto_robot',
            '-x', '0.0',
            '-y', '0.0',
            '-z', '0.05',
        ],
        output='screen'
    )

    # ── 6. RViz  (delay 4 s for Gazebo to settle) ─────────────────────
    rviz = TimerAction(
        period=4.0,
        actions=[Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_config],
            parameters=[{'use_sim_time': True}],
            output='screen'
        )]
    )

    return LaunchDescription([
        gazebo,
        robot_state_publisher,
        joint_state_publisher,
        bridge,
        spawn_robot,
        rviz,
    ])