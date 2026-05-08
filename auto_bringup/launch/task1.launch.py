from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch.substitutions import Command, FindExecutable
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():

    pkg_desc    = get_package_share_directory('auto_description')
    model_path  = os.path.join(pkg_desc, 'urdf',   'auto.urdf.xacro')
    world_path  = os.path.join(pkg_desc, 'worlds', 'task1_world.sdf')
    rviz_config = os.path.join(pkg_desc, 'rviz',   'auto_robot.rviz')

    robot_description = ParameterValue(
        Command([FindExecutable(name='xacro'), ' ', model_path]),
        value_type=str
    )

    # ── 1. Robot State Publisher ─────────────────────────────────────
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': True
        }],
        output='screen'
    )

    # ── 2. Joint State Publisher ─────────────────────────────────────
    joint_state_publisher = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        parameters=[{'use_sim_time': True}],
        output='screen'
    )

    # ── 3. Gazebo ────────────────────────────────────────────────────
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

    # ── 4. ROS ↔ Gazebo Bridge ───────────────────────────────────────
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
            '/imu/data@sensor_msgs/msg/Imu[gz.msgs.IMU',
            '/ultrasonic/front_center/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            '/ultrasonic/front_left/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            '/ultrasonic/front_right/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            '/front_camera/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
            '/front_camera/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
        ],
        output='screen'
    )

    # ── 5. Spawn robot at start of single lane ───────────────────────
    # x=0, y=0  (centre of the 40 cm lane)
    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-topic', 'robot_description',
            '-name',  'auto_robot',
            '-x', '0.0',
            '-y', '0.0',
            '-z', '0.05',
            '-R', '0.0',
            '-P', '0.0',
            '-Y', '0.0',
        ],
        output='screen'
    )

    # ── 6. LaserScan → Range converter ──────────────────────────────
    scan_to_range = Node(
        package='auto_control',
        executable='scan_to_range',
        name='scan_to_range',
        output='screen'
    )

    # ── 7. Vision node (lane detection) ─────────────────────────────
    # Delay 3 s so camera bridge is ready before the first frame arrives
    task1_vision = TimerAction(
        period=3.0,
        actions=[Node(
            package='auto_control',
            executable='task1_vision',
            name='task1_vision_node',
            parameters=[{
                'roi_top_ratio':    0.55,
                'canny_low':        50,
                'canny_high':       150,
                'hough_threshold':  30,
                'min_line_length':  20,
                'max_line_gap':     50,
                'min_slope':        0.3,
            }],
            output='screen'
        )]
    )

    # ── 8. Control node (PID lane following) ────────────────────────
    # Delay 4 s so vision is publishing /lane_error before control starts
    task1_control = TimerAction(
        period=4.0,
        actions=[Node(
            package='auto_control',
            executable='task1_control',
            name='task1_control_node',
            parameters=[{
                'kp':           0.003,
                'ki':           0.0001,
                'kd':           0.001,
                'windup':       50.0,
                'linear_speed': 0.35,
                'finish_x':     10.0,    # Finish line at x=10 m (adjust as needed)
                'max_angular':  1.5,
            }],
            output='screen'
        )]
    )

    # ── 9. RViz (delay 4 s for Gazebo to settle) ────────────────────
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
        scan_to_range,
        task1_vision,
        task1_control,
        rviz,
    ])