# Auto Elfanan - Autonomous Robot Navigation System

An autonomous robot control system built with ROS 2 and Gazebo simulation. The robot performs vision-based lane detection and autonomous navigation using PID control. The system is designed to handle single-lane and dual-lane navigation scenarios.

## 📋 Project Overview

This project implements a complete autonomous navigation pipeline with:
- **Vision Processing**: Real-time lane detection using OpenCV (Canny edge detection, Hough line transform)
- **Control**: PID-based lateral control for precise lane keeping
- **Simulation**: Gazebo-based simulation environment with sensor fusion
- **Hardware Description**: URDF model of the robot with sensors and actuators

## 📁 Project Structure

```
auto_elfanan_ws/src/
├── auto_bringup/          # Launch files and simulation setup
│   ├── launch/
│   │   ├── task1.launch.py    # Single-lane task launch
│   │   ├── task2.launch.py    # Dual-lane task launch
│   │   ├── gazebo.launch.py   # Gazebo environment launcher
│   │   └── rviz.launch.py     # RViz visualization launcher
│   ├── CMakeLists.txt
│   └── package.xml
│
├── auto_control/          # Control and vision nodes
│   ├── auto_control/
│   │   ├── task1_control_node.py    # PID controller for Task 1 (single lane)
│   │   ├── task2_control_node.py    # Control logic for Task 2 (dual lane)
│   │   ├── task1_vision_node.py     # Vision processing for Task 1
│   │   ├── task2_vision_node.py     # Vision processing for Task 2
│   │   ├── scan_to_range.py         # LaserScan to Range converter
│   │   ├── control_node.py          # Base control node
│   │   └── launch.md                # Launch instructions
│   ├── setup.py
│   ├── setup.cfg
│   ├── package.xml
│   └── test/              # Unit tests
│
├── auto_description/      # Robot URDF and configuration
│   ├── urdf/
│   │   ├── auto_robot.xacro       # Robot kinematics definition
│   │   ├── auto_sensors.xacro     # Sensor configurations
│   │   ├── auto_gazebo.xacro      # Gazebo-specific properties
│   │   └── material.xacro         # Material definitions
│   ├── worlds/
│   │   ├── task1_world.sdf        # Single-lane environment
│   │   └── task2_world.sdf        # Dual-lane environment
│   ├── config/
│   │   ├── control.yaml           # Control parameters
│   │   ├── joint_names.yaml       # Joint configuration
│   │   ├── nav2_params.yaml       # Navigation parameters
│   │   └── slam_toolbox_params.yaml
│   ├── rviz/
│   │   ├── auto_robot.rviz        # RViz configuration
│   │   ├── fanan.rviz
│   │   └── slam.rviz
│   ├── CMakeLists.txt
│   └── package.xml
│
├── vision/                # Standalone vision processing
│   ├── test_vision.py           # Standalone vision pipeline test
│   ├── task1_vision_node.py     # Task 1 vision implementation
│   └── task2_vision_node.py     # Task 2 vision implementation
│
└── yolov8n.pt            # YOLOv8 nano model weights
```

## 🤖 Robot Specifications

### Physical Dimensions
- **Length**: 250 mm
- **Width**: 140 mm
- **Height**: 85 mm
- **Wheel Radius**: 32.5 mm
- **Wheel Separation**: 140 mm

### Sensors
- **Front Camera**: For lane detection
- **Ultra-sonic Sensors**: Front center, front left, front right for obstacle detection
- **IMU**: For heading stabilization
- **Odometry**: For position tracking

### Actuators
- **Differential Drive**: Two wheels with independent control
- **Velocity Limits**:
  - Linear: ±0.5 m/s
  - Angular: ±1.5 rad/s
- **Acceleration Limits**:
  - Linear: 0.8 m/s²
  - Angular: 1.2 rad/s²

## 🎯 Tasks

### Task 1: Single Lane Following
Navigate through a single 40 cm wide lane using vision-based lane detection.

**Features:**
- Single-lane detection using Hough line transform
- PID-based lateral control
- Obstacle avoidance with ultrasonic sensors
- Finish line detection based on odometry

**Demo Video:** 
[![Task 1 Demo](https://img.youtube.com/vi/upFlE3A_PfQ/0.jpg)](https://youtu.be/upFlE3A_PfQ)

**Video Link:** https://youtu.be/upFlE3A_PfQ

**Control Parameters (Task 1):**
```yaml
kp: 0.003                 # Proportional gain
ki: 0.0001                # Integral gain
kd: 0.001                 # Derivative gain
windup_limit: 50.0        # Anti-windup for integral
linear_speed: 0.15 m/s    # Cruise speed
obstacle_dist_thresh: 0.60 m
finish_x: 9.8 m
```

### Task 2: Dual Lane Navigation
Navigate through a two-lane road, detecting lane dividers and maintaining position.

**Features:**
- Dual-lane detection (center divider and outer edges)
- Lane identification and tracking
- Dynamic lane following
- Obstacle avoidance
- Completion detection

**Demo Video:** 
[![Task 2 Demo](https://img.youtube.com/vi/oXSnKWIq9Ww/0.jpg)](https://youtu.be/oXSnKWIq9Ww)

**Video Link:** https://youtu.be/oXSnKWIq9Ww

**Control Parameters (Task 2):**
```yaml
kp: 0.003
ki: 0.0001
kd: 0.001
windup_limit: 50.0
linear_speed: 0.15 m/s
lane_width: 0.40 m        # Single lane width
switch_angular_speed: 0.40 rad/s
finish_x: 9.8 m
```

## 🔧 Key Components

### Vision Pipeline

The vision system uses OpenCV-based image processing:

1. **Preprocessing**
   - Convert to grayscale
   - Apply Gaussian blur (5×5 kernel)

2. **Edge Detection**
   - Canny edge detection (thresholds: 50-150)
   - Region of Interest (ROI) masking (bottom 45% of image)

3. **Line Detection**
   - Hough line transform for continuous lane boundaries
   - Parameters:
     - Threshold: 20-30 pixels
     - Min line length: 20 pixels
     - Max line gap: 50-60 pixels

4. **Lane Extraction**
   - Separate left and right lane boundaries based on slope
   - Calculate center offset as error signal
   - Publish as `Float32` message on `/lane_error` topic

### Control System

**PID Controller** (20 Hz update rate):
- Proportional gain: Controls immediate response
- Integral gain: Reduces steady-state error
- Derivative gain: Stabilizes overshoot
- Anti-windup protection: Prevents integral saturation

**Control Topics:**
- **Input**: `/lane_error` (Float32) - Lateral pixel deviation
- **Output**: `/cmd_vel` (geometry_msgs/Twist) - Velocity commands
- **Feedback**: `/odom` (Odometry) - Position and orientation
- **Feedback**: `/imu/data` (IMU) - Heading for stabilization

### ROS 2 Node Structure

**Task 1 Nodes:**
- `task1_vision_node`: Subscribes to camera → publishes `/lane_error`
- `task1_control_node`: Subscribes to error/odom/imu → publishes `/cmd_vel`

**Task 2 Nodes:**
- `task2_vision_node`: Dual-lane detection
- `task2_control_node`: Dual-lane control logic

**Utility Nodes:**
- `scan_to_range`: Converts `/scan` (LaserScan) to range messages

## 📦 Dependencies

### System Dependencies
- **ROS 2**: Humble or later
- **Gazebo**: With ROS integration (ros_gz)
- **OpenCV**: For image processing
- **Python 3.10+**

### ROS 2 Packages
- `rclpy`: ROS 2 Python client library
- `robot_state_publisher`: Publishes robot model state
- `joint_state_publisher`: Publishes joint states
- `ros_gz_sim`: Gazebo simulator integration
- `ros_gz_bridge`: Bridge between ROS 2 and Gazebo
- `cv_bridge`: OpenCV-ROS image conversion
- `sensor_msgs`, `nav_msgs`, `geometry_msgs`: Standard ROS message types

## 🚀 Quick Start

### 1. Build the Workspace
```bash
cd ~/auto_elfanan_ws
colcon build --symlink-install
source install/setup.bash
```

### 2. Launch Task 1 (Single Lane)

**Terminal 1 - Simulation Environment:**
```bash
ros2 launch auto_bringup task1.launch.py
```

**Terminal 2 - Vision Node:**
```bash
ros2 run auto_control task1_vision
```

**Terminal 3 - Control Node:**
```bash
ros2 run auto_control task1_control
```

**Terminal 4 - Monitor Output (Optional):**
```bash
# View lane error
ros2 topic echo /lane_error

# View debug camera feed
ros2 run rqt_image_view rqt_image_view
# Select /lane_image to see detected lane lines
# Select /lane_edges to see Canny edge mask
```

### 3. Launch Task 2 (Dual Lane)

**Terminal 1 - Simulation Environment:**
```bash
ros2 launch auto_bringup task2.launch.py
```

**Terminal 2 - Vision Node:**
```bash
ros2 run auto_control task2_vision
```

**Terminal 3 - Control Node:**
```bash
ros2 run auto_control task2_control
```

## 🎚️ Parameter Tuning

### Live Vision Parameter Adjustment

All vision parameters can be tuned without restarting:

```bash
# ROI adjustment (0.0-1.0, where 1.0 = image height)
ros2 param set /task1_vision_node roi_top_ratio 0.55

# Canny edge detection thresholds
ros2 param set /task1_vision_node canny_low 50
ros2 param set /task1_vision_node canny_high 150

# Hough line transform threshold
ros2 param set /task1_vision_node hough_threshold 30

# Line detection parameters
ros2 param set /task1_vision_node min_line_length 20
ros2 param set /task1_vision_node max_line_gap 50

# Minimum slope to filter horizontal lines
ros2 param set /task1_vision_node min_slope 0.3
```

### Live Control Parameter Adjustment

```bash
# PID gains
ros2 param set /task1_control_node kp 0.005
ros2 param set /task1_control_node ki 0.0001
ros2 param set /task1_control_node kd 0.002

# Anti-windup limit
ros2 param set /task1_control_node windup 60.0

# Speed control
ros2 param set /task1_control_node linear_speed 0.2

# Obstacle detection threshold (meters)
ros2 param set /task1_control_node obstacle_dist_thresh 0.50

# Finish line position (meters along x-axis)
ros2 param set /task1_control_node finish_x 9.5
```

## 🧪 Testing

### Run Vision Pipeline Standalone

Test the vision processing without ROS:

```bash
cd ~/auto_elfanan_ws/src/vision
python3 test_vision.py
```

This will display processed frames with detected lanes in real-time.

### Unit Tests

```bash
cd ~/auto_elfanan_ws
colcon test --packages-select auto_control
```

## 📊 ROS 2 Topic Reference

### Published Topics

| Topic | Type | Source | Description |
|-------|------|--------|-------------|
| `/lane_error` | `std_msgs/Float32` | Vision Node | Lateral pixel deviation (0 = center) |
| `/lane_image` | `sensor_msgs/Image` | Vision Node | Debug image with detected lanes |
| `/lane_edges` | `sensor_msgs/Image` | Vision Node | Canny edge detection mask |
| `/cmd_vel` | `geometry_msgs/Twist` | Control Node | Velocity commands to robot |

### Subscribed Topics

| Topic | Type | Consumer | Description |
|-------|------|----------|-------------|
| `/front_camera/camera/image_raw` | `sensor_msgs/Image` | Vision Node | Camera feed from Gazebo |
| `/lane_error` | `std_msgs/Float32` | Control Node | Lane position error |
| `/imu/data` | `sensor_msgs/Imu` | Control Node | IMU heading data |
| `/odom` | `nav_msgs/Odometry` | Control Node | Odometry position data |
| `/ultrasonic/*/scan` | `sensor_msgs/LaserScan` | Various | Ultrasonic sensor data |

## 🔍 Troubleshooting

### Robot Not Moving
1. Check if control node is running: `ros2 node list`
2. Verify `/cmd_vel` is being published: `ros2 topic echo /cmd_vel`
3. Check gazebo bridge status in terminal output

### Poor Lane Detection
1. Check camera feed: `ros2 run rqt_image_view rqt_image_view`
2. Adjust `roi_top_ratio` - increase if missing near-robot lanes
3. Adjust Canny thresholds if edges not detected properly
4. Verify lighting conditions in Gazebo simulation

### Robot Oscillates in Lane
1. Reduce proportional gain `kp`
2. Increase derivative gain `kd` for damping
3. Check if camera is noisy - may need higher threshold

### Gazebo Not Starting
1. Ensure ROS 2 is properly sourced
2. Check if Gazebo is installed: `which gazebo`
3. Verify ros_gz_sim package: `ros2 pkg prefix ros_gz_sim`

## 🎓 Learning Resources

The code includes detailed comments and follows ROS 2 best practices:
- **launch.md**: Comprehensive launch instructions
- **control_node.py**: Example ROS 2 node structure
- **task1_vision_node.py**: Vision processing implementation
- **task1_control_node.py**: PID controller implementation

## 📝 Key Files Reference

| File | Purpose |
|------|---------|
| `auto_control/task1_control_node.py` | Single-lane PID controller |
| `auto_control/task2_control_node.py` | Dual-lane control logic |
| `vision/task1_vision_node.py` | Single-lane vision processing |
| `vision/task2_vision_node.py` | Dual-lane vision processing |
| `auto_control/scan_to_range.py` | Sensor data converter |
| `auto_description/urdf/auto_robot.xacro` | Robot model definition |
| `auto_description/worlds/task1_world.sdf` | Single-lane simulation environment |
| `auto_description/worlds/task2_world.sdf` | Dual-lane simulation environment |
| `auto_description/config/control.yaml` | Control system parameters |

## 🎬 Video Demonstrations

### Task 1 - Single Lane Navigation
<a href="https://youtu.be/upFlE3A_PfQ" target="_blank">
  <img src="https://img.youtube.com/vi/upFlE3A_PfQ/0.jpg" alt="Task 1 Demo" width="400" />
</a>

**URL:** https://youtu.be/upFlE3A_PfQ

Watch the robot navigate through a single 40 cm lane using vision-based lane detection and PID control.

---

### Task 2 - Dual Lane Navigation  
<a href="https://youtu.be/oXSnKWIq9Ww" target="_blank">
  <img src="https://img.youtube.com/vi/oXSnKWIq9Ww/0.jpg" alt="Task 2 Demo" width="400" />
</a>

**URL:** https://youtu.be/oXSnKWIq9Ww

Watch the robot navigate through a two-lane road, detecting lane dividers and maintaining position in its lane.

---

## 📄 License

See individual package.xml files for license information.

## 👤 Author

**kerolus** - Auto Elfanan Project

---

## 📞 Support

For issues or questions:
1. Check the troubleshooting section above
2. Review ROS 2 documentation: https://docs.ros.org/
3. Check Gazebo documentation: https://gazebosim.org/docs
4. Review OpenCV documentation: https://docs.opencv.org/

---

**Last Updated:** May 2026  
**ROS 2 Version:** Humble or later  
**Python Version:** 3.10+  
**Gazebo Version:** Latest with ROS 2 integration
