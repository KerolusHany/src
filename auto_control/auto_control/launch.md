colcon build --symlink-install && source install/setup.bash

# ── Terminal 1: launch Gazebo + RViz ────────────────────────────────
ros2 launch auto_bringup task1.launch.py

# ── Terminal 2: vision node ──────────────────────────────────────────
ros2 run auto_control task1_vision

# ── Terminal 3: control node ─────────────────────────────────────────
ros2 run auto_control task1_control

# ── Terminal 4: watch debug camera feed ──────────────────────────────
ros2 run rqt_image_view rqt_image_view
# select /lane_image to see the detected lines
# select /lane_edges to see the Canny edge mask

# ── Watch the error value ────────────────────────────────────────────
ros2 topic echo /lane_error

# ── Tune vision live (no restart needed) ────────────────────────────
ros2 param set /task1_vision_node roi_top_ratio  0.60
ros2 param set /task1_vision_node canny_low      40
ros2 param set /task1_vision_node canny_high     120
ros2 param set /task1_vision_node hough_threshold 20

# ── Tune PID live ────────────────────────────────────────────────────
ros2 param set /task1_control_node kp 0.005
ros2 param set /task1_control_node kd 0.002