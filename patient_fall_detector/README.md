# Patient Fall & Activity Detection (ROS 2 Jazzy)

Vision-based perception pipeline for an assistive mobile robot using LAB-space CLAHE preprocessing, MediaPipe Pose (`0.10.21`), spatio-temporal features, and a visibility-weighted recursive Bayesian belief filter.

## Setup (Ubuntu 24.04 / ROS 2 Jazzy)
```bash
pip install mediapipe==0.10.21 "numpy<2" --break-system-packages
cd ~/ros2_ws
colcon build --packages-select patient_fall_detector
source install/setup.bash
```

## Run
```bash
# Terminal 1: Webcam (default '0') or prerecorded video file
ros2 run patient_fall_detector video_publisher
# Or: ros2 run patient_fall_detector video_publisher --ros-args -p video_source:="/path/to/fall.mp4"

# Terminal 2: Fall & activity detector
ros2 run patient_fall_detector fall_detector

# Terminal 3: Visualization
ros2 run rqt_image_view rqt_image_view /perception/annotated_image
```

## ROS 2 Topics
- `/camera/image_raw` (`sensor_msgs/Image`)
- `/patient_activity` (`std_msgs/String`)
- `/fall_alert` (`std_msgs/Bool`)
- `/cmd_vel` (`geometry_msgs/Twist`) — zero velocity halt on confirmed fall
- `/perception/annotated_image` (`sensor_msgs/Image`)
