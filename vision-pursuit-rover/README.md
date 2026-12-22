# Vision Pursuit Rover

An autonomous ROS 2 rover that searches an area, locates a coloured target with its camera, pursues it, avoids obstacles using a lidar, and stops once it reaches the target.

<p align="center">
  <img src="media/photos/robot/robot-front.jpeg" alt="The Vision Pursuit Rover" width="420">
</p>

It is implemented as a finite state machine with four states, and was first developed in simulation (Gazebo and RViz2) before running on a physical rover.
A single ROS 2 node runs on a laptop. It receives the camera and lidar streams from the Raspberry Pi on the rover, decides what to do ten times a second, and sends velocity commands back.

## Demo

| Front | Side | Top |
|:---:|:---:|:---:|
| <img src="media/photos/robot/robot-front.jpeg" width="260"> | <img src="media/photos/robot/robot-side.jpeg" width="260"> | <img src="media/photos/robot/robot-top.jpeg" width="260"> |

**Full run on the rover:** [final_video.mp4](media/videos/robot/final_video.mp4)

## How it works

The rover has 4 states:

| State | When | What the rover does |
|---|---|---|
| **Search** | No target, path clear | Follows a lawnmower pattern to scan the area, looking for the target |
| **Pursue** | Target in view, path clear | Steers toward the target and drives straight towards it |
| **Avoid** | Obstacle detected | Moves forward while turning to the side with more free space |
| **Stop** | Close to the target | The target has been reached, so the rover stops moving forward |

The rover sweeps the area until its camera (OpenCV colour detection) spots the green target, then steers toward it. If the lidar sees something close ahead, it turns toward the free side, and it stops once it reaches the target.

## Hardware and software

Built on the **TortoiseBot** kit (Raspberry Pi 4, USB webcam, YDLIDAR, 2 BO motors with an L298N driver, 11.1 V Li-ion battery). Runs on Ubuntu 22.04 with ROS 2 Humble, Python 3, OpenCV, NumPy and `cv_bridge`, with Gazebo Ignition and RViz2 for simulation.

## Simulation

The detection and avoidance were first developed and tuned in simulation, in three environments of increasing difficulty (easy, medium and hard).

| Gazebo simulation | RViz2 |
|:---:|:---:|
| <img src="media/photos/rviz/gazebo.png" width="380"> | <img src="media/photos/rviz/rviz2.png" width="380"> |

| Camera feed in RViz2 | Lidar scan in RViz2 |
|:---:|:---:|
| <img src="media/photos/rviz/camera-feed.png" width="380"> | <img src="media/photos/rviz/lidar-scan.png" width="380"> |

## How to run

The rover and laptop must be on the same network with the same `ROS_DOMAIN_ID`.

**1. On the rover** (two SSH terminals, `ssh tortoisebot@<ROBOT_IP>`):

```bash
# terminal 1: lidar and drive system
ros2 launch tortoisebot_bringup autobringup.launch.py use_sim_time:=False exploration:=True slam_only:=True

# terminal 2: camera
ros2 run image_tools cam2image --ros-args -p width:=320 -p height:=240 -p frequency:=10.0 -p reliability:=best_effort -p depth:=1
```

**2. On the laptop**, put the node in a ROS 2 package and run it:

```bash
cd ~/ros2_ws/src
ros2 pkg create --build-type ament_python vision_pursuit --dependencies rclpy sensor_msgs geometry_msgs cv_bridge
cp <path-to-this-repo>/vision-pursuit-rover/src/04_final_code/vision_pursuit.py vision_pursuit/vision_pursuit/
```

Add `'vision_pursuit = vision_pursuit.vision_pursuit:main'` to `console_scripts` in `vision_pursuit/setup.py`, then:

```bash
cd ~/ros2_ws && colcon build --packages-select vision_pursuit
source install/setup.bash
ros2 run vision_pursuit vision_pursuit
```

Press **Ctrl+C** to stop. The node sends a zero velocity on exit, so the rover halts.

`test/motor_test.py` is a quick motor check (forward, turns, stop). Run it first with the wheels lifted off the ground.

## Project structure

```
vision-pursuit-rover/
├── README.md
├── media/
│   ├── photos/
│   │   ├── robot/            # photos of the rover
│   │   └── rviz/             # Gazebo and RViz2 screenshots
│   └── videos/
│       └── robot/            # final demo video
├── src/
│   ├── 01_python_oops/       # Python OOP practice
│   ├── 02_turtlesim/         # ROS 2 basics: shapes, boundary, go-to-goal with PID, state machine
│   ├── 03_simulation/        # colour detector and obstacle detector
│   └── 04_final_code/        # final vision pursuit node
└── test/
    └── motor_test.py
```

## Videos

Demo videos from turtlesim and the simulation (RViz2): [Google Drive](https://drive.google.com/drive/folders/1dq6ndbAeiTWgu_Y-5ZS8zj63heBWzbGq?usp=sharing)

## Team members

- Soham Raje
- Shreya Mahajan
- Pranjal Prasad

## Acknowledgements

The rover is a TortoiseBot kit by [RigBetel Labs](https://rigbetellabs.com). The robot's bring-up software and lidar driver come from their [TortoiseBot repository](https://github.com/rigbetellabs/tortoisebot), and we assembled the rover using their [Hardware Assembly guide](https://github.com/rigbetellabs/tortoisebot/wiki/2.-Hardware-Assembly). The perception and decision-making code in this project is our own.
