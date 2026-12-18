# ROS 2 Rover5 Teleoperation

[Interactive drive simulator](https://amitchy77.github.io/Teleoperation-of-Rover5-on-ROS2-using-Dual-Raspberry-Pi/) · [Download interactive HTML](https://github.com/AmitChy77/Teleoperation-of-Rover5-on-ROS2-using-Dual-Raspberry-Pi/raw/refs/heads/main/index.html) · [Hardware demo](https://youtu.be/FQSc3KhBokg) · [Motor and camera pan control](project/motor_control.py)

## Overview

A ROS 2-based teleoperation robot using a Rover5 2-motor chassis and two Raspberry Pis. A PS4 controller connected to the base station Pi drives the robot and rotates a servo-mounted camera, while the robot Pi streams live video back to the operator. The system uses ROS 2 Jazzy, `joy`, `teleop_twist_joy`, and custom motor/servo nodes for differential drive control, camera panning, and real-time video streaming over Wi-Fi using `ROS_DOMAIN_ID`.

## Features

* **Wireless PS4 joystick control**
* **Differential drive** for Rover5 motors
* **Servo-based camera panning** (controlled by right stick)
* **Live USB camera feed** via ROS 2
* **Distributed control** with two Raspberry Pis
* **ROS 2 multi-machine communication** over Wi-Fi
* **Modular Python nodes** for motors, camera, and servo

## Hardware

* **Chassis:** Rover5 2-motor chassis (no encoders)
* **Compute:** Raspberry Pi 4/5 (×2)
* **Input:** PS4 DualShock Controller
* **Vision:** USB Camera
* **Actuation:** Servo motor (SG90) for camera pan
* **Driver:** Motor driver (DRV8833 in the default motor node, TB6612 in the alternate implementation)
* **Power:** Battery pack

## Software Stack

* **OS:** Ubuntu 24.04
* **Middleware:** ROS 2 Jazzy
* **Nodes:**

  * Custom Teleop using PS4 Controller
  * Custom `motor_node` (GPIO control)
  * Custom `servo_driver_node`

---

## Demo

[![Watch the video](https://img.youtube.com/vi/FQSc3KhBokg/0.jpg)](https://youtu.be/FQSc3KhBokg)

---

## Quick Start / Installation

### 1. Setup Workspace

On Raspberry Pi 1 (linked to the chassis), create a workspace and clone this repository:

```bash
mkdir -p ~/ros2_ws/src
```

```bash
cd ~/ros2_ws/src
git clone https://github.com/AmitChy77/Teleoperation-of-Rover5-on-ROS2-using-Dual-Raspberry-Pi.git project
```

With ROS 2 Jazzy, colcon, OpenCV, cv_bridge, RViz and lgpio installed, add the optional keyboard controller if needed:

```bash
sudo apt update
sudo apt install ros-jazzy-teleop-twist-keyboard
```

Build the workspace:

```bash
cd ~/ros2_ws
colcon build --packages-select project
```

Source the workspace:

```bash
source install/setup.bash
```

Set the ROS Domain ID (ensure this matches on **all machines**, Ignore this if using Keyboard only):

```bash
export ROS_DOMAIN_ID=0
```

---

### 2. Running the Code

You can launch the full system or run individual nodes using the commands below.

#### OPTION A: Launch Full System (Recommended)

Starts the combined motor and servo node, camera publisher and RViz. Adjust the absolute RViz configuration path in the launch file to your workspace. The PS4 command publisher runs separately.

The default controller expects normalized drive inputs on `/cmd_vel` and a camera angle in degrees on `/camera_servo`. The camera publisher sends images on `/camera/image_raw` using a 5 Hz timer. The current drive node does not implement a command timeout.

```bash
ros2 launch project robot_with_camera.launch.py
```

---

#### OPTION B: Run Nodes Individually

Run the video streamer:

```bash
ros2 run project livestream
```

Run the motor controller (subscribes to `/cmd_vel`):

```bash
ros2 run project motor_control
```

The default node already controls the camera servo. The separately registered `servo_control` executable is an alternate combined driver for a different motor board. Do not run both against the same GPIO pins.

---

#### OPTION C: Keyboard Control (No PS4 Controller)

If you don’t have a joystick, you can use your keyboard. In this case, run the motor control node and livestream node **individually**.

Run keyboard teleoperation:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

Then, in separate terminals, run:

```bash
ros2 run project livestream
```

```bash
ros2 run project motor_control
```

