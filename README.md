# Lab 2 — Four-DOF Robotic Arm

Robotics | Mechatronics Engineering | Alexandria University

## Overview

This project models and controls a four-degree-of-freedom robotic arm using ROS 2. A manual graphical interface publishes joint trajectories to the simulated arm in Gazebo, updates its visualization in RViz2 and sends the corresponding position commands to four physical servos through an Arduino Uno.

**Platform:** Ubuntu 22.04, ROS 2 Humble, Gazebo Fortress, RViz2, Python 3, Arduino Uno.

## System architecture

```text
Manual GUI / Python trajectory publisher
                |
       /arm_controller/joint_trajectory
           |                    |
    Gazebo controller       Serial bridge
           |                    |
      /joint_states          USB serial
           |                    |
  robot_state_publisher     Arduino Uno
           |                    |
          RViz2             Four servos
```

The `JointTrajectory` message contains joint names, target positions in radians and timing information. The Gazebo joint trajectory controller executes the motion. The joint state broadcaster publishes simulated positions for RViz2. The hardware bridge converts the same trajectory into servo angles, interpolates timed waypoints and transmits position setpoints over USB. Physical servo positions are not measured by ROS.

## Repository structure

```text
src/
  arm_description/    URDF/Xacro model and RViz configuration
  arm_simulation/     Gazebo world, controllers and simulation launch
  arm_controller/     Manual GUI, trajectory publisher and full demo launch
  arm_hardware/       Serial bridge, launch and calibration configuration
firmware/
  arm_servo_firmware/  Arduino firmware for four servos
README.md
```

Additional documentation and hardware illustrations may be included if available. No separate `tools/` directory is required to build or launch the project.

## Robot model

| Component | Length | Joint axis |
|---|---:|---|
| Base | 8 cm | joint1: Z (yaw) |
| L1 | 12 cm | joint2: Y (pitch) |
| L2 | 15 cm | joint3: Y (pitch) |
| L3 | 9 cm | joint4: Y (pitch) |
| End effector | 6 cm | Fixed fingers |

The URDF contains visual, collision and inertial properties. The base is fixed to the world in Gazebo. At the zero pose, the end-effector tip is at approximately (0.30, 0, 0.20) m relative to the base frame. Positive pitch angles rotate the links downward.

## Installation and build

Install ROS 2 Humble first, then install the following dependencies on Ubuntu 22.04:

```bash
sudo apt update
sudo apt install -y ros-humble-desktop ros-dev-tools ros-humble-xacro \
  ros-humble-ros-gz ros-humble-gz-ros2-control \
  ros-humble-ros2-control ros-humble-ros2-controllers \
  ros-humble-joint-state-publisher-gui python3-serial python3-tk
```

Place the repository contents in `~/robotic_arm_ws`, with `src/` directly inside the workspace.

```bash
cd ~/robotic_arm_ws
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

If rosdep has not previously been initialized, run `sudo rosdep init` and `rosdep update` first.

## Launch the project

Open a fresh terminal. Do not run Lab 3 simultaneously using the same ROS domain.

### Simulation without Arduino

```bash
cd ~/robotic_arm_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch arm_controller full_demo.launch.py dry_run:=true
```

The updated launch starts Gazebo physics first, spawns the robot, activates the controllers and then opens Gazebo and RViz2. Use the four sliders in the GUI to command the arm. Dry-run mode prints the serial commands without opening an Arduino port.

### Full demonstration with Arduino

Upload the firmware and verify the physical calibration before enabling servo power.

```bash
cd ~/robotic_arm_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch arm_controller full_demo.launch.py dry_run:=false port:=/dev/ttyACM0
```

If the device uses another port, substitute the correct value. The two launch modes above assume the four-servo and staged-launch updates have been applied to the source files and rebuilt.

## Arduino setup

Upload `firmware/arm_servo_firmware/arm_servo_firmware.ino` using Arduino IDE with the Servo library and Arduino Uno selected. All four servos are standard 180-degree positional servos, not continuous-rotation servos.

| Joint | Function | Arduino signal pin | Home angle | ROS limits (rad) |
|---|---|---|---:|---|
| joint1 | Base rotation | D9 | 90° | -1.3963 to +1.3963 |
| joint2 | Shoulder | D10 | 90° | -1.2 to +0.5 |
| joint3 | Elbow | D11 | 110° | -1.5 to +0.2 |
| joint4 | Wrist | D12 | 110° | -1.5 to +0.2 |

Connect all servo grounds, the external power supply ground and Arduino GND together. Use a regulated external supply at the voltage specified for the servos, sized for their combined peak current. Do not power the servos from the Arduino 5V pin. Test unloaded and keep the mechanism clear of mechanical stops. Close Arduino Serial Monitor before starting the ROS bridge.

If USB access is denied:

```bash
sudo usermod -aG dialout $USER
```

Log out and back in. Find the serial port using `ls /dev/ttyACM* /dev/ttyUSB* 2>/dev/null`.

## Serial communication

- Transport: USB serial, 115200 baud, 8N1.
- Format: four integer servo angles separated by commas, terminated by a newline.
- Order: joint1, joint2, joint3, joint4.
- Example home command: `90,90,110,110\n`.
- Firmware validates the frame, clamps positions and drives the servos through the Arduino Servo library.

The bridge converts joint radians to degrees and applies the configured home angle, direction and offset. The nominal servo command limits are 10° to 170°. Calibration is stored in `src/arm_hardware/config/bridge.yaml`. Keep the firmware home and limits consistent with that configuration.

## Verification

```bash
ros2 control list_controllers
ros2 topic echo /joint_states --once
```

Run these in a second terminal with the same ROS environment and domain. The arm controller and joint state broadcaster should be active. Move each GUI slider and confirm movement in Gazebo and RViz2 and a change in the corresponding element of the serial frame.

Simulation and four-channel dry-run output have been observed working on the development computer. The final staged launch revision and real four-servo operation must be verified on the target computer before claiming full hardware acceptance. The gripper fingers are fixed in this lab.
