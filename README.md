# AmphiBot

This repo contains all the software , hardware and diagrams.

Built on ROS2 Jazzy.

```
touch managed_components/micro-ros__micro_ros_espidf_component/micro_ros_src/src/ros2_tracing/tracetools_launch_examples/COLCON_IGNORE


```



## Quick Start

You can build this with these steps, but make sure to install ROS2 jazzy, g++ and other dependencies of ROS2.

-- TODO, conver to Lyrical --

```bash
clone the repo. (by git clone)
cd <to the folder>
colcon build
source install/setup.bash
# Todo add master file to run
```

## Repo Structure.

- `/docs` : Contain all project documentation , reports
- `/hardware` : Contain all CAD files, electronic schematics and datasheets
- `/src` : ROS2 source directory with all packages

### ROS2 Structure

- `amphi_hardware` : Contains connects ROS2 to ESP32 
- `amphi_perceptible` : Contains GoPro video stream processing.


## Running the simulation

``` bash
#On 1 terminal, 
colcon build
source install/local_setup.bash
ros2 launch amphi_plain_sim amphi_launch.py

# on terminal 2
source install/local_setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard

```

```bash
ros2 run rviz2 rviz2 --ros-args -p use_sim_time:=true

ros2 run teleop_twist_keyboard teleop_twist_keyboard 

```

## Dependencies

```bash
sudo apt install  ros-jazzy-ros2-control ros2-jazzy-webots-ros2 ros-jazzy-slam-toolbox libserial-dev
```


## Team

- Ashwin P Shine (Repo Master)
- Chandra Rajesh
- Deepak M R
- Jesnamol Varghese
- Anandhakrishnan P S

---
*2026 - 2027*
