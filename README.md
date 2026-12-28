# AmphiBot

This repo contains all the software , hardware and diagrams.

Built on ROS2 Lyrical.

## Quick Start

You can build this with these steps, but make sure to install ROS2 Lyrical, g++ and other dependencies of ROS2.

-- TODO, conver to Lyrical --

```bash
clone the repo. (by git clone)
cd <to the folder>
colcon build
source install/setup.bash
```

## Repo Structure.

- `/ros2` : ROS2 source directory with all packages
- `/firmware` : Contains firmware code for ESP32

### ROS2 Structure

- `amphi_sim` : Contains Simulation files for Gazebo Jetty.
- `amphi_description` : Contains URDF and other components of the Robot.
- `amphi_interfaces` : Custom messages and services for the robot.

## Running the simulation

> You have to be in the `Amphibious_Robot/ros2` folder

``` bash
# On 1 terminal, 
colcon build
source install/local_setup.bash
ros2 launch amphi_sim sim.launch.py

# On terminal 2
source install/local_setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard

```

## Dependencies

```bash
sudo apt install ros-lyrical-nav2-bringup ros-lyrical-slam-toolbox ros-lyrical-robot-localization ros-lyrical-micro-ros-msgs
```
### Release Build
```bash
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
```


## Applications

- **Flood rescue & disaster response** — navigates debris, mud, and flooded zones
- **Dam & infrastructure inspection** — 3D mapping of walls and underwater tunnels
- **Environmental monitoring** — wetlands, water quality, invasive species detection
- **Defense & surveillance** — river/swamp patrol with stealth capabilities
- **Aquaculture & agriculture** — field irrigation canals and offshore modules

---

## Funding & Achievements

- Funded by **Kerala Technological University** via **Research Seed Money (RSM)**
- Review paper submitted to **IEEE** conference:  
*"Revolutionary Screw-Propelled Amphibious Robots for Environmental and Disaster Management"*

---


## Team

- Ashwin P Shine (Repo Master)
- Chandra Rajesh
- Deepak M R
- Jesnamol Varghese
- Anandhakrishnan P S

---
## License

This project is submitted as an academic mini-project under APJ Abdul Kalam Technological University. All rights reserved by the authors.
*2026 - 2027*
