# esp_bridge

ROS 2 node that bridges between the high-level control stack and the ESP32 hardware (or Gazebo simulation).

* **Sim mode (`sim:=true`)**: Stands in for the ESP32. Converts `/esp/cmd` to `/cmd_vel` for Gazebo (zeroing out if disarmed or after a 500 ms timeout) and publishes synthetic `/esp/telemetry_raw` at 30 Hz.
* **Real mode (`sim:=false`)**: Sits behind `micro_ros_agent`. Converts `/esp/telemetry_raw` from the ESP32 into `/imu/data_raw`, `/imu/mag`, and `/odometry/wheel` (land only). Commands go straight from `rt_mux` to the ESP32 via the agent.

---

## Build

```bash
cd ~/ros2_ws
colcon build --packages-select amphi_interfaces esp_bridge
source install/setup.bash
```

---

## Run in Simulated Environment (Gazebo)

1. Start your Gazebo simulation and `ros_gz_bridge`.
2. Run `esp_bridge` in sim mode:
   ```bash
   ros2 run esp_bridge bridge_node --ros-args --params-file src/esp_bridge/config/robot.yaml -p sim:=true
   ```
3. *(Optional)* Inject faults at runtime:
   ```bash
   ros2 param set /esp_bridge fault_leak true
   ros2 param set /esp_bridge fault_low_battery true
   ros2 param set /esp_bridge fault_rc_override true
   ros2 param set /esp_bridge fault_blackout_sec 3.0
   ```

---

## Run in Real Environment (Pi / Laptop + ESP32)

Do **not** run Gazebo in this mode.

1. **Terminal 1** — Start the micro-ROS agent:
   ```bash
   export ROS_DOMAIN_ID=0
   ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/esp32_uros -b 115200
   ```
2. **Terminal 2** — Start `esp_bridge` in real mode:
   ```bash
   export ROS_DOMAIN_ID=0
   ros2 run esp_bridge bridge_node --ros-args --params-file src/esp_bridge/config/robot.yaml -p sim:=false
   ```
3. **Terminal 3** — Start `rt_mux` and `state_mgr` to send commands and manage system state.
