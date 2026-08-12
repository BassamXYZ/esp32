# ESP32 Differential Robot Driver

Firmware for an **ESP32** differential-drive robot that connects to **ROS2 Jazzy** over WiFi using **micro-ROS**.
It integrates with `ros2_control` running on your laptop.

---

## Architecture

```
┌──────────────────────── ROBOT (ESP32) ───────────────────────┐
│                                                               │
│  MPU6050 ──I2C──► ImuDriver ──────────────► /imu/data        │
│                                               (sensor_msgs/Imu)│
│  Encoders ──ISR──► VelocityController ────► /joint_states    │
│                         ▲                    (sensor_msgs/JointState)
│                         │                                     │
│  MotorDriver ───────────┘           ◄── /joint_vel_cmd       │
│                                         (std_msgs/Float64MultiArray)│
└─────────────────────────────────────────── WiFi/UDP ─────────┘
                                                │
                              ┌─────────────────▼──────────────┐
                              │  micro-ROS Agent (laptop)      │
                              └─────────────────┬──────────────┘
                                                │ ROS2 topics
                              ┌─────────────────▼──────────────┐
                              │  ros2_control                  │
                              │  └── diff_drive_controller     │
                              │       ├── reads /joint_states  │
                              │       └── writes /joint_vel_cmd│
                              └────────────────────────────────┘
```

---

## Hardware Setup

### Minimum wiring (edit `include/config.h` for your pins)

| Component     | Default GPIO |
|---------------|-------------|
| Motor L IN1   | 25          |
| Motor L IN2   | 26          |
| Motor L ENA   | 27 (PWM)    |
| Motor R IN3   | 32          |
| Motor R IN4   | 33          |
| Motor R ENB   | 14 (PWM)    |
| IMU SDA       | 21          |
| IMU SCL       | 22          |

> **Note:** GPIO 34, 35, 36, 39 are input-only on ESP32 — perfect for encoders.
> Use interrupt-capable GPIOs for encoder A channels.

---

## Software Setup

### 1 — Prerequisites on your laptop

```bash
# micro-ROS agent
sudo apt install ros-jazzy-micro-ros-agent

# ros2_control stack (if not already installed)
sudo apt install ros-jazzy-ros2-control \
                 ros-jazzy-ros2-controllers \
                 ros-jazzy-diff-drive-controller
```

### 2 — Configure the firmware

Open `include/config.h` and edit:

```cpp
#define WIFI_SSID        "your_network"
#define WIFI_PASSWORD    "your_password"
#define AGENT_IP         "192.168.x.x"    // laptop IP on same WiFi
#define AGENT_PORT       8888

// Physical parameters
#define WHEEL_RADIUS_M      0.033f
#define WHEEL_SEPARATION_M  0.160f
#define ENCODER_CPR         1320           // counts/rev after gearbox
```

### 3 — Flash the ESP32

```bash
cd esp32_diff_driver
pio run --target upload
pio device monitor          # watch boot log
```

### 4 — Start the micro-ROS agent on the laptop

```bash
# In a new terminal:
source /opt/ros/jazzy/setup.bash
ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888
```

You should see `[micro_ros_agent] [info] ... new client connected`.

### 5 — Verify topics

```bash
ros2 topic list
# Expected:
#   /joint_states
#   /imu/data
#   /joint_vel_cmd

ros2 topic hz /joint_states    # should be ~50 Hz
ros2 topic hz /imu/data        # should be ~50 Hz
```

---

## ros2_control Integration

Add this to your robot's `ros2_control` YAML config:

```yaml
# diff_drive_controller.yaml
controller_manager:
  ros__parameters:
    update_rate: 50

diff_drive_controller:
  ros__parameters:
    left_wheel_names:  ["left_wheel_joint"]
    right_wheel_names: ["right_wheel_joint"]
    wheel_separation:  0.160
    wheel_radius:      0.033
    use_stamped_vel:   false
    publish_rate:      50.0
    # Topic that goes to the ESP32
    velocity_rolling_window_size: 10
```

Your hardware interface plugin should:
- **Read** `/joint_states` → forward to `ros2_control`
- **Write** `/joint_vel_cmd` ← receive from `ros2_control`

See the companion package `esp32_diff_hw_interface` (ROS2 side) for the
`hardware_interface::SystemInterface` implementation.

---

## Tuning the PID

The velocity PID defaults in `config.h` are conservative starting points.
Adjust `PID_KP`, `PID_KI`, `PID_KD` while monitoring:

```bash
ros2 topic echo /joint_states   # watch velocity.data[0] and [1]
```

Send a test command directly:

```bash
ros2 topic pub /joint_vel_cmd std_msgs/msg/Float64MultiArray \
  "data: [3.0, 3.0]" --once
```

---

## Troubleshooting

| Symptom | Check |
|---------|-------|
| Agent shows no connection | Verify `AGENT_IP` in `config.h` matches laptop IP; both devices on same WiFi/subnet |
| IMU not found at boot | Check `IMU_ADDR` (0x68 vs 0x69); check SDA/SCL wiring |
| Encoder counts wrong direction | Set `invert=true` in `Encoder` constructor call |
| Motors spin wrong direction | Set `invert=true` in `MotorDriver` constructor |
| Robot drifts | Recalibrate `ENCODER_CPR`; retune PID; check `WHEEL_SEPARATION_M` |
| Watchdog resets | Increase `CONFIG_MICRO_ROS_APP_STACK` in `platformio.ini` |

---

## File Map

```
esp32_diff_driver/
├── platformio.ini          ← PlatformIO + library config
├── include/
│   ├── config.h            ← ★ Edit this first
│   ├── motor_driver.h      ← H-bridge + velocity PID
│   └── imu_driver.h        ← MPU6050 wrapper
├── src/
│   └── main.cpp            ← micro-ROS node (publishers, subscriber, timers)
└── scripts/
    └── start_agent.sh      ← Run on laptop to start micro-ROS agent
```
