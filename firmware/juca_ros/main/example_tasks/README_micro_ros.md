# micro-ROS telemetry task

Connectivity test of the `micro_ros` component. The robot joins your Wi-Fi network, finds a micro-ROS agent running on your computer and publishes two ROS 2 topics with **simulated** data.

- Source: [`micro_ros_task.c`](micro_ros_task.c).
- Component: [`components/micro_ros`](../../components/micro_ros) (precompiled library, see its [README](../../components/micro_ros/README.md)).
- Shared start-up (Wi-Fi, agent, session): [`micro_ros_link.c`](micro_ros_link.c).
- Sibling tests: [image](README_micro_ros_image.md) (sending a large message), [receive](README_micro_ros_cmd.md) (commands from the PC) and [full](README_micro_ros_full.md) (all of them in one task). Only one of the four can run at a time.
- Back to the [list of tasks](README.md).

## What you get out of it

- Proof that the whole path works: ESP32-S3 -> Wi-Fi -> UDP -> micro-ROS agent -> ROS 2 graph.
- The start-up sequence of a micro-ROS node: agent address, ping, session, node, publishers, clock synchronization.
- Two topics at 20 Hz, describing a robot that spins in place at 1 rad/s:

| Topic | Type | Content |
|---|---|---|
| `/odom` | `nav_msgs/msg/Odometry` | Fixed position, yaw growing at 1 rad/s, `twist.angular.z = 1.0` |
| `/imu/data` | `sensor_msgs/msg/Imu` | Same orientation, `angular_velocity.z = 1.0`, `linear_acceleration.z = 9.81` |

The task does **not** touch the motors, the encoders or the IMU. Nothing moves.

## Before you run it

1. **Configure Wi-Fi and the agent address.** They live in Kconfig, not in the source, so they are never committed (`sdkconfig` is gitignored):

   ```
   idf.py menuconfig
   ```

   Open `Juca micro-ROS & Wi-Fi Configuration` and set:

   | Option | Meaning |
   |---|---|
   | WiFi SSID | Name of the network (2.4 GHz; the ESP32-S3 has no 5 GHz radio) |
   | WiFi Password | WPA2 or newer. Open and WEP/WPA networks are refused |
   | Micro-ROS Agent IP | IPv4 address of the computer that runs the agent |
   | Micro-ROS Agent Port | UDP port of the agent (default `8888`) |

2. **Start the agent** on the computer, which must be on the same network as the robot:

   ```
   docker run -it --rm --net=host microros/micro-ros-agent:humble udp4 --port 8888
   ```

   or, with micro-ROS installed in your ROS 2 workspace:

   ```
   ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888
   ```

   Replace `humble` with your ROS 2 distribution. If the computer has a firewall, allow incoming UDP on that port.

## How to run

1. In [`main/main.c`](../main.c), comment out the other `#define` lines and remove the `//` from `MICRO_ROS_TASK`.
2. Build, flash and open the monitor: `idf.py build flash monitor`.

## What to expect

On the serial monitor:

```
I (1234) MICRO_ROS: Waiting for Wi-Fi connection to "<ssid>"...
I (3456) MICRO_ROS: Connected to AP. IP: 192.168.1.57
I (3460) MICRO_ROS: Agent found. Creating node...
I (3700) MICRO_ROS: Publishing simulated /odom and /imu/data at 20 Hz
I (8700) MICRO_ROS: yaw = 5.00 rad | messages sent: 200 | failed: 0
```

On the computer:

```
ros2 node list                 # /juca_esp32_node
ros2 topic list                # /odom and /imu/data
ros2 topic hz /odom            # about 20 Hz
ros2 topic echo /imu/data --once
```

## If something goes wrong

| Symptom | Likely cause |
|---|---|
| Stuck on `Waiting for Wi-Fi connection`, with `Wi-Fi disconnected. Reconnecting...` repeating | Wrong SSID or password, 5 GHz-only network, or a network weaker than WPA2 |
| `Waiting for micro-ROS agent at <ip>:<port>...` repeating | Agent not running, wrong IP/port in menuconfig, firewall, or robot and computer on different networks |
| `Failed status on line N` and the task stops | An rcl call failed; the agent usually prints the reason. Restart the agent and reset the board |
| `failed:` counter growing | Lost link to the agent (Wi-Fi range, agent closed). The task does not reconnect by itself: reset the board |
| Topics listed but `ros2 topic echo` shows nothing | `ROS_DOMAIN_ID` of the terminal differs from the agent's (the node uses domain 0) |

## Limits to keep in mind

- The library is precompiled with room for **1 node, 4 publishers, 2 subscriptions, 1 service and 1 client**; this task uses two publishers. Larger limits require rebuilding the library (see the [component README](../../components/micro_ros/README.md)).
- The largest message is a little under **22,400 bytes** (MTU 1400 x history 16, minus the headers of each fragment). Anything bigger has to be split by the application.
- Wi-Fi uses the radio shared with ADC2. The current sensors of the robot are on ADC1 ([`juca_board.h`](../juca_board.h)), so this task can run together with the motor tasks.
- The firmware with Wi-Fi and micro-ROS takes about 0.9 MB of the default 1 MB app partition (12% free) and 112 KB of static RAM. If the build ever reports that the app does not fit, select a larger partition table in `menuconfig` (`Partition Table` -> `Single factory app (large), no OTA`).
