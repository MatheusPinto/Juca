# micro-ROS receive task

Receive test of the `micro_ros` component. The robot listens to two topics, logs everything that arrives, and has a **timeout** on the velocity command. It does **not** drive the motors, so it is safe to run on the bench.

- Source: [`micro_ros_cmd_task.c`](micro_ros_cmd_task.c).
- Shared start-up (Wi-Fi, agent, session): [`micro_ros_link.c`](micro_ros_link.c). Setup and the agent command are in [README_micro_ros.md](README_micro_ros.md).
- Back to the [list of tasks](README.md).

## What it listens to

| Topic | Type | Use |
|---|---|---|
| `/cmd_vel` | `geometry_msgs/msg/Twist` | `linear.x` in m/s and `angular.z` in rad/s, the same convention as `diff_drive_twist_t` in the [`diff_drive`](../../components/diff_drive) component |
| `/juca/message` | `std_msgs/msg/String` | Free text, to test arbitrary payloads (up to 63 characters; longer texts are dropped) |

## How to run

1. Configure Wi-Fi and the agent in `idf.py menuconfig` and start the agent (see [README_micro_ros.md](README_micro_ros.md)).
2. In [`main/main.c`](../main.c), enable only `MICRO_ROS_CMD_TASK`.
3. `idf.py build flash monitor`.
4. From the PC:

```
# a velocity command, repeated at 5 Hz
ros2 topic pub -r 5 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}, angular: {z: 0.5}}"

# a single text
ros2 topic pub --once /juca/message std_msgs/msg/String "{data: 'hello juca'}"
```

## What to expect

```
I (3700) MICRO_ROS_CMD: Listening on /cmd_vel and /juca/message (command timeout 500 ms)
I (9100) MICRO_ROS_CMD: /cmd_vel #1: linear_x = 0.200 m/s, angular_z = 0.500 rad/s
I (9300) MICRO_ROS_CMD: /juca/message #1: "hello juca" (10 bytes)
W (9900) MICRO_ROS_CMD: Command timeout: no /cmd_vel for 500 ms. Command set to zero.
I (14700) MICRO_ROS_CMD: received: 6 /cmd_vel, 1 text | command: none (linear_x = 0.000, angular_z = 0.000)
```

Stop the `ros2 topic pub` (Ctrl+C) and, half a second later, the timeout warning appears. This is the safety behaviour: a robot that kept the last command after losing Wi-Fi would drive away.

## Driving the robot with it

The two places are marked in the source. Convert the stored command to a `diff_drive_twist_t` and call `diff_drive_set_twist()` in the `/cmd_vel` callback, and again with zeros when the watchdog fires. The motor setup (shared ADC, wheels, `diff_drive_init()`, calibration) is in [`diff_drive_task.c`](diff_drive_task.c); it cannot be copied into this task as is, because both would then own the same motors and the whole task would need to be merged with it.

All callbacks run in this one task because rcl is not thread-safe. Another task (the drive task, for example) must receive the command through a FreeRTOS queue, not call rcl itself.

## Limits to keep in mind

- Each subscription keeps **one** pending message (`RMW_UXRCE_MAX_HISTORY` is 1 in the precompiled library). If two messages arrive within one 10 ms cycle, the older one is lost: fine for `/cmd_vel`, relevant if you use the text topic to carry data that must not be lost.
- The library has room for 2 subscriptions; both are used.

## If something goes wrong

| Symptom | Likely cause |
|---|---|
| Nothing logged when you publish | Different `ROS_DOMAIN_ID`, or the agent does not show the node: check `ros2 topic list` and the agent output |
| `/cmd_vel` arrives but the text does not | Text longer than 63 characters |
| `Executor error` in the log | The link to the agent was lost; reset the board |

This task cannot run together with the other micro-ROS tasks (one session only).
