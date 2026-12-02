# micro-ROS full task

Combined test of the `micro_ros` component: the robot **publishes telemetry and an image and receives commands, all in one node**. It is the [telemetry](README_micro_ros.md), [image](README_micro_ros_image.md) and [receive](README_micro_ros_cmd.md) examples running together, with a link between them so the round trip can be seen.

- Source: [`micro_ros_full_task.c`](micro_ros_full_task.c).
- Shared start-up (Wi-Fi, agent, session): [`micro_ros_link.c`](micro_ros_link.c). Setup and the agent command are in [README_micro_ros.md](README_micro_ros.md); read it first.
- Back to the [list of tasks](README.md).

Everything is **simulated**: no motor, encoder or IMU is touched, so it is safe on the bench.

## What it does

```
PC --/cmd_vel-----------> simulated robot --/odom, /imu/data--> PC
PC --/juca/message------> robot ----------/juca/echo---------> PC
                          robot --/image/compressed (JPEG)---> PC
```

| Direction | Topic | Type | Rate |
|---|---|---|---|
| Publishes | `/odom` | `nav_msgs/msg/Odometry` | 20 Hz |
| Publishes | `/imu/data` | `sensor_msgs/msg/Imu` | 20 Hz |
| Publishes | `/image/compressed` | `sensor_msgs/msg/CompressedImage` (alternating the small [test_pattern.jpg](assets/test_pattern.jpg), 1 chunk, and the big [big_pattern.jpg](assets/big_pattern.jpg), several chunks) | every 2 s |
| Publishes | `/juca/echo` | `std_msgs/msg/String` | a copy of each text received |
| Receives | `/cmd_vel` | `geometry_msgs/msg/Twist` | the simulated robot follows it |
| Receives | `/juca/message` | `std_msgs/msg/String` | up to 63 characters, echoed on `/juca/echo` |

The simulated robot integrates the velocity it receives (`linear.x` in m/s, `angular.z` in rad/s), so a command from the PC shows up in `/odom`: the position moves and the yaw turns. With no command it stands still. As in the [receive task](README_micro_ros_cmd.md), **500 ms without `/cmd_vel` stops it**.

## How to run

1. Configure Wi-Fi and the agent in `idf.py menuconfig` and start the agent (see [README_micro_ros.md](README_micro_ros.md)).
2. In [`main/main.c`](../main.c), enable only `MICRO_ROS_FULL_TASK`.
3. `idf.py build flash monitor`.
4. From the PC:

```
ros2 topic echo /odom --field pose.pose.position              # watch the position
ros2 topic pub -r 5 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}, angular: {z: 0.5}}"
ros2 topic pub --once /juca/message std_msgs/msg/String "{data: 'hello juca'}"
ros2 topic echo /juca/echo                                    # the same text comes back
python3 tools/micro_ros_image_reassemble.py --no-save          # joins the chunks
rqt_image_view                                                # choose /image/reassembled
```

## What to expect on the monitor

A status line every 5 s, with the two things to read:

```
I (...) MICRO_ROS_FULL: pose (0.41, 0.07) yaw 0.30 | cmd active (0.20 m/s, 0.50 rad/s) | rx: 25 cmd_vel, 1 text
I (...) MICRO_ROS_FULL: tx: telemetry 200 ok/0 failed (worst delay <D> ms) | image 2 ok/0 failed (last <T> ms) | echo 1 ok/0 failed
```

(The numbers are an illustration of the format. Nobody has run this task on the robot yet, so there is no reference value for `<D>` or `<T>`; the first run gives them.)

## Why it is one task, and what that costs

The precompiled library supports **one session**, and rcl is **not thread-safe**. The publishing and the receiving therefore share one loop, and a slow call delays all the others.

The slow call is the image: a reliable publish returns only after the agent acknowledged every fragment. While it runs, nothing else does: the 20 Hz telemetry waits and so does the reception of `/cmd_vel`. The status line shows this as **`worst delay`**, the longest a telemetry publication was late during the last 5 s, and `last` is the size and duration of the last image (the big one takes several times longer than the small one, so the delay alternates). That is the main result of this test: whether the delay caused by the image is acceptable for what you want to send at 20 Hz.

- **Baseline:** even with no image, expect a delay of up to about 15 ms, from the loop period (it sleeps one tick per cycle so the idle task can run).
- **If the delay is too large:** lengthen `FULL_IMAGE_PERIOD_MS`, use a smaller image, or move to a design where the image is sent in smaller chunks between telemetry publications.
- **Late telemetry is skipped, not queued:** after an image the task resumes at the next period instead of sending a burst. The simulated pose uses the real elapsed time, so it stays correct.

## Limits to keep in mind

- It uses **4 of 4 publishers, 2 of 2 subscriptions and 6 of 6 topics** of the precompiled library. Nothing can be added without rebuilding it ([component README](../../components/micro_ros/README.md)).
- Each subscription keeps **one** pending message. A `/cmd_vel` that arrives while an image is being sent can be replaced by the next one: fine for a command, not for data that must not be lost.
- A text of 64 characters or more is dropped.

## If something goes wrong

| Symptom | Likely cause |
|---|---|
| Stops before `Running:` | Wi-Fi or agent problem, see [README_micro_ros.md](README_micro_ros.md) |
| `Failed status on line N` and the task stops | An entity could not be created: the agent usually prints the reason. Restart the agent and reset the board |
| `image publish FAILED` | A chunk failed (the log gives the image size and chunk number), or the agent is gone. Images are chunked as in the [image task](README_micro_ros_image.md); rebuild the PC side with `tools/micro_ros_image_reassemble.py` |
| `worst delay` in the hundreds of ms | The image is slow to send: weak Wi-Fi or a large image |
| `/odom` does not move after `/cmd_vel` | Different `ROS_DOMAIN_ID`, or `ros2 topic pub` was started without `-r`: a single command is stopped by the 500 ms timeout |
| `/juca/echo` silent | Text longer than 63 characters |

This task cannot run together with the other micro-ROS tasks (one session only).
