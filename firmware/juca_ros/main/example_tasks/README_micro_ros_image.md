# micro-ROS image task

Large-message test of the `micro_ros` component. The robot publishes a **prebuilt JPEG**, stored in flash, as a ROS 2 image once per second, and logs how long each publication takes. There is no camera: the point is to find out how much data the Wi-Fi + micro-ROS agent path carries.

- Source: [`micro_ros_image_task.c`](micro_ros_image_task.c).
- Shared start-up (Wi-Fi, agent, session): [`micro_ros_link.c`](micro_ros_link.c). Wi-Fi credentials and agent address are set in `idf.py menuconfig` exactly as for the [telemetry task](README_micro_ros.md); read that page first for the setup and the agent command.
- Back to the [list of tasks](README.md).

## What it publishes

| Topic | Type | Content |
|---|---|---|
| `/image/compressed` | `sensor_msgs/msg/CompressedImage` | `format = "jpeg"`, `frame_id = "camera"`, the bytes of [`assets/test_pattern.jpg`](assets/test_pattern.jpg), 1 per second |

The placeholder is a 640x480 colour-bar test pattern of 15,684 bytes. The image is **not copied to RAM**: the message points at the flash copy, and micro-ROS copies it piece by piece into its output buffer.

## How to run

1. Configure Wi-Fi and the agent in `idf.py menuconfig` and start the agent (see [README_micro_ros.md](README_micro_ros.md)).
2. In [`main/main.c`](../main.c), enable only `MICRO_ROS_IMAGE_TASK`.
3. `idf.py build flash monitor`.

On the PC:

```
rqt_image_view                 # choose /image/compressed
ros2 topic hz /image/compressed
ros2 topic bw /image/compressed
```

## What to expect

```
I (3700) MICRO_ROS_IMG: Publishing 15684 byte JPEG on /image/compressed every 1000 ms
I (4700) MICRO_ROS_IMG: image #1: 15684 bytes in <N> ms (<X> KB/s) | ok: 1 failed: 0
```

`<N>` and `<X>` are the measurement: the time of each publication and the resulting throughput. Nobody has run this task on the robot yet, so there is no reference value; the first run gives it.

## Size limit

The library's output buffer holds 16 fragments of 1400 bytes, so the largest message is a little under **22,400 bytes** (each fragment carries headers). The task warns at start if the image is larger than 22,000 bytes. If you publish a larger one anyway, `rcl_publish` fails, the log shows `publish FAILED` with the reason, and the task keeps running: that is how to find the real ceiling.

To try other images, replace [`assets/test_pattern.jpg`](assets/test_pattern.jpg) with any baseline JPEG (same name, or change `EMBED_FILES` in [`main/CMakeLists.txt`](../CMakeLists.txt) and the `_binary_*` symbol names in the task). A 2 MP photo is far over the limit; sending one needs the image split into chunks by the application, which this task does not do.

## If something goes wrong

| Symptom | Likely cause |
|---|---|
| Stuck before `Publishing ...` | Wi-Fi or agent problem, see [README_micro_ros.md](README_micro_ros.md) |
| `publish FAILED` on every image | Image over the size limit, or the agent is gone |
| `publish FAILED` only sometimes, with long times | Weak Wi-Fi: the reliable stream is waiting for retransmissions |
| Topic present but `rqt_image_view` shows nothing | Different `ROS_DOMAIN_ID`, or the viewer subscribed with a QoS that does not match (this topic is reliable) |
| Build error `_binary_test_pattern_jpg_start` undefined | The file `assets/test_pattern.jpg` is missing or `EMBED_FILES` was changed |

This task cannot run together with the other micro-ROS tasks (one session only).


## Chunked big image (current behaviour)

The task now publishes [`assets/big_pattern.jpg`](assets/big_pattern.jpg) (1280x960, about 99 KB, roughly 4.5x the single-message limit). It is split into chunks of `MICRO_ROS_IMAGE_CHUNK_BYTES` (16,000 bytes) and each chunk is sent as its own `CompressedImage`. All chunks of an image share `header.stamp`, and `format` is `jpeg;chunk=<i>/<n>;total=<bytes>`. If a chunk fails, the rest of that image is skipped and the failure is logged.

Join them on the PC with `python3 tools/micro_ros_image_reassemble.py [output_dir]` (needs ROS 2 sourced); it writes `image_0001.jpg`, ... and republishes each complete image on `/image/reassembled`. Open that topic in `rqt_image_view`: on `/image/compressed` a viewer decodes each chunk as a whole JPEG and shows only the top of the picture.

Flash: with this image the firmware is 914,528 bytes in a 1 MB app partition (13% free, about 134 KB). A bigger image needs a larger app partition (custom partition table) first.
