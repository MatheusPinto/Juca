# micro_ros

Precompiled [micro-ROS](https://micro.ros.org/) client library for the Juca firmware: `libmicroros.a` plus the headers of rcl, rclc, the RMW layer, Micro XRCE-DDS and the standard ROS 2 message packages.

Usage example: [`main/example_tasks/micro_ros_task.c`](../../main/example_tasks/micro_ros_task.c), documented in [README_micro_ros.md](../../main/example_tasks/README_micro_ros.md).

## What is inside

| Item | Value |
|---|---|
| Target | ESP32-S3, ESP-IDF v5.3.1 (the library does not link for other chips) |
| Transport | UDP over IPv4 (`RMW_UXRCE_TRANSPORT_UDP`) |
| XRCE-DDS client | 2.4.2 |
| MTU | 1400 bytes (UDP) |
| Stream history | 16 in each direction (reliable messages up to 16 x 1400 = 22,400 bytes, a little less in practice) |
| Entities | 1 node, 4 publishers, 2 subscriptions, 1 service, 1 client |
| Message packages | `std_msgs`, `geometry_msgs`, `sensor_msgs`, `nav_msgs`, `std_srvs`, `diagnostic_msgs` and the others under [`include/`](include) |

These limits were fixed when the library was compiled. They are recorded in [`include/rmw_microxrcedds_c/config.h`](include/rmw_microxrcedds_c/config.h) and [`include/uxr/client/config.h`](include/uxr/client/config.h). **Editing those headers or passing `-D` definitions from the application changes nothing**, because the code is already compiled. To change a limit, or to add a custom message package, the library has to be rebuilt with [micro_ros_espidf_component](https://github.com/micro-ROS/micro_ros_espidf_component) and replaced here together with its `include/` folder.

A message larger than the MTU can only be sent through a **reliable** publisher (`rclc_publisher_init_default`); best-effort streams cannot fragment. The largest message is the output buffer, 22,400 bytes: anything bigger (for example a 2 MP image) has to be split by the application.

The two buffers (input and output) are static RAM, 22.4 KB each. Together with the rest of the library they account for most of the firmware's 112 KB of static RAM when the micro-ROS task is enabled.

## Using it in a component

Add `micro_ros` to `REQUIRES` and include the headers by package:

```c
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rmw_microros/rmw_microros.h>
#include <sensor_msgs/msg/imu.h>
```

The component only provides the client library. Bringing the network up (Wi-Fi, IP address) before the first micro-ROS call is the application's job.

No `lwip_getaddrinfo()` wrapper is needed in the application: [`CMakeLists.txt`](CMakeLists.txt) registers the archive with `add_prebuilt_library()`, which makes the linker resolve the library's network calls against ESP-IDF's lwIP.

## Origin

Built with [micro_ros_espidf_component](https://github.com/micro-ROS/micro_ros_espidf_component) (`humble` branch) in the stand-alone test project [MicroROS-ESP32](https://github.com/matheusp1506/MicroROS-ESP32).

## Rebuilding the library

The limits above come from `app-colcon.meta` in the **root of the project that builds the library**. The component reads exactly that file name; a `colcon.meta` in the project root is ignored.

```json
{
    "names": {
        "microxrcedds_client": {
            "cmake-args": ["-DUCLIENT_UDP_TRANSPORT_MTU=1400"]
        },
        "rmw_microxrcedds": {
            "cmake-args": [
                "-DRMW_UXRCE_STREAM_HISTORY=16",
                "-DRMW_UXRCE_MAX_PUBLISHERS=4",
                "-DRMW_UXRCE_MAX_SUBSCRIPTIONS=2"
            ]
        }
    }
}
```

1. In that project run `idf.py set-target esp32s3`; select micro-ROS over Micro XRCE-DDS and the WLAN interface in `menuconfig`.
2. If you changed `app-colcon.meta`, delete `micro_ros_src/` and `include/` inside the component first: it does not rebuild by itself.
3. Run `idf.py build` without interrupting it. It clones about 20 repositories; if it is cut off, `micro_ros_src/src` stays half filled and every later build fails with `rosidl_default_generators` not found until that folder is deleted.
4. Replace `libmicroros.a` and the whole `include/` folder here, together.
5. Check `include/uxr/client/config.h` and `include/rmw_microxrcedds_c/config.h` for the new values.

`RMW_UXRCE_STREAM_HISTORY` must be a power of two. `..._HISTORY_INPUT` and `..._HISTORY_OUTPUT` can be set separately (both together) to give the input buffer fewer MTUs than the output.
