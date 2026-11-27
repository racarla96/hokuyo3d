ROS driver node for HOKUYO 3D LIDARs
====================

> [!NOTE]  
> A ROS 2 driver node [urg3d_node2](https://github.com/Hokuyo-aut/urg3d_node2) (maintained by Hokuyo) with the similar API is available.

> [!NOTE]  
> After official ROS 1 EOL, this package is released to [Alpine ROS](https://www.seqsense.org/alpine-ros).

This package provides a ROS driver node for 3D LIDARs with VSSP protocol.
VSSP protocol 1.0, 1.1 (for HOKUYO YVT-X002) and 2.1 (for HOKUYO YVT-35LX) are supported.

## ROS 2 port (branch `ros2-jazzy`)

Port of the ROS 1 node to ROS 2 Jazzy. `include/vssp.h` and `include/vsspdefs.h` (protocol layer) are unchanged.
Verified on 2026-11-27 with a YVT-X002 (firmware 307, VSSP 1.1) on a Jetson Orin NX (aarch64):
`~/points` 20 Hz (`output_cycle: field`, about 43-47k points/s), `~/imu` 1000 Hz, `~/mag` 100 Hz, about 5-6 % of a core, clean stop on SIGINT.

```bash
ros2 launch hokuyo3d hokuyo3d.launch.py ip:=192.168.0.10 frame_id:=hokuyo3d
```

Differences with the ROS 1 node:
- Only `PointCloud2` (`~/points`); the deprecated `PointCloud` and the `interlace` parameter are gone.
- `auto_reset` is a string: `keep` (default), `true` or `false`.
- `SET:_itv` is only sent when `vertical_interlace > 1` (the YVT-X002 rejects it).
- Stop commands are sent before the I/O loop is stopped, on SIGINT and SIGTERM.

**IMU warning:** the scale factors are the defaults for the prototype sensor (see `vsspdefs.h`), not read from the device.
With the sensor at rest the acceleration norm measured 9.35 and 8.61 m/s² in two orientations (gravity is 9.81),
so do not feed this IMU into a filter without calibrating it. SIGTERM was not tested.

![Screen capture of the data](http://openspur.org/~atsushi.w/files/ros_hokuyo3d_cap.png)
