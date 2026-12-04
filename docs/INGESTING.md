# Ingesting the data (aka running)

KD ingests its own messages. A *reader* produces them from a source. The reader lives in its own
small config, passed with `-r`; the pipeline config (`-c`) is the same whatever the source.
`-i` sets the reader's path. Everything downstream (tree generation, SLAM, bundling) sees only KD messages, so a
new source is a new reader, not a new pipeline.

The messages supported by KD are:
- point clouds: `PointCloudXYZT` (3D), `PointCloudXYT` (2D), `PointCloud2` (raw, not interpreted)
- `LaserScan`
- `Imu`, `Odometry`, `TF`
- KD trees (2D, 3D) and descriptors

To those there is also the squeezed cloud. To turn a squeezed cloud into something KD can use you
need the `SqueezerMessageReader`.

| source | reader | `-r` | ROS |
|---|---|---|---|
| Ouster live | OusterMessageReader | `r_ouster.conf` | no |
| boss | BossMessageReader | `r_boss.conf` | no |
| squeezed `.boss` | SqueezerMessageReader | `r_squeeze.conf` | no |
| rosbag2 (db3/mcap) | Rosbag2MessageReader | `r_bag.conf` | yes |

```bash
kd_slam -c $KD_SLAM_CONFIGS/<pipeline>.conf -r $KD_SLAM_CONFIGS/r_<source>.conf -i <input>
```

## Live (Ouster only)

`dl.conf` must list `kd_devices/lib/libkd_io_ouster.so`.

```bash
confviz -c $KD_SLAM_CONFIGS/r_ouster.conf   # set OusterSensor host = sensor IP
kd_slam -c $KD_SLAM_CONFIGS/kd_slam_cticp_handheld_os0-1024.conf -r $KD_SLAM_CONFIGS/r_ouster.conf -g
```

In the `OusterSensor`, `lidar_mode` empty leaves the sensor as configured; `udp_dest` empty uses
our address facing the sensor.

Supported Ouster UDP lidar profiles: `LEGACY` and `RNG19_RFL8_SIG16_NIR16` (single return).
If you want more, pull the Ouster SDK (record with ouster-ros and run KD on the bag).

## Boss

Boss messages mimic a rosbag in a readable format: `<name>.boss` (the messages) +
`<name>.boss.d/` (the binary blobs). Written by `BossMessageWriter` (e.g. `kd_translator` from a
bag), read by `BossMessageReader` (`-r r_boss.conf`), with no ROS.

## Squeeze

A squeezed sequence is a Boss log whose clouds are stored squeezed: each point in 32 bits.
Run it with `-r r_squeeze.conf`, as in the [quick start](QUICK_START.md); the
`SqueezerMessageReader` there unsqueezes the clouds for KD.

To squeeze a bag (this step reads a rosbag2, so it needs the ROS layer; only Ouster organized
clouds can be squeezed):

```bash
kd_translator -c <kd_slam2>/kd_devices/configs/kd_squeezer.conf \
    -r squeezer -w boss_writer -i <bag_dir> -o <seq>.boss
```

The cloud and IMU topics are listed in `bag_reader`. The defaults cover ouster-ros and the old
`os_cloud_node`; add yours with `confviz -c <kd_slam2>/kd_devices/configs/kd_squeezer.conf`.

The squeezer calibrates the beam geometry from the first clouds.
Bags from drivers that use measured encoder angles (old ROS1 driver) don't come back exactly.

## Bag

rosbag2 (db3/mcap) through the `Rosbag2MessageReader` (`-r r_bag.conf`, ROS layer). Supported types:
`sensor_msgs/PointCloud2`, `sensor_msgs/LaserScan`, `sensor_msgs/Imu`, `nav_msgs/Odometry`,
`tf2_msgs/TFMessage`. Tree bags written by `kd_converter` are read the same way.
