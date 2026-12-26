# Quick Guide

## Workflow

```
bag -> (squeeze) -> kd_slam -> .tum
                            -> map -> kd_bundler -> refined map
                                                 -> .ply -> kd_mesher
                            -> .kf + refined map -> kd_map_replay -> refined .tum

bag + .tum -> kd_tumtool                 does the trajectory hold?
bag + .tum -> kd_tumtool -> kd_mesher    mesh from a trajectory only
```

Squeezing is optional: it makes Ouster bags small (see [Ingesting](INGESTING.md)).
The upper part is described step by step in the [quick start](QUICK_START.md).
The lower part needs only a bag and a TUM file: the trajectory can come from any
SLAM system, or be the ground truth.

### In pictures

Aielli, a medieval village in Abruzzo: an Ouster OS0 carried by hand, 28 minutes, 2.8 km.
Squeezed, the bag goes from 128.6 GB to 18.1 GB.

![squeezing: from a data center to a pen drive](figures/squeeze.svg)

| | the village | detail, from above |
|---|---|---|
| `kd_slam` | ![](figures/aielli_slam.jpg) | ![](figures/aielli_slam_detail.jpg) |
| `kd_bundler` | ![](figures/aielli_ba.jpg) | ![](figures/aielli_ba_detail.jpg) |

After the bundler the double walls are gone. Then `kd_tumtool -m 1` tells where the scans disagree
(green they agree, red they do not). When the map is good, the red is mostly what moved, and `-m 2` [removes it](#removing-what-moves):

| `kd_tumtool -m 1` | `kd_tumtool -m 2` |
|---|---|
| ![](figures/aielli_heat.jpg) | ![](figures/aielli_static.jpg) |

The colored ones are meshes, made with `kd_mesher`.

## Tools

| binary | purpose |
|---|---|
| `kd_confviz` | aliased as confviz: visual IDE for BOSS pipelines: load shared libs, browse and instantiate configurables, wire up processing graphs, edit parameters, save configs  |
| `kd_translator` | converts between formats (ouster udp dump/rosbag2/boss) and squeezes Ouster clouds, from a bag or a boss (see [Ingesting](INGESTING.md)) |
| `kd_converter` | optional, you most likely do not need it: precomputes the trees of a bag, for massive experiments on the same trees |
| `kd_slam` | run SLAM on any source, live included (see [Ingesting](INGESTING.md)); outputs map, keyframes, and TUM trajectory |
| `kd_bundler` | load a map, run bundle adjustment, write a refined map (and its cloud, with `-ply`) |
| `kd_tumtool` | check a TUM trajectory against the scans of its bag (see [below](#checking-a-trajectory)), or make a cloud with normals from the two (see [below](#cloud-and-mesh)) |
| `kd_mesher` | mesh from the cloud of `kd_bundler` or `kd_tumtool` (see [below](#cloud-and-mesh)) |
| `kd_map_replay` | replay keyframes through a map to extract a final TUM trajectory |
| `traj_compare` | compute ATE/RPE against a ground-truth TUM file |
| `devserver` | device server (ouster, cameras, gps), records raw dumps |
| `ouread`   | reader for ouster logs |

All binaries are on PATH after sourcing `kd_slam_setup.bash`.
Use `-h` to list command line parameters.

## Dynamic Loading
The system operates with dynamic loading of objects listed in a `dl.conf`. The tools crawl
from the current folder to /, looking for this file.
`kd_slam_setup.bash` installs a copy in your home, if not present; it is found only when you run
from a folder under your home. Elsewhere, put a `dl.conf` in that folder or above.

- the ROS layer (reading/writing rosbags) is `kd_slam2_ros/lib/libkd_io_rosbag.so`
- squeezed sequences (`.boss`) and live runs need `kd_devices/lib/libkd_io_ouster.so`
- the CUDA layer is loaded from `dl.conf` too: `kd_slam2/lib/libkd_slam_cuda_init.so` first,
  then the `*_cuda.so` modules (any other CUDA module goes after `cuda_init`)

A library that is not found is skipped with a warning: the same `dl.conf` serves CPU/CUDA and
ROS/no-ROS builds, and on those builds the warnings are expected.
If your `~/dl.conf` predates this release, delete it and source the setup script again.

## Config visualizer

`kd_confviz` (`confviz` alias after sourcing `kd_slam_setup.bash`)
is a visual IDE for the BOSS/srrg framework. It loads shared libraries at
runtime (listed in `dl.conf`), discovers all registered configurables, and lets
you compose processing pipelines graphically: instantiate modules, wire inputs
to outputs, set parameters, and save the result as a `.conf` file -- without
touching BOSS JSON by hand. Don't do that.
The configs in `kd_slam2/configs/` were built with
it and can be opened and modified from it.
After sourcing the setup script, launch it with:

```bash
confviz -c $KD_SLAM_CONFIGS/kd_slam_os1-64_vbr.conf
```

## Checking a trajectory

`kd_tumtool` takes a bag and a TUM trajectory, and tells how well they agree. No ground truth needed.

```bash
kd_tumtool -c $KD_SLAM_CONFIGS/kd_tumtool_<sensor>.conf -r $KD_SLAM_CONFIGS/r_squeeze.conf \
           -i <bag> -it <trajectory>.tum -or <output>.rel -m 0
```

It takes a keyframe every `odom_range` meters, and pairs it with the next one (odom) and with
the older ones closer than `loop_range`, once the trajectory has left that range and come back (loop).
Each pair is registered starting from the trajectory, and the result is verified by reprojecting
one scan on the other. At the end it prints how far the trajectory is from the verified pairs:

```
relations 2075  OK 1476  NoOverlap 291  NoConvergence 13  Underdetermined 295
input vs scans, OK only: median / p90 / max
odom 368  t[m] 0.028 / 0.052 / 0.094  r[deg] 0.247 / 0.573 / 2.681
loop 1108  t[m] 0.033 / 0.097 / 0.171  r[deg] 0.299 / 1.370 / 4.488
worst t
  0.171 m  2.481 deg  126->111  ts 2979.178 2952.281
  ...
```

`126->111` are the two keyframes, `ts` their timestamps. How to read it:
- one bad pair alone is usually a single bad pose
- the same keyframe in many bad pairs: that pose is wrong
- many bad loops in a row: a piece of the trajectory is displaced
- only the `OK` pairs count. The others are not errors: there the scans could not tell
- it compares close places only, so slow drift does not show up

The `.rel` file has one line per pair, and a header that explains the fields. With `dump_ply` 1 the pairs that fail the last checks are
written as ply, before (`_in`) and after (`_est`) the registration; 2 writes them all, and they are many.

Tumtool configurations per sensor:

| sequences | config |
|---|---|
| VBR handheld | `kd_tumtool_os0-2048.conf` |
| Newer College | `kd_tumtool_os0-1024_nc.conf` |
| any other OS0 with 1024 columns | `kd_tumtool_os0-1024.conf` |
| VBR drive (campus, ciampino) | `kd_tumtool_os1-64.conf` |
| KITTI | `kd_tumtool_hdl-64.conf` |

The `_nc` one differs only in `vertical_angle_offset_deg` (-0.125), as in `kd_slam_os0-1024_nc.conf`.
For another lidar, `elevation_min` and `elevation_max` must cover its field of view, `cols` is the number of columns of the scan, and a row
should not be finer than the spacing of its beams.

### The logic

We did it with our matcher. If you want, use another one: the logic is this.

1. take a keyframe every few meters along the trajectory
2. pair each one with the next, and with those nearby after the trajectory left and came back
3. register each pair, starting from the trajectory
4. reproject one scan on the other: if they disagree, throw the pair away
5. what is left is the reference: compare the trajectory to it

Watch out for the skew. A scan taken in motion is distorted, and with a rigid matcher the
distortion ends up in the relation. Deskew, or use a matcher that does it (ours is CT-ICP).
And check which instant of the scan the pose refers to: at 7 m/s, half a scan at 20 Hz
is 17 cm, and on a road driven in the two directions it counts twice.

## Cloud and mesh

The mesher takes a cloud of points with normals. The best one is that of the bundler:
one point per leaf, and with a `_mop` config most of the dynamics are already gone.

```bash
kd_bundler ... -ply map.ply
kd_mesher  -c $KD_SLAM_CONFIGS/kd_mesher_preview.conf -i map.ply -o mesh.ply
```

If you have only a trajectory, make the cloud from the bag:

```bash
kd_tumtool -c $KD_SLAM_CONFIGS/kd_tumtool_<sensor>.conf -r $KD_SLAM_CONFIGS/r_squeeze.conf \
           -i <bag> -it <trajectory>.tum -or cloud -m 2
kd_mesher  -c $KD_SLAM_CONFIGS/kd_mesher_preview.conf -i cloud_static.ply -o mesh.ply
```

The config is the one used to check the trajectory. `-m` tells what to write:

| `-m` | output | content |
|---|---|---|
| 1 | `cloud_heat.ply` | all the leaves: green if the other scans agree, red if they do not, gray if none could tell |
| 2 | `cloud_static.ply` | the same without the red ones, so without most of what moves |
| 3 | `cloud_raw.ply` | all the leaves, unchecked |


In the config: `odom_range` is the travel between two scans in meters (0 takes them all),
`deskew` 1 deskews with the velocity of the trajectory, `voxel_res` is the voxel size (0 = off),
`normal_angle` keeps apart the two sides of a thin wall in the same voxel, as in the mesher.
All the scans stay in RAM until the end.
`kd_mesher_preview.conf` is quick, `kd_mesher_mc.conf` is the finer one (marching cubes).
`kd_mesher_mc_drive.conf` is the same with larger cells (20 cm), for sparse scans taken from a car (VBR drive, KITTI).

## Removing what moves

`kd_tumtool -m 2`, as above. It is done once the trajectory is final, so every scan can be judged by those before and after it.
Red is what the other scans see through (`-m 1`, left), and what goes away (`-m 2`, right):

| `-m 1` | `-m 2` |
|---|---|
| ![](figures/aielli_heat_detail1.jpg) | ![](figures/aielli_static_detail1.jpg) |
| ![](figures/aielli_heat_detail2.jpg) | ![](figures/aielli_static_detail2.jpg) |

A leaf goes away when the other scans see through it. Who stands still stays, and fences may lose some pieces.
The poses must be good: if they are not, the walls contradict each other too.
Look at the `-m 1` first.

Within one pass a scan is checked only against the previous and the next one. If the trajectory comes back,
also against the older ones within `loop_range`: more passes, more witnesses.

## Viewer


Pass `-g` to `kd_slam` or `kd_bundler` to open the 3D viewer.
Data starts paused; press **Space** to begin.

| key | action |
|---|---|
| `Space` | pause / resume |
| `S` | toggle step mode (advance one frame at a time) |
| `F` | toggle follow-robot camera |
| `H` | toggle HUD overlay |
| `L` | toggle log overlay |
| `B` | *(bundler)* run rigid ICP bundle adjustment |
| `C` | *(bundler)* run CT-ICP bundle adjustment |
| `G` | *(bundler)* run cure -- experimental, see note below |

> **Note on cure (`G`):** the map repair pass is functional but still under
> development.  Use it for exploration, not for benchmarking.

## Web viewer

Pass `-web` to `kd_slam` or `kd_bundler` to start a web server on port 8080,
then open `http://<host>:8080` in a browser. It shows the HUD and the log.
Useful on headless or remote machines, where there is no GL.
