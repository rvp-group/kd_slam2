# Quick Guide

## Tools

| binary | purpose |
|---|---|
| `srrg2_config_visualizer` | aliased as confviz: visual IDE for BOSS pipelines: load shared libs, browse and instantiate configurables, wire up processing graphs, edit parameters, save configs  |
| `kd_translator` | converts between formats (ouster udp dump/rosbag2/boss) and squeezes Ouster clouds, from a bag or a boss (see [Ingesting](INGESTING.md)) |
| `kd_converter` | preprocess a raw bag into a tree bag (run once per sequence) |
| `kd_slam` | run SLAM on any source, live included (see [Ingesting](INGESTING.md)); outputs map, keyframes, and TUM trajectory |
| `kd_bundler` | load a map, run bundle adjustment, write a refined map |
| `kd_map_replay` | replay keyframes through a map to extract a final TUM trajectory |
| `traj_compare` | compute ATE/RPE against a ground-truth TUM file |
| `devserver` | device server (ouster, cameras, gps), records raw dumps |
| `ouread`   | reader for ouster logs |

All binaries are on PATH after sourcing `kd_slam_setup.bash`.
Use `-h` to list command line parameters.

## Dynamic Loading
The system operates with dynamic loading of objects listed in a `dl.conf`. The tools crawl
from the current folder to /, looking for this file. 
`kd_slam_setup.bash` installs a copy in your home, if not present.
 To use the ROS layer (reading/writing rosbags), `dl.conf` must list
 `kd_slam2_ros/lib/libkd_io_rosbag.so`. If your `~/dl.conf` predates v2.4, add that
 entry or delete the file and source the setup script again.
 Squeezed sequences (`.boss`) and live runs need `kd_devices/lib/libkd_io_ouster.so`; if your
 `~/dl.conf` predates v2.5, delete it and source the setup script again.

## Config visualizer

`srrg2_config_visualizer` (`confviz` alias after sourcing `kd_slam_setup.bash`)
is a visual IDE for the BOSS/srrg framework. It loads shared libraries at
runtime (listed in `dl.conf`), discovers all registered configurables, and lets
you compose processing pipelines graphically: instantiate modules, wire inputs
to outputs, set parameters, and save the result as a `.conf` file -- without
touching BOSS JSON by hand. Don't do that.
The configs in `kd_slam2/configs/` were built with
it and can be opened and modified from it.
After sourcing the setup script, launch it with:

```bash
confviz -c $KD_SLAM_CONFIGS/kd_slam_icp_drive.conf
```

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
