# Changelog

## v2.5 "No ROS for the Wicked" -- 2026-10-31
### Algo
- Gravity factor: gravity prior in the SLAM state and in BA (use_gravity, default on);
  gravity chi2 can trigger PGO ("live gravity")
- IMU: filter hidden in the gyro estimator, dumps biases; moving-start initialization
- Voxelizer sliver filter: first scan skipped and excluded from the average scan duration
  (stale point stamps on the first VBR scan poisoned the average and dropped all scans)
- Tree: fixed unterminated construction on empty leaves
- Tree: pruning now actually applies its parameters
- Bundler: each factor is inserted only once
- Factors: information matrices with NaN or negative eigenvalues are replaced by identity
  (with a warning) instead of corrupting the optimization
- reset logic reworked
- stats: coverage and number of fixed leaves
- Tree CPU: improved node storage trimming in prune (the CPU path now runs under 1 GB)
- Descriptor: missing slots of shallow trees are zero padded.
- SLAM: the forced odometry factor uses the motion model prior (passed to the aligner during the rematch)
- Odometry motion model: tested; sigma_t/sigma_r used when the odometry carries no covariance

### 2D path (experimental)
- revived: SLAM and bundle run on the KUKA hall 7 log and the Hokuyo diag logs; config kd_slam2d.conf
- rosbag2 reader: sensor_msgs/LaserScan support

### Viewer / UI
- event system cleaned up (events are immutable, no dual mechanism with the queue)
- remote web client for log and stats; bundler in the web too; imgui removed
- shaders statically compiled in the viewer
- bundler viewer: `-g` (`-V` removed)
- kd_live removed: live runs are kd_slam with a *_live.conf

### Devices (kd_ouster -> kd_devices)
- unified device interface and loggers; coherent recording format
- package renamed kd_devices; sources split in core/ cam/ gps/ ouster/ kd_bridge/ apps/
- DeviceBase is a srrg2 Configurable: device parameters are PARAMs, set then open
- raw dumps: <ts>_<name>.dat (payloads) + .ts (host_ts channel offset size) + .json (device config,
  ouster metadata verbatim); written by PacketLogger (single writer thread, bounded drop queue)
- devserver: one binary for all devices, reads a config (DevServer + devices), one session and web
  page per server; replaces camserver, gpsserver, ouserver
- DeviceFile: replays a dump as a device (as fast as possible)
- OusterSensor: read layer only (metadata + raw udp); sets udp_dest (auto) and lidar_mode via http
- OusterParser: decoder from the old OusterLidar; organized clouds with all fields, both clocks, kd-free
- OusterMessageReader (libkd_io_ouster): owns one device (live or file) and a parser;
  live drops when the queue is full, replay blocks
- ouread: debug tool, decodes a dump or a live sensor
- removed: OusterLidar, dbuffer, OusterJsonLogger, nmea_logger
- new: the squeezer converts an Ouster bag into a compact format that loses nothing KD uses,
  with each point stored in 32 bits, and the unsqueezer replays it as a regular source
- unsqueeze replay: optional range noise (noise_sigma, noise_seed); no-returns counted as empty,
  printed with verbose
- libkd_io_ouster has no ROS dependency

### Infrastructure
- generic TQueue_ replaces the frame, message and event queues
- kd_net: fixed doubled blank line in requests with a body (POSTs were broken)
- scripts/kd_runme.sh

### Build
- requires pulling srrg2_core again (fixed BOSS indexed BLOBs)

### Eval (kd_eval_tools)
- reports both ATE_VBR (the VBR leaderboard metric, sqrt of mean error) and ATE_RMSE
- fixed GT lookup: poses were taken from the next GT stamp instead of interpolated
  (inflated all NC numbers)
- bugfix in trajectory compare

### Configs
- configs harmonized and cleaned; CPU variants generated (make_cpu_confs.sh)
- handheld: single 1024 config for VBR, NC and FusionPortableV2 (IMU topic added)
- drive: gravity on, info 1000
- dl.conf: kd_devices/lib/libkd_io_ouster.so
- new *_squeeze.conf (drive os1-64, handheld os0-1024) and *_live.conf
- trees must be recomputed (tree construction and pruning changed); the shared Google folder now has
  full clouds: squeezed sequences of VBR, NC and FusionPortable are small enough

### Docs
- README split into docs/: Build, Quick start, Ingesting the data, Quick guide, Batch experiments
- quick start runs on squeezed sequences, no ROS
- Ingesting the data: KD messages and their sources (live, boss, squeeze, bag)

## v2.4 -- 2026-10-06
### Algo
- Loop closure: when a match is found all canonizations of the match are tested, not just the best one
  and and there is a second stage of consensus.
  Results differ from v2.3 (more loops closed).
- Tree Loading: added the vertical angle offset correction for kitti HDL-64, before voxelization. 0.205 deg as suggested in KISS-ICP. Performances on kitti substantially improved.
- Motion Model: onOriginReset is the single reset method when a new reference is chosen (reloc, new kd or loop).
- Voxelizer: enabled only when res is >0
- TreeLoader: added event for profiling
- TreeCPU_: Tree_CPUfromCPU_ copies all the fields.
- kd_ouster: new package for direct coupling with ouster lidars, and to record/play the raw datastream
	
### Build:
- all packages that have no ros dep are now plain CMake. srrg_make modules no loonger needed.
- a ros free build requires just colcon.
- ros parts confined in the _ros packages and loaded at runtime if compiled.
- binaries are in bin/ (no ros2 run)
- requires sync of srrg2_packages that  switched to plain CMake too


### Configs
- updated parameters. you need to recompute the trees now

## v2.3 -- 2026-09-18
### Algo
- Removed legacy stuff (imu full filter, gravity prior, localizer, useless tests)
- FlatLeafPolicy: added check for flatness on all eigenvalues
- Voxelizer: now uses flat structures, 3x speedup
- TreeLoader: enabled parallel tree construction.
	
## v2.2 -- 2026-07-16

### Algo
- Further separation of CPU and CUDA layers: now the cuda libraries override the compute conversion functions
on load, via explicit function pointers
- CMake auto-detects CUDA toolkit; HAVE_CUDA defaults ON but silently falls
  back to OFF if toolkit not found.
  __CUDACC__ replaces HAVE_CUDA as the C++ preprocessor guard in headers.
  HAVE_CUDA flag become local, and disappeared from the CPU path
- Tree_copyTo dispatch cleaned up: CPU-to-CPU constructor calls Tree_copyTo_
  directly; base-type constructor delegates through function pointer
- Apps are cuda agnostic, and attempt to load the cuda .so. If not found only the CPU types will be available.
  The .so should be in the LD_LIBRARY_PATH


### Build / infrastructure
- Docker: uses now a stratified build (base->srrg->cpu->cuda).
  CPU deployments stop at the CPU layer, GPU continue to the next stage.
  Colcon does not handle that for now.

	
## v2.1 -- 2026-07-09

### Algo
- ZeroVelMotionModel: new base class for the motion model hierarchy (zero-velocity prior)
- 2-step loop closure validation: ICP floating->match_kf, then ICP kf->match_kf
- Loop factors added based on inliers only (significantly improves CT-ICP results)
- Preliminary cure pass (map repair, experimental)
- Bug fix in map load (srrg2 solver: _last_graph_id + addFactor)
- Class decoupling: map_owner->optimizer_proc->bundler_proc->bundler and map_owner->tracker->optimizer->slam

### Config
- New proc chain entries for decoupled architecture
- Cure configuration added
- 2-step loop validation parameters
- Inlier-only factor policy

### Build / infrastructure
- kd_slam_setup.bash: single-file environment setup (KD_SLAM_* vars, PATH, dl.conf)
- make_cpu_confs.sh: generate CPU configs from CUDA ones
- README: Quick Guide added (tools, viewer controls, 6-step pipeline)
- kd_runme.sh, run_all.sh: hardcoded paths replaced with KD_SLAM_* env vars
- Docker: multi-stage Dockerfile (base/srrg/cpu/cuda targets), single build.sh, run.sh for interactive sessions
- Docker: kd_slam_setup.bash auto-sourced on startup, /data mount for datasets
- Docker: CUDA image requires host driver >= 560 and nvidia-container-toolkit
