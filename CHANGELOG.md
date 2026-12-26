# Changelog

## v2.7 "quinto quarto" (offal)
What is left of the beast once the noble cuts are sold. In Rome it is the best part.

- self contained: no srrg2, one clone and one build
- from a trajectory to a mesh
- a tool that checks any trajectory against its own scans, no ground truth needed

### Packages
- self contained: srrg2_core and srrg2_solver are not needed any longer.
  The parts in use are now in this repo: kd_core (boss, properties, configurables,
  geometry) and kd_solver (factor graph, solver). One clone, one build
- class names, namespaces and include paths are unchanged: configs still load,
  unless they name a class that did not make it (LM, LDL, ...)
- kd_confviz: the config visualizer, moved here from srrg2_config_visualizer.
  The Run/Kill menu is gone (it worked on the old srrg messages only)
- docker: no srrg stage, fewer packages
- upgrading: remove the srrg2 packages from the workspace, delete build, install and
  your old ~/dl.conf, source kd_slam_setup.bash, rebuild (see docs/BUILD.md)

### Map
- the map IS the srrg2 factor graph: Map_::Frame is the pose variable,
  Map_::PGOFactor the pgo factor, the multiview factors are solver factors;
  frames() and kdFactors() are shallow views
- FramePayload (tree, points, imu, odometry, stamps) replaces FrameTree_,
  FrameGraph, FrameBase and FactorBase
- ids: frames in [0, MAX_FRAMES) by addFrame, everything else above,
  assigned from the graph (max id + 1), no counters
- one visitor (Dijkstra over frames and pgo factors, two lambdas), used by
  covariance propagation and bundle pruning

### Map I/O
- the map format on disk changed: one .boss (+ .d with the tree blobs),
  Map_::read / Map_::write, every object serializes itself;
  v2.6 maps are not loadable
- fixes in kd_solver (graph id counter, serialization level -1) and boss
  (_write id reset, createInstance waits only on placeholders)

### Parameters
- the Params snapshot structs are gone: each parameter is read with
  constValue() where it is used, live changes take effect immediately

### ROS2
- kd_slam_ros: live node, Ros2LiveMessageReader (r_rossub_{kitti,nc,vbr}.conf), publisher
- Ros2MessagePublisher: play any source (squeezed bags too) to ROS topics
- the srrg2 ROS bridge is gone from dl.conf: rclcpp is initialized by who needs it

### Tools
- kd_tumtool: give it a bag and a TUM trajectory (yours, the ground truth, another SLAM),
  it checks the trajectory against the scans. Neighbouring keyframes and loops are registered
  pairwise, each match is verified by reprojection, and a summary tells how far the
  trajectory is from the scans, and where it is worst. odom_range is the travel between two
  keyframes, loop_range the max distance of a loop. It looks at close pairs only:
  slow drift does not show up
- kd_tumtool also writes the map of a trajectory, a cloud with normals, optionally voxelized (voxel_res):
  -m 1 colored by how much the scans contradict each other, -m 2 without what moves, -m 3 as it is
- it chooses the scans by the trajectory first, and builds only the trees it needs;
  one config per sensor: kd_tumtool_{os0-1024,os0-1024_nc,os0-2048,os1-64,hdl-64}.conf
- kd_mesher: mesh from that cloud. The mode is chosen in the config:
  preview (supports straight from the tree, in seconds), mc (TSDF + marching cubes), fan (leaves)

### Viewer / output
- viewer collapsed onto the frame collector; PLY writer out of the main track

### Removed
- IMU-ESKF, along with the imu parameters (ignored in old configs)

### Determinism
- bit-identical run to run (SLAM and BA)

### Fixes
- logSO3 / dlogSO3: stable up to 180 deg. Below 90 deg nothing changes
- tree loader: topic, stamp and offset of the scans get to the frames again
- tree loader: with no generator it emits the scans without the tree

## v2.6.2
### Scripts
- kd_runme.sh: no default configs, SLAM_CONF (and BUNDLE_CONF for the _ba variants) must be set
- run_all.sh: one block per dataset (NC, KITTI, VBR handheld, VBR drive) with explicit configs;
  MOP=_mop / CPU=_cpu switch the config variants
### Apps
- kd_bundler: rounds flag renamed from -r to -nr (-r is the reader in kd_slam)
### Docs
- quick start, quick guide, ingesting, batch experiments: config names updated to the v2.6 set,
  config table per dataset, bundler PLY output and -nr

## v2.6.1
Added report

## v2.6
### Algo
- Two-level gating: a match enters the graph only if it passes
  (1) the alignment thresholds (loop or relocalize), then
  (2) the factor thresholds of its own factor type.
  - loop: spatial -> descriptor -> descriptor consensus -> ICP floating
    -> loop thresholds -> ICP keyframe -> loop factor thresholds
    -> ICP consensus
  - relocalize: same two levels (relocalize, then factor thresholds)
  - odometry factors: always added (for now), evaluated with the
    factor thresholds
- Decision metrics, from the ICP stats:
  - overlap  = fixed inliers / min(#leaves moving, #leaves fixed)
  - coverage = fixed inliers / union of the two leaf sets
  - nscore: normalized score in [0,1] (needs an inlier-only ICP round)
  - degeneracy: lambda_min(H_tt)/inliers and rotational lambda ratio
  each gate has its own inliers / nscore / overlap / coverage thresholds
  (0 = off)
- Covariance propagation: from the current keyframe along the
  best-conditioned path in the graph (edge cost 1/lambda_min(H_t)),
  not the shortest one in hops
- Mop (dynamics removal): range image see-through on the floating frames
  before they enter the keyframe trees; rebuilds the trees, so it runs
  only from clouds (not from pre-built trees); local map reloading,
  parallel
- Telemetry: per-candidate stats (chi2, score, nscore, overlap, coverage,
  inliers, degeneracy, fail reason) for loops and relocalization

### Map I/O
- maps are saved and loaded through Boss only, never through ROS: the
  bundler no longer needs the ROS packages to read a map
- requires pulling srrg2_core again (BLOB paths are stored relative to the
  output file, so a map can be loaded from any directory)

### Determinism
- two race conditions fixed: in the mop, and on symbols/points removed
  (the CPU tree no longer owns the points)
- parameters read across threads with constValue() (value() marked them
  as changed and triggered a syncParams race)
- the CPU path gives bit-identical results on the same machine and across
  machines with the same architecture

### Eval (kd_eval_tools)
- ATE_RMSE reported next to ATE_VBR (the benchmark formula)
- relation errors: REL_ODOM and REL_LOOP (RMSE, MAX, VBR)
- estimate stamps can be shifted (ev_ts_shift, traj_intcompare 4th arg)

### Viewer
- kd_bundler writes the map as PLY (one point per leaf, mean and normal,
  world frame) to <map>.ply

### Ingest
- ingest layer decoupled: reader configs (r_ouster, r_boss, r_squeeze, r_bag) passed with `kd_slam -r`;
  the pipeline config is the same whatever the source

### Build
- CUDA libraries loaded through dl.conf (libkd_slam_cuda_init.so first), no explicit dlopen;
  a missing library is skipped with a warning

### Configs
- parameters and thresholds refactored: old configs are NOT compatible
- one config per sensor setup, with and without mop:
  - os0-1024: NC, VBR handheld (OS0-2048), Aielli, and FusionPortable
    (OS1-128) without mop
  - os0-1024_nc: same, plus the vertical angle offset (-0.125 deg)
  - os1-128_mop: same as os0-1024_mop, except the mop vertical field of
    view (+-22.5 deg)
  - os1-64_vbr: VBR drive
  - hdl-64_rect: KITTI
  - 2D
  Loop and relocalize thresholds differ between mop and nomop: the mop
  rebuilds the tree, so the support changes
- CT-ICP is the default odometry
- bundles: drive / handheld / 2D
- new code defaults taken from the configs
- *_squeeze.conf, *_live.conf and *_dump.conf removed
- the producer is named `preproc` by default, set with `-L`; old configs must rename their `loader`
  to `preproc` (the shipped configs are updated)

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
