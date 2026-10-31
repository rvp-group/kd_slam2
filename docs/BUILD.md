# Build

## Build (native, ROS2 Jazzy -- recommended)

**System dependencies**

```bash
sudo apt install libeigen3-dev libopencv-dev libsuitesparse-dev \
            libglfw3-dev libgl-dev freeglut3-dev \
            libx11-dev libxrandr-dev libxinerama-dev libxcursor-dev libxi-dev \
            liblz4-dev libzstd-dev libqglviewer-dev-qt5 python3-vcstool \
            python3-colcon-common-extensions \
            ros-jazzy-rosbag2-cpp \
            ros-jazzy-sensor-msgs \
            ros-jazzy-tf2 \
            ros-jazzy-tf2-msgs \
            ros-jazzy-pcl-conversions \
            ros-jazzy-pcl-ros \
            ros-jazzy-cv-bridge \
            ros-jazzy-image-transport \
            ros-jazzy-nav-msgs \
            ros-jazzy-std-msgs \
            ros-jazzy-rosbag2-transport \
            ros-jazzy-rosbag2-storage \
            ros-jazzy-rcl-interfaces 
```

**Workspace setup**

```bash
mkdir -p ~/ws/src
cd ~/ws/src
git clone https://github.com/rvp-group/kd_slam2
./kd_slam2/scripts/srrg_pull.sh
```

**Build (Native)**

```bash
cd ~/ws
source /opt/ros/jazzy/setup.bash
colcon build --cmake-args -DHAVE_CUDA=OFF
```

Set `-DHAVE_CUDA=ON` for CUDA support.

**Upgrading an existing workspace**

`srrg_pull.sh` is for a fresh workspace. To upgrade, pull all repos (v2.5 needs the new srrg2_core) and rebuild:

```bash
cd ~/ws/src && vcs pull
```


---

## Build (native, no ros)

**System dependencies (no ros)**

```bash
sudo apt install libeigen3-dev libopencv-dev libsuitesparse-dev \
            libglfw3-dev libgl-dev freeglut3-dev \
            libx11-dev libxrandr-dev libxinerama-dev libxcursor-dev libxi-dev \
            liblz4-dev libzstd-dev libqglviewer-dev-qt5 \
            vcstool colcon
```

**Workspace setup (no ros)**

```bash
mkdir -p ~/ws/src
cd ~/ws/src
git clone https://github.com/rvp-group/kd_slam2
./kd_slam2/scripts/srrg_pull.sh
```

**Build (Native, no ros)**

```bash
cd ~/ws
colcon build \
 --packages-skip kd_slam2_msgs srrg2_core_msgs \
   kd_slam2_ros srrg2_core_ros \
 --cmake-args -DHAVE_CUDA=OFF
```

Set `-DHAVE_CUDA=ON` for CUDA support.


---

## Build (Docker)

```bash
docker/build.sh --srrg   # shared base (build once)
docker/build.sh          # CPU image
docker/build.sh --cuda   # CUDA image
```

All images are based on `nvidia/cuda:12.6.0-devel-ubuntu24.04`.
The `--srrg` stage builds the shared srrg dependencies and is cached; rebuild
it only when `docker/repos.yml` changes, or when the srrg repos change (v2.5 needs the new srrg2_core):

```bash
docker/build.sh --srrg --no-cache
```
The CPU image runs on any x86 machine.
The CUDA image requires the NVIDIA Container Toolkit on the host.
On docker the gui will be slower due to the lack of hardware acceleration.

**Run**

```bash
docker/run.sh          # CPU
docker/run.sh --cuda   # CUDA
```

Your data (`$KD_SLAM_TEST`) is mounted as `/data` inside the container.
Results written to `/data` land back on the host.
`kd_slam_setup.bash` is sourced automatically on startup.

The CUDA variant requires the NVIDIA Container Toolkit on the host (once per host):

```bash
sudo apt install nvidia-container-toolkit
sudo nvidia-ctk runtime configure --runtime=docker
sudo systemctl restart docker
```
