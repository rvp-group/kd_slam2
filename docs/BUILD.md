# Build

## Build (native, ROS2 Jazzy -- recommended)

**System dependencies**

```bash
sudo apt install libeigen3-dev libsuitesparse-dev libglfw3-dev libgl-dev \
            liblz4-dev libzstd-dev xxd \
            python3-colcon-common-extensions \
            ros-jazzy-rosbag2-cpp \
            ros-jazzy-sensor-msgs \
            ros-jazzy-tf2 \
            ros-jazzy-tf2-msgs \
            ros-jazzy-nav-msgs \
            ros-jazzy-std-msgs \
            ros-jazzy-rosbag2-transport \
            ros-jazzy-rosbag2-storage
```

**Workspace setup**

```bash
mkdir -p ~/ws/src
cd ~/ws/src
git clone https://github.com/rvp-group/kd_slam2
```

**Build (Native)**

```bash
cd ~/ws
source /opt/ros/jazzy/setup.bash
colcon build --cmake-args -DHAVE_CUDA=OFF
```

Set `-DHAVE_CUDA=ON` for CUDA support.

**Upgrading an existing workspace**

```bash
cd ~/ws/src/kd_slam2 && git pull
```

From v2.7 kd_slam2 is self contained: the srrg2 packages are not needed any longer.
Coming from an older version: remove them from `~/ws/src`, delete `build` and `install`,
delete your old `~/dl.conf` and source `kd_slam_setup.bash` again (it copies the new one), then rebuild.


---

## Build (native, no ros)

**System dependencies (no ros)**

```bash
sudo apt install libeigen3-dev libsuitesparse-dev libglfw3-dev libgl-dev \
            liblz4-dev libzstd-dev xxd colcon
```

**Workspace setup (no ros)**

```bash
mkdir -p ~/ws/src
cd ~/ws/src
git clone https://github.com/rvp-group/kd_slam2
```

**Build (Native, no ros)**

```bash
cd ~/ws
colcon build \
 --packages-skip kd_slam2_msgs kd_slam2_ros \
 --cmake-args -DHAVE_CUDA=OFF
```

Set `-DHAVE_CUDA=ON` for CUDA support.


---

## Build (Docker)

```bash
docker/build.sh          # CPU image
docker/build.sh --cuda   # CUDA image
```

All images are based on `nvidia/cuda:12.6.0-devel-ubuntu24.04`.
The images clone kd_slam2 from GitHub, and docker caches the clone. To pick up a new version:

```bash
docker/build.sh --no-cache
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
