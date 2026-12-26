# Batch experiments

## Data layout

The scripts expect this folder structure under the dataset root
(default `$KD_SLAM_TEST/vbr`, override with `DATASET=`):

```
$KD_SLAM_TEST/
  vbr/
    bags/
      diag/          # raw ROS2 bag
      colosseo/
      ...
    gt_files/
      diag_gt.tum    # ground truth in TUM format
      colosseo_gt.tum
      ...
  kitti/
    dataset/
      sequences/
        00/  01/  ...   # standard KITTI layout (velodyne/, calib.txt, ...)
    gt_files/
      00_gt.tum
      ...
  results/           # output root; created automatically
```

VBR bags are distributed as ROS1 `.bag` chunks.  Before the first run,
merge and convert each sequence:

```bash
# requires: pip install rosbags
scripts/vbr_merge.sh diag     /path/to/vbr/diag_chunks/
scripts/vbr_merge.sh colosseo /path/to/vbr/colosseo_chunks/
# ... one call per sequence; output lands in $KD_SLAM_TEST/vbr/bags/<seq>/
```

Override `TOPICS` if your sensor uses different topic names
(default: `/ouster/points /ouster/imu`).

To make Ouster bags small, squeeze them (see [Ingesting](INGESTING.md)).

Optional: the trees of a sequence can be precomputed with
`kd_converter -c <slam config> -i bags/<seq> -o bags/<seq>_tree`.
If `bags/<seq>_tree` is there, `kd_runme.sh` uses it instead of the bag. The trees keep the
parameters they were built with: delete the folder if you change them.
If you run from trees, the points are dropped, hence the `_mop` configs won't work.

---

## Run

`kd_runme.sh` has no default config: pass `SLAM_CONF` (and `BUNDLE_CONF` for the `_ba` variants).

```bash
source ~/kd_slam_setup.bash
SEQUENCES="diag_train0 spagna_train0" \
SLAM_CONF=$KD_SLAM_CONFIGS/kd_slam_os0-1024.conf \
BUNDLE_CONF=$KD_SLAM_CONFIGS/kd_bundle_handheld.conf \
scripts/kd_runme.sh slam_cticp_ba run
scripts/kd_runme.sh slam_cticp_ba eval
```

`scripts/run_all.sh` runs slam, bundle and eval on Newer College, KITTI, VBR handheld and VBR drive,
one block per dataset with its configs (see the table in the [quick start](QUICK_START.md);
KITTI uses `kd_slam_hdl-64_rect.conf` with `kd_bundle_drive.conf`).
`MOP=_mop` switches to the mop configs, `CPU=_cpu` to the CPU ones; comment out the blocks you don't need.
`HEAT=1` adds the `heat` phase: where there is a ground truth, `kd_tumtool -m 1` and `kd_mesher` make a mesh
colored by how much the scans contradict each other, for our trajectory and for the ground truth
(`results/<dataset>/heat/slam_cticp_ba/<seq>_{kd,gt}_mesh.ply`).

KITTI needs a one-time dataset prep: `scripts/kitti2standard.sh`.

See `scripts/kd_runme.sh` for the full variant and phase list.
