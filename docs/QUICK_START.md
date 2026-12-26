# Quick start

Squeezed sequences (`.boss`) need **no** ~~ROS~~ layer; rosbags and tree bags do.

**1. Set up the environment**

Copy the setup file to your home directory and edit the two variables at the top:

```bash
cp /path/to/kd_slam2/scripts/kd_slam_setup.bash ~/kd_slam_setup.bash
# edit KD_SLAM_ROS_WORKSPACE and KD_SLAM_TEST at the top of ~/kd_slam_setup.bash
source ~/kd_slam_setup.bash
# optionally add to ~/.bashrc if you use kd_slam regularly
```


**2. Download a test sequence**

Squeezed sequences are available here: https://drive.google.com/drive/folders/1LgFxgOsP95HbQVAJUiexE2pzaCtMVfzA?usp=drive_link
- VBR `diag_train0`, `campus_train0` -> unpack in `$KD_SLAM_TEST/vbr/`
- Newer College `cloister`, `math_hard`, `mine_hard`, `park`, `quad_hard`, `stairs` -> unpack in `$KD_SLAM_TEST/nc/`
- FusionPortable `vehicle_multilayer00`, `ugv_parking00` -> unpack in `$KD_SLAM_TEST/fp/`

```bash
tar -I zstd -xf <seq>.tar.zst -C $KD_SLAM_TEST/<dataset>/   # <dataset>: vbr, nc, fp
```
This gives `bags/<seq>.boss` (+ `bags/<seq>.boss.d/`) and `gt_files/<seq>_gt.tum`.

**3. Prepare the configs**
The default configs use CUDA ICP/CT-ICP types. If you want to run the pipeline on CPU, generate
the CPU variants with:

```bash
$KD_SLAM_CONFIGS/make_cpu_confs.sh
```
This produces `*_cpu.conf` copies with `ICPCPU3D`/`CTICPCPU3D` in place of the CUDA types.
Alternatively you can load the pipeline with confviz and rewire the types.

The cpu modules might sometimes have one more parameter w.r.t. their CUDA counterpart: the `num_threads`. Tweak this for max performances.
On an Intel Apollo Lake (4 cores) KD runs online with `tree_parallel_level = 1` in the TreeGenerator and `num_threads = 2` in CT-ICP.
Set them with `confviz -c <config_file>`.


**4. Run SLAM**

For example, `cloister` from Newer College:

```bash
cd $KD_SLAM_TEST
ln -s $KD_SLAM_CONFIGS configs    # only the first time
kd_slam -c configs/kd_slam_os0-1024_mop_nc.conf -i nc/bags/cloister.boss -g -om cloister_slam.boss -os cloister_slam.kf
```

Press Space to start. While it runs you should see this:

![kd_slam on cloister](figures/cloister_slam.jpg)

The red dots are the keyframes, the colored points the current scan, in grey the map.

The general form, with all the outputs:

```bash
kd_slam \
    -c $KD_SLAM_CONFIGS/kd_slam_os0-1024.conf \
    -r $KD_SLAM_CONFIGS/r_squeeze.conf \
    -i $KD_SLAM_TEST/<dataset>/bags/<seq>.boss \
    -om $KD_SLAM_TEST/results/<seq>/<seq>_cticp \
    -os $KD_SLAM_TEST/results/<seq>/<seq>_cticp.kf \
    -ot $KD_SLAM_TEST/results/<seq>/<seq>_cticp.tum \
    -g
```
`-r r_squeeze.conf` reads the squeezed sequence (see [Ingesting the data](INGESTING.md)).
One config per sensor setup, each with a `_mop` variant (dynamics removal):

| sequences | config | with mop |
|---|---|---|
| VBR handheld (`diag_train0`) | `kd_slam_os0-1024.conf` | `kd_slam_os0-1024_mop.conf` |
| Newer College | `kd_slam_os0-1024_nc.conf` | `kd_slam_os0-1024_mop_nc.conf` |
| VBR drive (`campus_train0`, campus, ciampino) | `kd_slam_os1-64_vbr.conf` | `kd_slam_os1-64_mop_vbr.conf` |
| FusionPortable | `kd_slam_os0-1024.conf` | `kd_slam_os1-128_mop.conf` |

`_nc` is the VBR handheld config plus the vertical angle offset of the Newer College OS0.
`os1-128_mop` is `os0-1024_mop` with the field of view and range image parameters of the OS1-128.
`-g` opens the viewer (press Space to start); drop it to run headless, add `-web` for HUD and log in a browser.
Outputs: `-om` the map, `-os` the keyframes (`.kf`), `-ot` the trajectory (`.tum`). The files are named exactly as you write them.
Keep the `.kf`: with the map after the bundle adjustment, it gives the final trajectory (step 6).

**5. Run bundle adjustment**

On the `cloister` of the example:

```bash
kd_bundler -c configs/kd_bundle_handheld.conf -im cloister_slam.boss -om cloister_ba.boss -g
```

In the viewer press `B` a few times, until the map stops moving, then `C`. The map is saved when you close the window, or with `M`.

![kd_bundler on cloister](figures/cloister_ba.jpg)

The yellow lines are the pairs of keyframes that see the same surfaces: the bundler aligns them all together.

The general form:

```bash
kd_bundler \
    -c $KD_SLAM_CONFIGS/kd_bundle_handheld.conf \
    -im $KD_SLAM_TEST/results/<seq>/<seq>_cticp \
    -om $KD_SLAM_TEST/results/<seq>/<seq>_cticp_ba \
    -g
```
Use `kd_bundle_drive.conf` for the VBR drive sequences.
With `-ply <file>.ply` the bundler also writes the map as PLY (one point per leaf, mean and normal, world frame): it is the input of the mesher (step 8).
`-g` opens the viewer: press `B` for a rigid bundle pass (a few times), then `C` for a CT-ICP pass. Add `-web` for HUD and log in a browser.

Headless: drop `-g`, run a rigid bundle (`-b`), then a CT-ICP bundle (`-cb`) on its output.
`-nr <n>` repeats the bundle n times (default 1; the batch scripts use 3 for the rigid one).

```bash
kd_bundler -c $KD_SLAM_CONFIGS/kd_bundle_handheld.conf \
    -im $KD_SLAM_TEST/results/<seq>/<seq>_cticp -om $KD_SLAM_TEST/results/<seq>/<seq>_cticp_rba -b
kd_bundler -c $KD_SLAM_CONFIGS/kd_bundle_handheld.conf \
    -im $KD_SLAM_TEST/results/<seq>/<seq>_cticp_rba -om $KD_SLAM_TEST/results/<seq>/<seq>_cticp_ba -cb \
    -ply $KD_SLAM_TEST/results/<seq>/<seq>_cticp_ba.ply
```

**6. Extract trajectory from the bundled map**

It takes the `.kf` of SLAM (step 4) and the map of the bundler (step 5). On the `cloister` of the example:

```bash
kd_map_replay -is cloister_slam.kf -im cloister_ba.boss -ot cloister_ba.tum
```

The general form:

```bash
kd_map_replay \
    -is $KD_SLAM_TEST/results/<seq>/<seq>_cticp.kf \
    -im $KD_SLAM_TEST/results/<seq>/<seq>_cticp_ba \
    -ot $KD_SLAM_TEST/results/<seq>/<seq>_cticp_ba.tum
```

**7a. Evaluate against the scans (relations)**

No ground truth needed: pairs of close scans are registered, and the trajectory is compared to them.

```bash
kd_tumtool \
    -c $KD_SLAM_CONFIGS/kd_tumtool_<sensor>.conf \
    -r $KD_SLAM_CONFIGS/r_squeeze.conf \
    -i $KD_SLAM_TEST/<dataset>/bags/<seq>.boss \
    -it $KD_SLAM_TEST/results/<seq>/<seq>_cticp_ba.tum \
    -or $KD_SLAM_TEST/results/<seq>/<seq>_cticp_ba.rel \
    -m 0
```

It ends with a summary: distance from the scans on consecutive keyframes and on loops, and the worst pairs.
It says if the places match when you come back, not how much the whole trajectory is bent: that is 7b.
`<sensor>` is `os0-2048` (VBR handheld), `os0-1024_nc` (Newer College), `os1-64` (VBR drive) or `hdl-64` (KITTI).
How to read it: [quick guide](QUICK_GUIDE.md#checking-a-trajectory).
Run it on the ground truth too: it is a trajectory like the others.

To see it on the map, `-m 1` makes the heat map: green where the scans agree, red where they do not.
On the `cloister` of the example, with the trajectory of step 6:

```bash
kd_tumtool -c configs/kd_tumtool_os0-1024_nc.conf -i nc/bags/cloister.boss -it cloister_ba.tum -or cloister_rel -m 1
kd_mesher -c configs/kd_mesher_mc.conf -i cloister_rel_heat.ply -o cloister_rel_heat_mesh.ply
```

Open the mesh in CloudCompare or MeshLab. All green, the map is good:

![heat map of cloister](figures/cloister_heat.jpg)

**7b. Evaluate against an external ground truth**

```bash
traj_compare \
    $KD_SLAM_TEST/<dataset>/gt_files/<seq>_gt.tum \
    $KD_SLAM_TEST/results/<seq>/<seq>_cticp_ba.tum \
    $KD_SLAM_TEST/results/eval/ \
    <ts_shift>
```

`ts_shift` [s] is added to the timestamps of the estimate (default 0). The VBR ground truth refers to the
middle of the scan: use -0.05 for the handheld sequences, -0.025 for the drive ones, 0 for the other datasets.

Reports 

 - `ATE_VBR [R, T]` -- mean error as used in the vbr benchmark
 - `ATE_RMSE [R, T]` -- root mean square error (classical, used in many papers)

For ATE use the `T` (translation) metric; `R` is unreliable on
 straight sequences due to the rotation null space along the travel axis.

**8. Mesh**

From the PLY of the bundler (step 5, `-ply`). With a `_mop` config most of the dynamics are already gone:

```bash
kd_mesher \
    -c $KD_SLAM_CONFIGS/kd_mesher_preview.conf \
    -i $KD_SLAM_TEST/results/<seq>/<seq>_cticp_ba.ply \
    -o $KD_SLAM_TEST/results/<seq>/<seq>_mesh.ply
```
`kd_mesher_preview.conf` is the quick one, `kd_mesher_mc.conf` the finer one,
`kd_mesher_mc_drive.conf` the finer one for sparse scans taken from a car (VBR drive, KITTI).

If all you have is a trajectory (the ground truth, another SLAM), make the cloud from the bag, and give it to the mesher:

```bash
kd_tumtool \
    -c $KD_SLAM_CONFIGS/kd_tumtool_<sensor>.conf \
    -r $KD_SLAM_CONFIGS/r_squeeze.conf \
    -i $KD_SLAM_TEST/<dataset>/bags/<seq>.boss \
    -it $KD_SLAM_TEST/results/<seq>/<seq>_cticp_ba.tum \
    -or $KD_SLAM_TEST/results/<seq>/<seq>_cloud \
    -m 2
```
The config is the same as in 7a. It writes `<seq>_cloud_static.ply`, without most of what moves; with `-m 3`
`<seq>_cloud_raw.ply`, with everything. See the [quick guide](QUICK_GUIDE.md#cloud-and-mesh).
