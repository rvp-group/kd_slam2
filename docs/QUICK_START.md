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
Outputs: `<prefix>_map.boss` (map), `<prefix>.kf` (keyframes), `<prefix>.tum` (trajectory).

**5. Run bundle adjustment**

```bash
kd_bundler \
    -c $KD_SLAM_CONFIGS/kd_bundle_handheld.conf \
    -im $KD_SLAM_TEST/results/<seq>/<seq>_cticp \
    -om $KD_SLAM_TEST/results/<seq>/<seq>_cticp_ba \
    -g
```
Use `kd_bundle_drive.conf` for the VBR drive sequences.
The bundler also writes the map as PLY (one point per leaf, mean and normal, world frame) to `<output map>.ply`.
`-g` opens the viewer: press `B` for a rigid bundle pass, then `C` for a CT-ICP pass. Add `-web` for HUD and log in a browser.

Headless: drop `-g`, run a rigid bundle (`-b`), then a CT-ICP bundle (`-cb`) on its output.
`-nr <n>` repeats the bundle n times (default 1; the batch scripts use 3 for the rigid one).

```bash
kd_bundler -c $KD_SLAM_CONFIGS/kd_bundle_handheld.conf \
    -im $KD_SLAM_TEST/results/<seq>/<seq>_cticp -om $KD_SLAM_TEST/results/<seq>/<seq>_cticp_rba -b
kd_bundler -c $KD_SLAM_CONFIGS/kd_bundle_handheld.conf \
    -im $KD_SLAM_TEST/results/<seq>/<seq>_cticp_rba -om $KD_SLAM_TEST/results/<seq>/<seq>_cticp_ba -cb
```

**6. Extract trajectory from the bundled map**

```bash
kd_map_replay \
    -is $KD_SLAM_TEST/results/<seq>/<seq>_cticp.kf \
    -im $KD_SLAM_TEST/results/<seq>/<seq>_cticp_ba \
    -ot $KD_SLAM_TEST/results/<seq>/<seq>_cticp_ba.tum
```

**7. Evaluate**

```bash
traj_compare \
    $KD_SLAM_TEST/<dataset>/gt_files/<seq>_gt.tum \
    $KD_SLAM_TEST/results/<seq>/<seq>_cticp_ba.tum \
    $KD_SLAM_TEST/results/eval/
```

Reports 

 - `ATE_VBR [R, T]` -- mean error as used in the vbr benchmark
 - `ATE_RMSE [R, T]` -- root mean square error (classical, used in many papers)

For ATE use the `T` (translation) metric; `R` is unreliable on
 straight sequences due to the rotation null space along the travel axis.
