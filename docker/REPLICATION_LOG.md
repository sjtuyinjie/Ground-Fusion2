---
venue: IROS
year: 2025
repo: sjtuyinjie__Ground-Fusion2
url: https://github.com/sjtuyinjie/Ground-Fusion2
commit: aa1c8dc
paper: "Towards Robust Sensor-Fusion Ground SLAM: A Comprehensive Benchmark and A Resilient Framework"
languages: C++, C, Python
ros: ROS 1 Noetic
upstream_docker: "Dockerfile works after two changes outside the code: the ROS mirror in China timed out once from our network and was replaced by packages.ros.org, and the README's wget line for the third-party archive saves a web page, so the direct Google Drive address is used"
replication_files: docker/build_upstream.sh, docker/Dockerfile.demo, docker/run_demo.sh, docker/make_config.py, docker/degrade.py, docker/evaluate.py, docker/verdict.py, docker/run_mesh.sh, docker/run_lio_only.sh, docker/blank_camera.py
base_image: "groundfusion2:latest (the authors' Dockerfile, ROS Noetic)"
gpu_required: "no"
data: "M2DGR-plus anomaly (1.5 GB, the copy of our Ground-Fusion replication) and a LiDAR-IMU bag of M2DGR street_08; the M3DGR sequences of the paper could not be downloaded with a script (403) or without an app"
demo: plays the anomaly bag through the released run_m2dgrp.launch (LIO, VIO and switching), undisturbed and with disturbed LiDAR scans, 3 runs each, and computes the ATE of the fused output, the LIO and the VIO
run_command: ./docker/build_upstream.sh && docker build -f docker/Dockerfile.demo -t ground-fusion2:demo docker && docker run --rm -v <data>:/data:ro ground-fusion2:demo
result: partial
result_detail: "No sequence of the paper (M3DGR) could be obtained, so its tables are not checked. M2DGR-plus anomaly, 3 runs each: undisturbed fused ATE 0.025 m (equal to the LIO, VIO 0.101); 0.5 m noise on the LiDAR for 10 s is not detected and fused and LIO both reach 19.2 m; with a 20 degree LiDAR view the switch works, 0.158 against 0.334 m for the LIO; the LIO gives no useful output with 15 Hz images; criterion fixed before the runs: FAIL"
fixes: "direct Google Drive address for thirdparty.zip; archive.ubuntu.com and packages.ros.org in place of two Chinese mirrors; fewer compiler jobs; output_path of the VIO config replaced; RViz off; Xvfb and software OpenGL for the mesh node; no change in the authors' code in the demo image"
image_size: 8.08 GB
build_minutes: 30
work_minutes: 175
date: "2026-12-25"
---

## Summary

Ground-Fusion++ joins a LiDAR-inertial odometry (LIO, from CT-LIO) and a visual-inertial-wheel odometry (VIO, from Ground-Fusion). The LIO gives the pose;
when it is degenerate, the output switches to the VIO. The authors' Docker image builds after two addresses are replaced, and the whole system runs on CPU.

**No number of the paper could be checked.** All tables use sequences of the authors' M3DGR dataset, and I could not get any of them with a plain download.
So the result is partial, whatever the demo prints. On another dataset with a released launch file (M2DGR-plus, sequence anomaly):

- **The system runs and is accurate**: fused ATE 0.025 m in 3 of 3 runs. This equals the LIO alone, because the output hardly ever switches. The ground truth has exactly the
  stamps of the LiDAR scans, so it probably comes from LiDAR SLAM, and it favours the LIO.
- **The switch did not react to noisy LiDAR data in our test**: with 0.5 m of Gaussian noise on the points for 10 s, the LIO and the fused output both drift by 18 to 22 m, while the VIO stays at 0.10 m.
  The released detector looks only at the directions of the plane normals, and noise makes these look better, not worse. The paper's condition also has a residual test, which is not in the released code.
- **The switch does work when the LiDAR sees too little**: with a 20 degree field of view for 10 s, the fused error is lower than the LIO error in 3 of 3 runs (mean 0.158 against 0.334 m).
- **The LIO needs about three images per LiDAR scan.** With 15 Hz images and 10 Hz scans, as in M2DGR, it gives no pose in 3 of 4 runs, and only 48 late ones in the other.

The criterion was fixed before the first run. Its second part (noise) is not met, so the demo printed FAIL. The version in this branch prints each criterion with the same limits, and its exit code covers only C1 (`STRICT=1` for both).

## Repository

- `Ground-Fusion++/lio` (node `groundfusion2_eskf`): LIO, degeneracy check and switching. `/laser_pose` is the fused output, `/orin_laser_pose` the LIO alone.
- `Ground-Fusion++/vins_estimator` (node `vins_node`): Ground-Fusion of ICRA 2024 with small changes. `m3dgr.yaml`, for the paper's sequences, has wheel odometry and GNSS off.
- `Ground-Fusion++/mesh` (node `ImMesh_mapping`): coloured mesh; its line in `run_m2dgrp.launch` is commented out.
- One launch file each for M3DGR, M2DGR-plus, M2DGR and HILTI22, and an own Dockerfile.

### Claims in the paper

| Claim | Source | Checked here |
| --- | --- | --- |
| ATE on ten M3DGR sequences: 0.09, 0.09, 0.17, 0.10, 1.00, 5.28, 0.10, 0.09, 1.33, 5.20 m | Table VII | no, data not available to a script |
| With artificial noise in two intervals, the full system is better than the LIO: 6.14 to 1.67 m and 26.66 to 1.73 m | Table VIII | only the idea, on other data |
| Drift on Longtime01: 7.5 m against 22.5 m | text | no |
| Coloured mesh in real time | text, figures | runs; speed and quality not measured |

### Paper and released code

| Paper | Released code (`lio/src/liw/lio/lidarodom.cpp`) |
| --- | --- |
| Eq. (1): degenerate if there are too few features **or** the alignment residual is too large | `checkLocalizability()`: singular values of the plane normals, degenerate if their mean is below 10 or the smallest is below 7; no residual |
| Eq. (2): robust optimisation of the transform between LIO and VIO | not found; at a switch a constant offset between the two poses is stored and added |
| Eq. (3): smooth transition with a factor beta | not found |

I searched the code for these parts by reading and by keywords. The version used for the paper may differ from the released one.

## Steps

1. **Data.** The M3DGR links are OneDrive (403 to a plain download, bags and ground truth) and Alipan (only a page that asks for its app). No login, cookie or form was
   used. Old versions of the README, Hugging Face, Zenodo, ModelScope, the project page and a web search gave no other copy. GitHub has only two small ground-truth files. The links may work in a browser.
2. **Criterion**, written 2026-12-25 07:31, before the first run, not changed since. C1: undisturbed, mean fused ATE of 3 runs at most 0.15 m (1.5 times the 0.10 m of Wheel-float01, the most similar sequence) and
   coverage at least 90 %. C2: Gaussian noise of 0.5 m per coordinate on all LiDAR points from 14 to 24 s; fused ATE below LIO ATE in every run and at most half of it on average (paper: 0.27 and 0.06). The paper does not give the kind
   or the size of its noise; ours is our own choice.
3. **Third-party archive.** The README's `wget` line saves Google's page "too large to scan" (2.4 kB). The direct address gives the 311 MB archive without an account.
4. **Authors' image.** First try stopped after 18 min: the Tsinghua ROS mirror timed out. With `packages.ros.org` and `archive.ubuntu.com` it built in 29 min (2 jobs), 8.05 GB. The README's Docker steps
   put the repository in one folder, but the Dockerfile expects `Ground-Fusion++`, `gnss_comm` and `livox_ros_driver` side by side, as in `docker/readme.md`.
5. **Demo image** on top: evo, Xvfb and our scripts. The launch file and the configs are the released ones; only `output_path` is changed and RViz is off. All runs at half speed on 3 cores of a shared computer.
6. **Main runs**: C1 met, C2 not met. Then other disturbances and a build with debug output, to see why.
7. **LIO alone on M2DGR street_08**, with grey images as time trigger (our bag has only LiDAR and IMU).
8. **Mesh node** in a virtual display with software OpenGL, at quarter speed: a coloured mesh of the room is drawn (checked in a screenshot).

## Result

M2DGR-plus anomaly (46 s, 7.3 m path, indoor, wheel slip). ATE RMSE in m, rotation and translation aligned, no scale; mean (min to max) of 3 runs. Only the first two rows belong to the criterion;
the others were chosen later.

| LiDAR data from 14 to 24 s | Fused | LIO alone | VIO alone | Switch to VIO |
| --- | --- | --- | --- | --- |
| undisturbed | **0.025** (0.025 to 0.026) | 0.025 | 0.101 | never |
| noise 0.5 m | **19.2** (17.7 to 21.5) | 19.2 | 0.101 | never |
| noise 0.1 m | 0.151 (0.124 to 0.176) | 0.151 | 0.101 | never |
| only points within 10 degrees of the x axis | **0.158** (0.075 to 0.266) | 0.334 (0.086 to 0.667) | 0.101 | 14.4 to 24.4 s, all runs |
| 2 % of the points | 0.036 | 0.026 | 0.101 | two scans |
| 0.5 % of the points | 0.059 (0.059 to 0.060) | 0.026 | 0.101 | 14.2 or 14.4 to about 24.3 s |

- evo, which pairs the nearest stamps, agrees within 0.01 m on the undisturbed and sparse cases. It differs by up to 0.04 m (LIO 0.14 m) in the noise 0.1 and narrow-view runs and by up to 4.5 m in the diverged ones; the order of the methods stays the same except in the third narrow-view run, where both have 0.085 m. Coverage is 96.6 % in every run.
- In one earlier undisturbed test run there was a switch of 0.5 s (0.025 m as well).
- With 0.5 % of the points the switch was not needed: the LIO was still better than the VIO.
- After the disturbance the output follows the LIO again with a constant offset. In one narrow-view run the error grew from 0.18 m at 24 s to 0.71 m at 28 s.

**Why the noise is not detected.** Debug build, one run per case:

| Interval | Smallest singular value (limit 7), median | Mean residual of the matched points, median (m) |
| --- | --- | --- |
| undisturbed, 14.3 to 24 s | 22.1 | 0.014 |
| noise 0.5 m, 14.3 to 24 s | 25.1 | 0.030 |

The noise spreads the normals in all directions, so the check sees a well-constrained scene. I also added the paper's residual test to a copy of the code, with a limit fixed by a rule before the
noisy runs (0.053 m, twice the largest undisturbed value). It switches at 14.2 or 14.4 s but goes back to the LIO after 0.2 to 0.6 s, probably because the LIO then matches the noisy points to its own noisy map. The error stays the same (18.1 against
18.2 m). So the missing residual test alone does not explain our result; another limit might do better.

**VIO alone, wheel anomaly.** With the same config, Ground-Fusion of 2024 gave 1.835 m on this bag in our earlier replication, against 0.07 m in its paper. The version here gives 0.101 m in all runs, and its wheel anomaly check fires only
from 19.5 s, when the slip starts.

| VIO setting | This repository | Ground-Fusion 2024, our replication |
| --- | --- | --- |
| released config | 0.101 | 1.835 |
| wheel anomaly check off | 0.636 | 0.605 |
| no wheel odometry | 0.062 | 0.061 |
| released config, old pixel order in the feature tracker put back | 0.096 | - |
| released config, old initialisation block put back | 0.084 | - |

Neither of these two code changes alone explains the difference. The cause is not known; library versions also differ.

**LIO alone, M2DGR street_08**, released `m2dgr.yaml`:

| Images | Part of the bag | Poses | ATE (m) |
| --- | --- | --- | --- |
| 15 Hz, as the M2DGR camera | 60 s, 1 run | **0** | - |
| 30 Hz | first 150 s (about 100 m), 0.35x, 3 runs | 1494 in each | 0.129 in each |
| 30 Hz | full speed, 1 run | 2207, for 220 of 491 s | 0.186 |

`getMeasureMents()` cuts the data at image times and drops the first two images of each batch, so a scan needs at least three images. This may explain closed issue #2 (no trajectory on M2DGR). It is tested with grey images,
not with the real camera bag. At full speed the LIO did not keep up on 3 shared cores.

Demo output of the main runs (the narrow-view case was added to the default later):

```
[demo] released       fused runs=3 ate mean=0.025 min=0.025 max=0.026 coverage min=0.966
[demo] released       lio   runs=3 ate mean=0.025 min=0.025 max=0.026 coverage min=0.966
[demo] released       vio   runs=3 ate mean=0.101 min=0.101 max=0.101 coverage min=0.970
[demo] noise0.5       fused runs=3 ate mean=19.175 min=17.677 max=21.512 coverage min=0.966
[demo] noise0.5       lio   runs=3 ate mean=19.175 min=17.677 max=21.512 coverage min=0.966
[demo] noise0.5       vio   runs=3 ate mean=0.101 min=0.101 max=0.101 coverage min=0.970
[demo] C1 mean fused ATE 0.025 m (limit 0.15), coverage 0.966: ok
[demo] C2 fused / LIO ATE = 1.00 (limit 0.5; paper 0.27 and 0.06), fused better in 0 of 3 runs: NOT ok
[demo] RESULT: FAIL
```

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/sjtuyinjie__Ground-Fusion2.git
cd sjtuyinjie__Ground-Fusion2
JOBS=4 ./docker/build_upstream.sh        # authors' image groundfusion2:latest, downloads 311 MB
docker build -f docker/Dockerfile.demo -t ground-fusion2:demo docker
# <data>: anomaly.bag of M2DGR-plus (1.5 GB, link in https://github.com/SJTU-ViSYS/M2DGR-plus, download with a browser)
#         and gt/anomaly.txt of the same repository, saved as anomaly_gt.txt
docker run --rm -v <data>:/data:ro ground-fusion2:demo              # 3 cases x 3 runs, about 17 min
# one case, or other settings:
docker run --rm -e RUNS=1 -e "CASES=wheel0||wheel=0" -v <data>:/data:ro ground-fusion2:demo
# mesh node, screenshots in <out> (must be writable for user id 1000):
docker run --rm -e OUT=/out -v <data>:/data:ro -v <out>:/out ground-fusion2:demo /opt/demo/run_mesh.sh
```

In the first replication the steps of `build_upstream.sh` were run by hand; later it was run as one script (see "Checks before the pull request").

## Limitations / notes

- No M3DGR sequence, so Tables VII and VIII are open. With a browser download, `run_demo.sh` can be pointed to the M3DGR launch file and config (`LAUNCH`, `VIO`, `SEQ`); the topic names in it would need a change. Not tested.
- One short indoor sequence of a small room is weak evidence about accuracy, and its ground truth is not independent of the LiDAR.
- `rs_to_velodyne` gives each point a time for a 10 Hz scan that starts at the stamp; this bag has 5 Hz scans whose stamp is close to the end. Effect not measured.
- The noise test is ours. It does not show that Table VIII is wrong.
- The LIO publishes `/odom`, also the name of the wheel topic of the VIO. No harm in the run that I checked: all 223 LIO messages were older than the last wheel message, so the VIO's stamp guard drops them.
- `vins_node` ends with "terminate called without an active exception" on Ctrl-C, after the trajectory is written.

## Checks before the pull request (2026-12-25)

**Images per scan.** The first two images of each batch are dropped. This fits a 30 Hz camera and 10 Hz scans: one image per scan is left. The README of M3DGR gives 15 Hz for the RealSense,
but the TartanVO node that the authors adapted for M3DGR steps its time by 1/30 s, so its bags probably have 30 Hz. The README of M2DGR also gives 15 Hz, and a user counted 2490 images in 172.5 s of gate_01 (M2DGR issue 65).
Two changes were tested in copies of the image. LIO alone, first 60 s of M2DGR street_08 (LiDAR and IMU of the dataset, grey images), 0.5x:

| Code | Images | Runs | Poses | ATE (m) |
| --- | --- | --- | --- | --- |
| released | 30 Hz | 2 | 591 in each | 0.084 |
| released | 15 Hz | 4 (one in the first replication) | 0, 0, 0 and 48 | 0.90 in the last one |
| A: always keep the last image | 30 Hz | 2 | 609 in each | 0.084 |
| A | 15 Hz | 3 | 587 in each | 0.084 |
| A | 10 Hz | 1 | 580 | 0.085 |
| B: `img_skip` in the config, default 2 | 30 Hz, default | 1 | 591 | 0.084 |
| B, `img_skip: 0` | 15 Hz | 3 | 883 in each | 0.084 |
| B, `img_skip: 1` | 15 Hz | 1 | 295 | 0.085 |

The 48 poses of the released code at 15 Hz start only after 39 s, so "no pose at all" in the first replication is not always true; probably some images arrived late, so that three were in one batch.
Change A has a disadvantage: on the anomaly bag (15 Hz images, 5 Hz scans) it also uses batches with only one or two images, the slices become shorter, and the output switches for a moment 5 or 6 times per run.
The fused ATE is then 0.038 and 0.033 m (2 runs) instead of 0.025 m. Change B does not touch the other datasets, so it is the better one:

```diff
 lidarodom.h
           double delay_time_;
+          int img_skip_ = 2; // images dropped at the start of each batch
 lidarodom.cpp
           delay_time_ = yaml["delay_time"].as<double>();
+          if (yaml["img_skip"]) img_skip_ = yaml["img_skip"].as<int>();
-                    if (count > 2 && img_time_buffer_.front() >= begin_time)
+                    if (count > img_skip_ && img_time_buffer_.front() >= begin_time)
 config/m2dgr.yaml
+img_skip: 0
```

Not tested with the real camera images of M2DGR.

**README, Docker section.** The `wget` line was tested again: it saves a 2.4 kB web page. This line works:
`wget -O thirdparty.zip 'https://drive.usercontent.google.com/download?id=1umjPqhYcBjMMFPogh5NlPa7JLTkwftNW&export=download&confirm=t'`.

**Search for Eqs. (1) to (3).** The repository has one branch and no other version of the residual test, the optimisation of Eq. (2) or the smoothing of Eq. (3), neither in the LIO, the VIO, the mesh node and the launch files
nor in the older commits of `lidarodom.cpp`. `beta_*` in the configs belongs to CT-ICP.

**Fresh clone.** `build_upstream.sh` and the default demo were run from a fresh clone of this branch, without build cache. The first script took 33 min with 2 compiler jobs (with the 311 MB download; the ROS base image was already
on the computer), the demo image 2 min and the demo 17 min on 3 cores (exit code 0, because it covers only C1). Together with the first runs, 6 runs per case (mean, min to max):
undisturbed fused 0.025; noise 19.6 (17.7 to 22.1), fused equal to the LIO; narrow view fused 0.130 (0.075 to 0.266) against 0.301 (0.086 to 0.667) for the LIO, better in 6 of 6 runs,
and better than the VIO alone (0.101) in 3 of 6.

```
[demo] released       fused runs=3 ate mean=0.025 min=0.025 max=0.025 coverage min=0.961
[demo] released       lio   runs=3 ate mean=0.025 min=0.025 max=0.025 coverage min=0.961
[demo] released       vio   runs=3 ate mean=0.101 min=0.101 max=0.101 coverage min=0.970
[demo] noise0.5       fused runs=3 ate mean=19.951 min=17.916 max=22.080 coverage min=0.966
[demo] noise0.5       lio   runs=3 ate mean=19.951 min=17.916 max=22.080 coverage min=0.966
[demo] noise0.5       vio   runs=3 ate mean=0.101 min=0.101 max=0.101 coverage min=0.970
[demo] sector10       fused runs=3 ate mean=0.102 min=0.084 max=0.138 coverage min=0.966
[demo] sector10       lio   runs=3 ate mean=0.267 min=0.106 max=0.590 coverage min=0.966
[demo] sector10       vio   runs=3 ate mean=0.101 min=0.101 max=0.101 coverage min=0.970
[demo] C1 mean fused ATE 0.025 m (limit 0.15), coverage 0.961: ok
[demo] C2 fused / LIO ATE = 1.00 (limit 0.5; paper 0.27 and 0.06), fused better in 0 of 3 runs: NOT ok
[demo] sector10 (no criterion): fused better than the LIO in 3 of 3 runs
[demo] RESULT: C1 PASS, C2 FAIL; the exit code covers C1 only (STRICT=1 for both)
```

## Reviewer note (2026-12-25)

- **All ATE values of the anomaly tables were computed again** from the saved trajectories with an own script (11 cases, 3 runs each, three outputs): they agree to the millimetre, and so does the coverage (96.6 %).
- **Added: in the narrow-view case the fused output is better than the LIO in all three runs, but on average worse than the VIO alone** (0.158 against 0.101 m; it is better than the VIO in one run of three). After the switch back, the output follows the LIO again, with its errors.
- Read in the source: the degeneracy test uses only the singular values of the plane normals (mean below 10 or smallest below 7), and `getMeasureMents()` drops the first two images of each batch. Both are as described above.
- The criterion was written before the first run and only additions followed. The noise of C2 is our own choice, so the FAIL is no statement about Table VIII.
- `partial` stays: no sequence of the paper was available.
