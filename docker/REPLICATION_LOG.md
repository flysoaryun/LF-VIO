---
venue: IROS
year: 2022
repo: flysoaryun__LF-VIO
url: https://github.com/flysoaryun/LF-VIO
commit: 1add21e
paper: "LF-VIO: A Visual-Inertial-Odometry Framework for Large Field-of-View Cameras with Negative Plane"
languages: C++
ros: ROS 1 Kinetic
upstream_docker: Dockerfile works
replication_files: docker/Dockerfile.demo, docker/demo/run_demo.bash, docker/demo/lfvio_headless.launch, docker/demo/eval_ate.py, docker/fetch_data.sh
base_image: osrr/flysoaryun__lf-vio:upstream (built from upstream docker/Dockerfile, FROM ros:kinetic-perception)
gpu_required: "no"
data: downloaded PALVIO ID06 rosbag (Google Drive, 1.9 GB)
demo: replay PALVIO ID06 (up-looking panoramic annular camera + IMU, 35 s drone flight) through feature_tracker + vins_estimator 3 times, ATE vs. Vicon ground truth
run_command: docker build -f docker/Dockerfile -t osrr/flysoaryun__lf-vio:upstream . && docker build -f docker/Dockerfile.demo -t osrr/flysoaryun__lf-vio:demo . && docker/fetch_data.sh /path/palvio && docker run --rm --name osrr_lfvio -e ROS_MASTER_PORT=11350 -v /path/palvio:/data:ro osrr/flysoaryun__lf-vio:demo
result: success
result_detail: "PALVIO ID06: 3/3 runs, 532 poses each, SE(3)-aligned ATE RMSE 0.093 / 0.077 / 0.083 m over a 33 m path (paper Table II: 0.093 m); needs feature_tracker freq 0 instead of the shipped 10"
fixes: "output_path in mindvision.yaml points to the authors' home dir (overridden at runtime); freq: 10 -> 0 at runtime (with 10 the estimator diverged in about 13 of 18 runs); headless launch without RViz; own ATE evaluation script (none upstream)"
image_size: 3.0 GB
build_minutes: 4
work_minutes: 100
date: "2026-12-04"
---

## Summary

LF-VIO is a VINS-Mono fork for cameras whose FoV goes past 180 deg (panoramic annular lens). Image features are handled as unit bearing vectors, so points on the "negative plane" can be used. The upstream `docker/Dockerfile`, inherited from VINS-Mono (ros:kinetic-perception, Ceres 1.12 from source, `catkin build`), still builds unchanged. I added `docker/Dockerfile.demo` on top of it. The demo replays the authors' PALVIO ID06 bag through `feature_tracker` and `vins_estimator` with no GUI, then computes the ATE against the Vicon topic stored in the bag.

The repository's config as shipped (`freq: 10`) diverged in most runs: 5 of 18 runs had ATE under 0.5 m, and the best was 0.23 m. With `freq: 0`, every 15 Hz frame is processed. The demo then reproduced the paper's ID06 number in 6 of 6 runs: ATE 0.076 to 0.113 m, against 0.093 m in the paper.

## Repository

- Catkin packages: `camera_model` (camodocal with the Scaramuzza and MEI models), `feature_tracker` (KLT inside an annular mask, lifts points to bearings), `vins_estimator` (sliding-window Ceres optimization with LF-specific initialization in `src/initial/`), and the auxiliary packages `ar_demo`, `benchmark_publisher` and `pointcloud_image_fusion`. The authors deleted `pose_graph`.
- `config/mindvision/mindvision.yaml` configures PALVIO: up-looking PAL camera on `/mindvision/mindvision/left/image_mono`, IMU on `/mavros/imu/data`, Scaramuzza intrinsics, extrinsic guess diag(-1,-1,1).
- The trajectory goes to `<output_path>/stamped_traj_estimate.txt` in TUM format.
- Data: Google Drive folder from the README with ID01 (3.4 GB), ID06 (1.9 GB) and ID10 (1.9 GB). ID06 is 35 s long. Topics: left and right PAL images (1280x960 mono8, 15 Hz), RealSense images, IMU at 200 Hz, and `/vicon/pal/pal` (nav_msgs/Odometry at 100 Hz).
- The repository has no evaluation script.

## Steps

1. Read the README, the wiki (clone of `LF-VIO.wiki.git`, which covers theory only), the CMakeLists, the launch files and the config.
2. Listed the Google Drive folder with `gdown --json` and got the file sizes from the download confirmation page. Downloaded ID06 (1.9 GB, md5 9db51d8e09800db3a9a31a53054d05c0) with curl from `drive.usercontent.google.com` and `confirm=t`.
3. Built the upstream `docker/Dockerfile` as is. Kinetic apt and the Ceres googlesource clone still work. All 7 packages built, with warnings only, in about 4 min.
4. Wrote `lfvio_headless.launch` (mindvision.launch without RViz), `run_demo.bash` (roscore on a configurable port, rosbag play of the IMU and left image topics, collection of the trajectory) and `eval_ate.py` (association within 20 ms, Umeyama SE(3) alignment, RMSE).
5. The first run (rate 0.5) hit `failure detection!` about 7 s into the flight, followed by many `big IMU acc bias estimation 6..8` messages. Only 83 poses were written and the ATE was 19 m. Checks I made:
   - Images: left is the up-looking camera (ceiling), so the topic and intrinsics are consistent.
   - IMU: z-axis up, |a| = 10.48.
   - Ground truth: drone takeoff at about 1 s, then flight at 1 to 1.9 m/s.
6. Replay rate 1.0, 0.5, 0.25 or 0.1 made no consistent difference. `estimate_extrinsic 0` and `estimate_td 0` did not help either: about 30 to 50 % of runs succeeded, at 0.23 to 0.49 m. The initialization RANSAC is seeded from `std::random_device`, so runs are not deterministic.
7. Extracted the paper's numbers from arXiv 2202.12613: Table II gives LF-VIO ATE 0.093 m on ID06, and the text describes the camera as 30 Hz. The shipped config throttles feature publishing to `freq: 10`, so with the 15 Hz bag only 2 frames in 3 reach the estimator, at irregular intervals.
8. Set `freq: 0` (every frame) at runtime in the demo through `DEMO_FREQ`. The 3 test runs gave 0.082, 0.076 and 0.113 m. The final default demo run gave 0.093, 0.077 and 0.083 m. The default PASS rule is now: every run has ATE RMSE < 0.3 m.

No upstream files were modified. The two config changes, `output_path` and `freq`, are applied with sed to a copy of the YAML inside the container.

## Result

Final default run (`docker run ... osrr/flysoaryun__lf-vio:demo`, about 7.5 min, exit code 0):

```
[demo] bag: /data/ID06.bag  rate: 0.25  runs: 3  tracker freq: 0  master port: 11350
[demo] ===== run 1/3 =====
[ INFO] [...]: Initialization finish!
[demo] run 1: estimated poses written: 532
[eval] estimate poses: 532 (34.3 s), ground-truth poses: 3514, associated: 532
[eval] ground-truth path length: 33.03 m
[eval] ATE (SE3-aligned) RMSE 0.0928 m, mean 0.0826 m, median 0.0794 m, max 0.1655 m
...
[demo] run 3: ATE RMSE 0.0827 m (532 poses) -> ok
[demo] summary: run1=0.0928m(ok) run2=0.0766m(ok) run3=0.0827m(ok)  (paper, Table II, LF-VIO on ID06: ATE 0.093 m)
[demo] RESULT: PASS (3/3 runs with ATE RMSE < 0.3 m)
```

With the shipped `freq: 10` (`-e DEMO_FREQ=10`), 18 runs gave:

- 5 runs with ATE 0.23 to 0.49 m
- 13 runs that diverged, with ATE from 7 to 165 m and a `failure detection` followed by re-initialization

## How to reproduce

```bash
cd LF-VIO   # repository root
docker build --progress=plain -f docker/Dockerfile -t osrr/flysoaryun__lf-vio:upstream .
docker build --progress=plain -f docker/Dockerfile.demo -t osrr/flysoaryun__lf-vio:demo .
docker/fetch_data.sh /path/to/palvio            # 1.9 GB ID06.bag, md5 checked
docker run --rm --name osrr_lfvio -e ROS_MASTER_PORT=11350 \
  -v /path/to/palvio:/data:ro -v $PWD/results:/results osrr/flysoaryun__lf-vio:demo
# options: -e DEMO_RUNS=1 -e DEMO_RATE=0.25 -e DEMO_FREQ=10 (upstream value) -e DEMO_ATE_MAX=0.3
#          -e DEMO_BAG=/data/ID10.bag -e DEMO_SED='s/^estimate_td: 1/estimate_td: 0/'
```

`/results/runN/` receives `stamped_traj_estimate.txt` (TUM format), `vio.log` and `ate.txt`.

## Limitations / notes

- The demo runs on CPU only; the code has no GPU path.
- Only ID06 was tested. ID01 (3.4 GB) is over the size budget; ID10 was not downloaded.
- The ATE is SE(3)-aligned position RMSE computed with my own script. The paper probably used evo and also reports RPE, which I did not compute. The Vicon body-to-IMU offset is ignored.
- Rate 0.25 gives the estimator spare CPU time. Real-time playback was not re-tested with `freq: 0`.
- The upstream image installs Ceres from source with `make -j$(USE_PROC)`, which is a shell typo, but the build still works.
- The upstream Dockerfile copies the repository into `src/VINS-Mono`.
- Root-owned files in the mounted `/results` directory need sudo or a container to delete.
