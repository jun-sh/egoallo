# robot_vio — 4-camera + IMU calibration and VIO

Rig: front stereo pair (cam0 = left, cam1 = right) + back stereo pair (cam2, cam3) + one IMU.
The robot does not need ROS: it records raw files; ROS1 (Kalibr, OpenVINS, allan_variance_ros)
runs only inside the Docker image on the workstation.

```
robot_vio/
  vio.sh                        host driver, every step runs in Docker
  docker/Dockerfile             ROS Noetic + Kalibr + OpenVINS v2.7 + allan_variance_ros
  scripts/raw_to_bag.py         raw recording -> ROS1 bag
  scripts/merge_imucam.py       front + back imucam results -> 4-camera OpenVINS config
  scripts/run_openvins.sh       offline OpenVINS run on a bag
  config/aprilgrid.yaml         calibration target (edit tagSize after printing!)
  config/imu.yaml               IMU noise (replace with Allan results)
  config/openvins/estimator_config.yaml
```

## 0. Hardware prerequisites (most failures come from here)

- **One clock.** All camera and IMU timestamps must come from the same clock, in ns.
- **Hardware trigger** for the cameras (or at least the two cameras of each pair) strongly recommended.
  Kalibr estimates a camera-IMU time shift, but it cannot fix jitter.
- **Global shutter** cameras preferred. With rolling shutter, keep exposure short and motion slow.
- IMU >= 200 Hz, cameras 20-30 Hz, fixed exposure during calibration, rigid mounting (no wobble).

## 1. Raw recording format

```
<raw_dir>/cam0/<t_ns>.png  cam1/  cam2/  cam3/
<raw_dir>/imu.csv          t_ns,wx,wy,wz,ax,ay,az     (rad/s, m/s^2)
```

IMU axes may be anything; Kalibr finds the rotation. Gravity must appear as +9.8 on the up axis
when static (i.e. specific force, the usual MEMS convention).

## 2. Workflow

Set `DATA=/path/to/recordings` (default `robot_vio/data`). All paths below are relative to it.

```bash
./vio.sh build                       # ~20-30 min once
./vio.sh target                      # print target.pdf, measure tags, edit config/aprilgrid.yaml
```

### 2a. IMU noise (optional but recommended)
Record >= 3 h completely still, then:
```bash
./vio.sh bag static_raw static.bag
./vio.sh allan static.bag            # copy results into config/imu.yaml, inflate 2-5x
```

### 2b. Stereo intrinsics/extrinsics, per pair
Keep the robot still, move the board slowly in front of the pair (cover corners, tilt +-45 deg,
near/far), ~1-2 min. Repeat for the back pair.
```bash
./vio.sh bag front_cam_raw front_cam.bag --cams cam0 cam1 --no-imu --image-hz 4
./vio.sh cam front front_cam.bag     # -> front_cam-camchain.yaml
./vio.sh bag back_cam_raw back_cam.bag --cams cam2 cam3 --no-imu --image-hz 4
./vio.sh cam back back_cam.bag       # -> back_cam-camchain.yaml
```
Check `*-results-cam.txt`: reprojection error should be < ~0.3 px (std).

### 2c. Camera-IMU extrinsics + time shift, per pair
Board fixed and well lit; move the **rig** in front of it exciting all 6 axes
(roll/pitch/yaw + x/y/z), ~60-90 s, not too fast (no motion blur). Full image rate, with IMU.
```bash
./vio.sh bag front_imu_raw front_imu.bag --cams cam0 cam1
./vio.sh imucam front front_imu.bag front_cam-camchain.yaml
./vio.sh bag back_imu_raw back_imu.bag --cams cam2 cam3
./vio.sh imucam back back_imu.bag back_cam-camchain.yaml
```
Check `*-results-imucam.txt`: reprojection < ~0.5 px, gyro/accel errors well inside 3-sigma,
time shift stable across repeated runs.

### 2d. Merge to a 4-camera rig
```bash
./vio.sh merge front_imu-camchain-imucam.yaml back_imu-camchain-imucam.yaml calib
```
Prints baselines and the front<->back distance: compare with a tape measure (should be within ~1 cm).

### 2e. Run VIO
Record a sequence that starts and ends at the same spot (for drift check):
```bash
./vio.sh bag walk_raw walk.bag
./vio.sh run walk.bag calib          # trajectory -> walk_traj.txt (TUM format)
```
Start/end position error / path length < 1 % is a good result.

## Notes
- `vio.sh run` uses OpenVINS **subscribe mode** (`rosbag play`): its serial mode only supports 1-2 cameras.
  If the log shows dropped frames, slow playback down: `BAG_RATE=0.5 ./vio.sh run ...`.
- With `max_cameras: 4` OpenVINS tracks every camera monocularly (no stereo matching inside a pair);
  the shared IMU and calibrated extrinsics fuse them. For a first test, the front pair alone is a robust
  baseline: `MAX_CAMERAS=2 ./vio.sh run ...` (cam0/cam1 are then tracked as a stereo pair).
- OpenVINS uses ONE camera-IMU time offset (cam0's `timeshift_cam_imu`). `merge` warns if the four
  cameras disagree by > 1 ms, which means the cameras are not hardware-synced.
- `estimator_config.yaml` is OpenVINS' EuRoC config with `max_cameras: 4` and
  `calib_cam_intrinsics: false` (trust Kalibr intrinsics; extrinsics and time offset still refined online).
- Allan variance: the recording must be longer than the largest tau evaluated (~1000 s) many times over;
  short recordings make `analysis.py` fail with `infs or NaNs`. Use `ALLAN_CONFIG=/data/my.yaml` to override.
- Fisheye lenses: `MODEL=pinhole-equi ./vio.sh cam ...`.
- Docker build behind a proxy: `vio.sh build` forwards `HTTP(S)_PROXY` and uses `--network host`.
