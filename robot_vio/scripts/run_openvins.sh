#!/bin/bash
# Run OpenVINS on a bag inside the container.
# Uses subscribe mode (rosbag play): OpenVINS' serial mode only supports 1-2 cameras,
# while subscribe mode handles N cameras (each tracked monocularly when N > 2).
# usage: run_openvins.sh <bag> <calib_dir>
#   calib_dir must contain estimator_config.yaml, kalibr_imu_chain.yaml, kalibr_imucam_chain.yaml
# env: MAX_CAMERAS (default 4), USE_STEREO (default true), BAG_START seconds (default 0),
#      BAG_RATE playback speed (default 1; lower it if the machine cannot keep up), VERBOSITY
set -euo pipefail
bag="$1"; calib="$2"
traj="${bag%.bag}_traj.txt"

roslaunch ov_msckf subscribe.launch \
    config_path:="$calib/estimator_config.yaml" \
    dobag:=true bag:="$bag" bag_start:="${BAG_START:-0}" bag_rate:="${BAG_RATE:-1}" \
    max_cameras:="${MAX_CAMERAS:-4}" use_stereo:="${USE_STEREO:-true}" \
    verbosity:="${VERBOSITY:-WARNING}" \
    dosave:=true path_est:="$traj"

echo "trajectory (timestamp tx ty tz qx qy qz qw + cov): $traj"
