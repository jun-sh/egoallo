#!/bin/bash
# Host-side driver: runs every calibration / VIO step inside the robot_vio Docker image.
# All file arguments are paths RELATIVE TO $DATA (default: ./data next to this script).
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
DATA="${DATA:-$HERE/data}"
IMAGE="${IMAGE:-robot_vio:noetic}"
MODEL="${MODEL:-pinhole-radtan}"   # use pinhole-equi for fisheye lenses (FOV > ~120 deg)
mkdir -p "$DATA"

dock() {
    docker run --rm -i $( [ -t 0 ] && echo -t ) \
        --user "$(id -u):$(id -g)" -e HOME=/tmp -e ROS_HOME=/tmp/ros -e MPLBACKEND=Agg -e MAX_CAMERAS -e USE_STEREO -e BAG_START -e VERBOSITY \
        -v "$HERE":/robot_vio -v "$DATA":/data -w /data \
        "$IMAGE" "$@"
}

pair_topics() {
    case "$1" in
        front) echo "/cam0/image_raw /cam1/image_raw" ;;
        back)  echo "/cam2/image_raw /cam3/image_raw" ;;
        *) echo "pair must be front or back" >&2; exit 1 ;;
    esac
}

usage() {
    cat <<EOF
usage: vio.sh <command> [args]     (paths relative to DATA=$DATA)
  build                               build the Docker image
  shell                               interactive shell in the image
  bag <raw_dir> <out.bag> [opts]      raw recording -> ROS1 bag (opts: --image-hz 4, --no-imu, --cams ...)
  allan <static.bag>                  IMU noise via Allan variance (>= 3 h static recording)
  cam <front|back> <bag>              stereo intrinsics + extrinsics (Kalibr) -> <bag>-camchain.yaml
  imucam <front|back> <bag> <camchain.yaml>
                                      camera-IMU extrinsics + time shift -> <bag>-camchain-imucam.yaml
  merge <front-imucam.yaml> <back-imucam.yaml> [out_dir]
                                      build 4-camera OpenVINS config (default out_dir: calib)
  run <bag> [calib_dir]               run OpenVINS on a bag (offline, serial)
  target                              print a 6x6 Aprilgrid PDF to target.pdf
EOF
}

cmd="${1:-}"; shift || true
case "$cmd" in
    build)
        # --network host so a host-local proxy (e.g. 127.0.0.1:7890) is reachable during the build.
        docker build --network host \
            --build-arg HTTP_PROXY="${HTTP_PROXY:-${http_proxy:-}}" \
            --build-arg HTTPS_PROXY="${HTTPS_PROXY:-${https_proxy:-}}" \
            --build-arg NO_PROXY="${NO_PROXY:-${no_proxy:-}}" \
            -t "$IMAGE" "$HERE/docker" ;;
    shell)
        dock bash ;;
    bag)
        dock python3 /robot_vio/scripts/raw_to_bag.py "$@" ;;
    target)
        dock rosrun kalibr kalibr_create_target_pdf --type apriltag --nx 6 --ny 6 --tsize 0.088 --tspace 0.3 target.pdf ;;
    allan)
        bag="$1"; work="${bag%.bag}_allan"
        cfg="${ALLAN_CONFIG:-/robot_vio/config/allan.yaml}"
        # allan_variance creates a NodeHandle, so it needs a ROS master running.
        dock bash -c "set -e; (roscore >/dev/null 2>&1 &) && sleep 3 && mkdir -p '$work' \
            && rosrun allan_variance_ros cookbag.py --input '$bag' --output '$work/cooked.bag' \
            && rosrun allan_variance_ros allan_variance '$work' '$cfg' \
            && cd '$work' && rosrun allan_variance_ros analysis.py --data allan_variance.csv --config '$cfg'"
        echo "Results in $DATA/$work (imu.yaml). Copy the values into config/imu.yaml, inflated 2-5x." ;;
    cam)
        pair="$1"; bag="$2"
        dock rosrun kalibr kalibr_calibrate_cameras --bag "$bag" --target /robot_vio/config/aprilgrid.yaml \
            --models "$MODEL" "$MODEL" --topics $(pair_topics "$pair") --dont-show-report ;;
    imucam)
        pair="$1"; bag="$2"; chain="$3"
        dock rosrun kalibr kalibr_calibrate_imu_camera --bag "$bag" --cam "$chain" \
            --imu /robot_vio/config/imu.yaml --target /robot_vio/config/aprilgrid.yaml --dont-show-report ;;
    merge)
        out="${3:-calib}"
        dock bash -c "set -e; python3 /robot_vio/scripts/merge_imucam.py '$1' '$2' /robot_vio/config/imu.yaml '$out' \
            && cp /robot_vio/config/openvins/estimator_config.yaml '$out/'"
        echo "OpenVINS config ready in $DATA/$out" ;;
    run)
        bag="$1"; calib="${2:-calib}"
        dock bash /robot_vio/scripts/run_openvins.sh "/data/$bag" "/data/$calib" ;;
    *)
        usage; [ -z "$cmd" ] || exit 1 ;;
esac
