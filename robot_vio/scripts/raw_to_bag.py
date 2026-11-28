#!/usr/bin/env python3
"""Convert a raw rig recording into a ROS1 bag for Kalibr / OpenVINS.

Expected raw layout (timestamps are integer nanoseconds on ONE shared clock):

    <raw_dir>/
      cam0/<t_ns>.png   front-left
      cam1/<t_ns>.png   front-right
      cam2/<t_ns>.png   back-left
      cam3/<t_ns>.png   back-right
      imu.csv           t_ns,wx,wy,wz,ax,ay,az   (rad/s, m/s^2; header optional)

Output topics: /camN/image_raw (mono8) and /imu0.
Run inside the robot_vio Docker image (needs rosbag + cv_bridge).
"""
import argparse
import csv
import sys
from pathlib import Path

import cv2
import rosbag
import rospy
from cv_bridge import CvBridge
from sensor_msgs.msg import Imu


def ns_to_time(t_ns: int) -> rospy.Time:
    return rospy.Time(t_ns // 1_000_000_000, t_ns % 1_000_000_000)


def list_images(cam_dir: Path):
    frames = []
    for p in cam_dir.iterdir():
        if p.suffix.lower() in (".png", ".jpg", ".jpeg", ".pgm", ".bmp"):
            try:
                frames.append((int(p.stem), p))
            except ValueError:
                print(f"skip non-timestamp file: {p}", file=sys.stderr)
    frames.sort()
    return frames


def downsample(frames, hz: float):
    if hz <= 0:
        return frames
    min_dt = int(1e9 / hz)
    out, last = [], None
    for t, p in frames:
        if last is None or t - last >= min_dt:
            out.append((t, p))
            last = t
    return out


def read_imu(csv_path: Path):
    rows = []
    with open(csv_path) as f:
        for row in csv.reader(f):
            if not row or row[0].strip().startswith("#"):
                continue
            try:
                vals = [float(x) for x in row[:7]]
            except ValueError:
                continue  # header line
            rows.append((int(float(row[0])), vals[1:4], vals[4:7]))
    rows.sort(key=lambda r: r[0])
    return rows


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("raw_dir", type=Path)
    ap.add_argument("out_bag", type=Path)
    ap.add_argument("--cams", nargs="+", default=None,
                    help="camera subfolders to include (default: every camN folder found)")
    ap.add_argument("--no-imu", action="store_true", help="skip imu.csv (camera-only calibration bag)")
    ap.add_argument("--image-hz", type=float, default=0.0,
                    help="downsample images to this rate (e.g. 4 for kalibr_calibrate_cameras); 0 = keep all")
    args = ap.parse_args()

    cams = args.cams or sorted(p.name for p in args.raw_dir.iterdir() if p.is_dir() and p.name.startswith("cam"))
    if not cams and args.no_imu:
        sys.exit(f"no camN folders in {args.raw_dir} and --no-imu given: nothing to write")

    bridge = CvBridge()
    args.out_bag.parent.mkdir(parents=True, exist_ok=True)
    with rosbag.Bag(str(args.out_bag), "w") as bag:
        if not args.no_imu:
            imu_rows = read_imu(args.raw_dir / "imu.csv")
            for seq, (t_ns, gyro, acc) in enumerate(imu_rows):
                msg = Imu()
                msg.header.seq = seq
                msg.header.stamp = ns_to_time(t_ns)
                msg.header.frame_id = "imu0"
                msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z = gyro
                msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z = acc
                msg.orientation_covariance[0] = -1.0  # orientation not provided
                bag.write("/imu0", msg, msg.header.stamp)
            if imu_rows:
                dur = (imu_rows[-1][0] - imu_rows[0][0]) / 1e9
                print(f"imu0: {len(imu_rows)} samples, {dur:.1f}s, ~{len(imu_rows) / max(dur, 1e-9):.0f} Hz")

        for cam in cams:
            frames = downsample(list_images(args.raw_dir / cam), args.image_hz)
            for seq, (t_ns, path) in enumerate(frames):
                img = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
                if img is None:
                    print(f"unreadable image: {path}", file=sys.stderr)
                    continue
                msg = bridge.cv2_to_imgmsg(img, encoding="mono8")
                msg.header.seq = seq
                msg.header.stamp = ns_to_time(t_ns)
                msg.header.frame_id = cam
                bag.write(f"/{cam}/image_raw", msg, msg.header.stamp)
            print(f"{cam}: {len(frames)} images")
    print(f"wrote {args.out_bag}")


if __name__ == "__main__":
    main()
