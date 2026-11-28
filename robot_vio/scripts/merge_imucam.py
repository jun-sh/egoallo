#!/usr/bin/env python3
"""Merge two per-pair Kalibr IMU-camera results into one 4-camera rig.

The front and back stereo pairs do not see the target at the same time, so
Kalibr cannot calibrate all four cameras in one graph. Instead each pair is
calibrated against the shared IMU, and the IMU links them:
    T_c2_c1 = T_c2_imu * inv(T_c1_imu)

Writes into <out_dir>:
  camchain-imucam-4cam.yaml   Kalibr format (T_cam_imu, T_cn_cnm1), for reference
  kalibr_imucam_chain.yaml    OpenVINS format (T_imu_cam, OpenCV %YAML:1.0)
  kalibr_imu_chain.yaml       OpenVINS IMU noise file (from the Kalibr imu.yaml)
"""
import argparse
from pathlib import Path

import numpy as np
import yaml


def load(path):
    with open(path) as f:
        return yaml.safe_load(f)


def T(m):
    return np.array(m, dtype=float).reshape(4, 4)


def fmt_mat(M, indent):
    pad = " " * indent
    return "\n".join(f"{pad}- [{', '.join(f'{v:.12g}' for v in row)}]" for row in M)


def fmt_list(v):
    return "[" + ", ".join(f"{float(x):.12g}" if not isinstance(x, int) else str(x) for x in v) + "]"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("front", help="Kalibr *-camchain-imucam.yaml of the front pair (physical cam0, cam1)")
    ap.add_argument("back", help="Kalibr *-camchain-imucam.yaml of the back pair (physical cam2, cam3)")
    ap.add_argument("imu", help="Kalibr imu.yaml used for both runs")
    ap.add_argument("out_dir", type=Path)
    args = ap.parse_args()

    front, back, imu = load(args.front), load(args.back), load(args.imu)
    cams = [front["cam0"], front["cam1"], back["cam0"], back["cam1"]]
    for i, c in enumerate(cams):
        if "T_cam_imu" not in c:
            raise SystemExit(f"cam{i}: missing T_cam_imu, is this an imucam (not camchain) file?")

    T_ci = [T(c["T_cam_imu"]) for c in cams]
    T_ic = [np.linalg.inv(t) for t in T_ci]

    # Sanity report: baselines and time shifts.
    for a, b, name in ((0, 1, "front"), (2, 3, "back")):
        print(f"{name} baseline: {np.linalg.norm(T_ic[a][:3, 3] - T_ic[b][:3, 3]) * 100:.2f} cm")
    print(f"front<->back distance: {np.linalg.norm(T_ic[0][:3, 3] - T_ic[2][:3, 3]) * 100:.2f} cm")
    shifts = [float(c.get("timeshift_cam_imu", 0.0)) for c in cams]
    print("timeshift_cam_imu [ms]:", ", ".join(f"{s * 1e3:.3f}" for s in shifts))
    if max(shifts) - min(shifts) > 1e-3:
        print("WARNING: per-camera time shifts differ by >1 ms; cameras are likely not hardware-synced.")

    args.out_dir.mkdir(parents=True, exist_ok=True)
    overlaps = {0: [1], 1: [0], 2: [3], 3: [2]}

    # Kalibr-format 4-camera chain.
    kalibr = {}
    for i, c in enumerate(cams):
        d = {k: v for k, v in c.items() if k not in ("T_cn_cnm1", "cam_overlaps")}
        d["T_cam_imu"] = T_ci[i].tolist()
        d["cam_overlaps"] = overlaps[i]
        d["rostopic"] = f"/cam{i}/image_raw"
        if i > 0:
            d["T_cn_cnm1"] = (T_ci[i] @ T_ic[i - 1]).tolist()
        kalibr[f"cam{i}"] = d
    with open(args.out_dir / "camchain-imucam-4cam.yaml", "w") as f:
        yaml.safe_dump(kalibr, f, default_flow_style=None, sort_keys=False)

    # OpenVINS imucam chain (OpenCV FileStorage YAML).
    lines = ["%YAML:1.0", ""]
    for i, c in enumerate(cams):
        lines += [
            f"cam{i}:",
            "  T_imu_cam: # rotation from camera to IMU R_CtoI, position of camera in IMU p_CinI",
            fmt_mat(T_ic[i], 4),
            f"  cam_overlaps: {fmt_list(overlaps[i])}",
            f"  camera_model: {c.get('camera_model', 'pinhole')}",
            f"  distortion_coeffs: {fmt_list(c['distortion_coeffs'])}",
            f"  distortion_model: {c['distortion_model']}",
            f"  intrinsics: {fmt_list(c['intrinsics'])}",
            f"  resolution: {fmt_list([int(x) for x in c['resolution']])}",
            f"  rostopic: /cam{i}/image_raw",
            f"  timeshift_cam_imu: {shifts[i]:.12g}",
            "",
        ]
    (args.out_dir / "kalibr_imucam_chain.yaml").write_text("\n".join(lines))

    # OpenVINS IMU file.
    imu0 = imu.get("imu0", imu)
    imu_lines = [
        "%YAML:1.0", "",
        "imu0:",
        "  T_i_b:",
        fmt_mat(np.eye(4), 4),
        f"  accelerometer_noise_density: {float(imu0['accelerometer_noise_density']):.12g}",
        f"  accelerometer_random_walk: {float(imu0['accelerometer_random_walk']):.12g}",
        f"  gyroscope_noise_density: {float(imu0['gyroscope_noise_density']):.12g}",
        f"  gyroscope_random_walk: {float(imu0['gyroscope_random_walk']):.12g}",
        f"  rostopic: {imu0.get('rostopic', '/imu0')}",
        "  time_offset: 0.0",
        f"  update_rate: {float(imu0['update_rate']):.12g}",
        # OpenVINS >= 2.7 requires the IMU intrinsic matrices even for an ideal
        # ("calibrated") IMU; identity scale/misalignment, zero g-sensitivity.
        '  model: "calibrated"',
    ]
    for name, M in (("Tw", np.eye(3)), ("R_IMUtoGYRO", np.eye(3)), ("Ta", np.eye(3)),
                    ("R_IMUtoACC", np.eye(3)), ("Tg", np.zeros((3, 3)))):
        imu_lines += [f"  {name}:", fmt_mat(M, 4)]
    imu_lines.append("")
    (args.out_dir / "kalibr_imu_chain.yaml").write_text("\n".join(imu_lines))
    print(f"wrote {args.out_dir}/{{camchain-imucam-4cam,kalibr_imucam_chain,kalibr_imu_chain}}.yaml")


if __name__ == "__main__":
    main()
