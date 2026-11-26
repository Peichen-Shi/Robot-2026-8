#!/usr/bin/env python3
"""Convert an LDSO TUM trajectory from the EuRoC cam0 frame to body/IMU frame."""

from __future__ import annotations

import argparse
from pathlib import Path
import re

import numpy as np
from scipy.spatial.transform import Rotation


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("trajectory", type=Path, help="normalized 8-column LDSO TUM file")
    parser.add_argument("cam0_sensor_yaml", type=Path, help="EuRoC cam0/sensor.yaml")
    parser.add_argument("output", type=Path)
    args = parser.parse_args()

    yaml_text = args.cam0_sensor_yaml.read_text(encoding="utf-8")
    match = re.search(r"T_BS:.*?data:\s*\[(.*?)\]", yaml_text, flags=re.DOTALL)
    if not match:
        raise RuntimeError("could not find T_BS data in the camera YAML")
    values = [float(value) for value in re.findall(r"[-+0-9.eE]+", match.group(1))]
    if len(values) != 16:
        raise RuntimeError(f"T_BS must contain 16 values, got {len(values)}")
    t_body_cam = np.asarray(values, dtype=float).reshape(4, 4)
    t_cam_body = np.linalg.inv(t_body_cam)

    rows = np.loadtxt(args.trajectory, ndmin=2)
    if rows.shape[1] != 8:
        raise RuntimeError(f"expected 8 columns, got {rows.shape[1]}")

    converted = np.empty_like(rows)
    converted[:, 0] = rows[:, 0]
    for index, row in enumerate(rows):
        t_world_cam = np.eye(4)
        t_world_cam[:3, :3] = Rotation.from_quat(row[4:8]).as_matrix()
        t_world_cam[:3, 3] = row[1:4]
        t_world_body = t_world_cam @ t_cam_body
        converted[index, 1:4] = t_world_body[:3, 3]
        converted[index, 4:8] = Rotation.from_matrix(t_world_body[:3, :3]).as_quat()

    args.output.parent.mkdir(parents=True, exist_ok=True)
    np.savetxt(args.output, converted, fmt="%.15g")


if __name__ == "__main__":
    main()
