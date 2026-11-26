#!/usr/bin/env python3
"""Extract stereo images from a EuRoC ROS1 bag into the ASL folder layout.

The EuRoC CSV/YAML metadata should be placed in the output tree separately.
This script uses the message header timestamps as the PNG filenames and checks
the extracted files against cam0/data.csv and cam1/data.csv when those files
are present.
"""

from __future__ import annotations

import argparse
import csv
from pathlib import Path

import cv2
import numpy as np
from rosbags.highlevel import AnyReader


CAMERA_TOPICS = {
    "/cam0/image_raw": "cam0",
    "/cam1/image_raw": "cam1",
}


def stamp_ns(header: object) -> int:
    stamp = getattr(header, "stamp")
    sec = int(getattr(stamp, "sec", getattr(stamp, "secs", 0)))
    nsec = int(
        getattr(stamp, "nanosec", getattr(stamp, "nsec", getattr(stamp, "nsecs", 0)))
    )
    return sec * 1_000_000_000 + nsec


def decode_image(msg: object) -> np.ndarray:
    height = int(getattr(msg, "height"))
    width = int(getattr(msg, "width"))
    step = int(getattr(msg, "step"))
    encoding = str(getattr(msg, "encoding")).lower()
    raw = np.asarray(getattr(msg, "data"), dtype=np.uint8)

    if encoding in {"mono8", "8uc1"}:
        return raw.reshape(height, step)[:, :width].copy()
    if encoding in {"rgb8", "bgr8"}:
        row = raw.reshape(height, step)[:, : width * 3]
        image = row.reshape(height, width, 3).copy()
        return cv2.cvtColor(image, cv2.COLOR_RGB2BGR) if encoding == "rgb8" else image
    raise ValueError(f"Unsupported image encoding: {encoding!r}")


def expected_filenames(csv_path: Path) -> list[str]:
    if not csv_path.exists():
        return []
    names: list[str] = []
    with csv_path.open(newline="", encoding="utf-8") as stream:
        for row in csv.reader(line for line in stream if not line.startswith("#")):
            if row:
                names.append(row[1].strip() if len(row) > 1 else f"{row[0].strip()}.png")
    return names


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("bag", type=Path)
    parser.add_argument("output_sequence", type=Path, help="Path ending in MH_01_easy")
    args = parser.parse_args()

    mav0 = args.output_sequence / "mav0"
    for camera in CAMERA_TOPICS.values():
        (mav0 / camera / "data").mkdir(parents=True, exist_ok=True)

    counts = {camera: 0 for camera in CAMERA_TOPICS.values()}
    expected_order = {
        camera: expected_filenames(mav0 / camera / "data.csv")
        for camera in CAMERA_TOPICS.values()
    }
    with AnyReader([args.bag]) as reader:
        selected = [c for c in reader.connections if c.topic in CAMERA_TOPICS]
        found = {c.topic for c in selected}
        missing_topics = set(CAMERA_TOPICS) - found
        if missing_topics:
            raise RuntimeError(f"Missing camera topics: {sorted(missing_topics)}")

        print("Camera connections:")
        for connection in selected:
            print(f"  {connection.topic}: {connection.msgtype} ({connection.msgcount} messages)")

        for connection, _, rawdata in reader.messages(connections=selected):
            msg = reader.deserialize(rawdata, connection.msgtype)
            camera = CAMERA_TOPICS[connection.topic]
            timestamp = stamp_ns(msg.header)
            index = counts[camera]
            filename = (
                expected_order[camera][index]
                if index < len(expected_order[camera])
                else f"{timestamp}.png"
            )
            destination = mav0 / camera / "data" / filename
            if not destination.exists():
                image = decode_image(msg)
                if not cv2.imwrite(str(destination), image):
                    raise IOError(f"Failed to write {destination}")
            counts[camera] += 1
            if counts[camera] % 250 == 0:
                print(f"{camera}: {counts[camera]} images")

    for camera, count in counts.items():
        folder = mav0 / camera / "data"
        actual = {path.name for path in folder.glob("*.png")}
        expected = set(expected_filenames(mav0 / camera / "data.csv"))
        print(f"{camera}: bag messages={count}, PNG files={len(actual)}")
        if expected:
            missing = expected - actual
            extra = actual - expected
            if missing or extra:
                raise RuntimeError(
                    f"{camera} verification failed: missing={len(missing)}, extra={len(extra)}"
                )
            print(f"{camera}: verified against data.csv ({len(expected)} entries)")


if __name__ == "__main__":
    main()
