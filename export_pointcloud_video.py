#!/usr/bin/env python3
import argparse
from pathlib import Path
from typing import List, Tuple

import cv2
import numpy as np
import ros2_numpy as rnp
import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2


def _open_reader(bag_dir: str) -> rosbag2_py.SequentialReader:
    reader = rosbag2_py.SequentialReader()
    storage_options = rosbag2_py.StorageOptions(uri=bag_dir, storage_id="sqlite3")
    converter_options = rosbag2_py.ConverterOptions(
        input_serialization_format="cdr",
        output_serialization_format="cdr",
    )
    reader.open(storage_options, converter_options)
    return reader


def _compute_fps(stamps: List[float], default_fps: float) -> float:
    if len(stamps) < 2:
        return default_fps
    diffs = np.diff(np.asarray(stamps, dtype=np.float64))
    diffs = diffs[np.isfinite(diffs) & (diffs > 1e-6)]
    if diffs.size == 0:
        return default_fps
    fps = 1.0 / float(np.median(diffs))
    return max(1.0, min(60.0, fps))


def _pc2_xyz(msg: PointCloud2) -> np.ndarray:
    pc = rnp.numpify(msg)
    if isinstance(pc, dict):
        if "xyz" in pc:
            xyz = np.asarray(pc["xyz"], dtype=np.float32)
            if xyz.ndim == 2 and xyz.shape[1] >= 3:
                pts = xyz[:, :3]
            elif xyz.ndim == 1 and xyz.size % 3 == 0:
                pts = xyz.reshape(-1, 3)
            else:
                return np.zeros((0, 3), dtype=np.float32)
        elif all(k in pc for k in ("x", "y", "z")):
            pts = np.column_stack(
                (
                    np.asarray(pc["x"], dtype=np.float32).reshape(-1),
                    np.asarray(pc["y"], dtype=np.float32).reshape(-1),
                    np.asarray(pc["z"], dtype=np.float32).reshape(-1),
                )
            )
        else:
            return np.zeros((0, 3), dtype=np.float32)
    else:
        if not hasattr(pc, "dtype") or pc.dtype.names is None:
            return np.zeros((0, 3), dtype=np.float32)
        if not all(k in pc.dtype.names for k in ("x", "y", "z")):
            return np.zeros((0, 3), dtype=np.float32)
        pts = np.stack([pc["x"], pc["y"], pc["z"]], axis=-1).astype(np.float32, copy=False)
    good = np.isfinite(pts).all(axis=1)
    return pts[good]


def _extract_frames(bag_dir: str, topic: str) -> Tuple[List[np.ndarray], List[float]]:
    reader = _open_reader(bag_dir)
    frames: List[np.ndarray] = []
    stamps: List[float] = []
    while reader.has_next():
        topic_name, data, _ = reader.read_next()
        if topic_name != topic:
            continue
        msg = deserialize_message(data, PointCloud2)
        pts = _pc2_xyz(msg)
        if pts.shape[0] == 0:
            continue
        frames.append(pts)
        stamps.append(float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9)
    return frames, stamps


def _render(
    frames: List[np.ndarray],
    out_path: Path,
    fps: float,
    width: int,
    height: int,
    meters_per_half: float,
    z_clip: float,
) -> None:
    writer = cv2.VideoWriter(
        str(out_path),
        cv2.VideoWriter_fourcc(*"mp4v"),
        fps,
        (width, height),
        True,
    )
    if not writer.isOpened():
        raise RuntimeError(f"Failed to open writer: {out_path}")

    m = float(meters_per_half)
    for pts in frames:
        # top-down: x forward, y left/right
        x = pts[:, 0]
        y = pts[:, 1]
        z = pts[:, 2]
        keep = (np.abs(x) <= m) & (np.abs(y) <= m) & (np.abs(z) <= z_clip)
        x = x[keep]
        y = y[keep]
        z = z[keep]

        img = np.zeros((height, width, 3), dtype=np.uint8)
        # axes
        cv2.line(img, (width // 2, 0), (width // 2, height - 1), (40, 40, 40), 1)
        cv2.line(img, (0, height // 2), (width - 1, height // 2), (40, 40, 40), 1)

        if x.size > 0:
            # map meters -> pixels
            u = ((y / (2 * m) + 0.5) * (width - 1)).astype(np.int32)
            v = ((-x / (2 * m) + 0.5) * (height - 1)).astype(np.int32)
            good = (u >= 0) & (u < width) & (v >= 0) & (v < height)
            u = u[good]
            v = v[good]
            z = z[good]

            # color by z (blue low -> red high)
            zmin = np.percentile(z, 5) if z.size else -1.0
            zmax = np.percentile(z, 95) if z.size else 1.0
            if zmax <= zmin:
                zmax = zmin + 1e-3
            zn = np.clip((z - zmin) / (zmax - zmin), 0.0, 1.0)
            colors = cv2.applyColorMap((zn * 255).astype(np.uint8), cv2.COLORMAP_TURBO)
            for i in range(u.size):
                img[v[i], u[i]] = colors[i, 0]

        writer.write(img)

    writer.release()


def main() -> None:
    ap = argparse.ArgumentParser(description="Export top-down pointcloud video from bag.")
    ap.add_argument("--bag", required=True)
    ap.add_argument("--topic", default="/livox/lidar")
    ap.add_argument("--out", required=True)
    ap.add_argument("--fps", type=float, default=0.0)
    ap.add_argument("--width", type=int, default=960)
    ap.add_argument("--height", type=int, default=960)
    ap.add_argument("--meters-half", type=float, default=10.0)
    ap.add_argument("--z-clip", type=float, default=5.0)
    args = ap.parse_args()

    bag_dir = str(Path(args.bag).resolve())
    out_path = Path(args.out).resolve()
    out_path.parent.mkdir(parents=True, exist_ok=True)

    frames, stamps = _extract_frames(bag_dir, args.topic)
    if not frames:
        raise RuntimeError(f"No PointCloud2 frames on topic '{args.topic}'.")
    fps = args.fps if args.fps > 0.0 else _compute_fps(stamps, default_fps=10.0)
    _render(
        frames,
        out_path,
        fps=fps,
        width=max(128, args.width),
        height=max(128, args.height),
        meters_per_half=max(1.0, args.meters_half),
        z_clip=max(0.1, args.z_clip),
    )
    print(f"Saved pointcloud video: {out_path}")
    print(f"Frames: {len(frames)}, fps: {fps:.2f}, size: {max(128, args.width)}x{max(128, args.height)}")


if __name__ == "__main__":
    main()
