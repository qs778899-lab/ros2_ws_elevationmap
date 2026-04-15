#!/usr/bin/env python3
import argparse
from pathlib import Path
from typing import List, Tuple

import cv2
import numpy as np
import rosbag2_py
from grid_map_msgs.msg import GridMap
from rclpy.serialization import deserialize_message


def _open_reader(bag_dir: str) -> rosbag2_py.SequentialReader:
    reader = rosbag2_py.SequentialReader()
    storage_options = rosbag2_py.StorageOptions(uri=bag_dir, storage_id="sqlite3")
    converter_options = rosbag2_py.ConverterOptions(
        input_serialization_format="cdr",
        output_serialization_format="cdr",
    )
    reader.open(storage_options, converter_options)
    return reader


def _extract_elevation_frames(
    bag_dir: str, topic: str, layer_name: str
) -> Tuple[List[np.ndarray], List[float]]:
    reader = _open_reader(bag_dir)
    frames: List[np.ndarray] = []
    stamps: List[float] = []

    while reader.has_next():
        topic_name, data, _ = reader.read_next()
        if topic_name != topic:
            continue
        msg = deserialize_message(data, GridMap)
        if layer_name not in msg.layers:
            continue
        layer_idx = msg.layers.index(layer_name)
        arr = np.asarray(msg.data[layer_idx].data, dtype=np.float32)
        if arr.size == 0:
            continue

        cols = int(msg.data[layer_idx].layout.dim[0].size) if msg.data[layer_idx].layout.dim else 0
        rows = int(msg.data[layer_idx].layout.dim[1].size) if len(msg.data[layer_idx].layout.dim) > 1 else 0
        if cols <= 0 or rows <= 0 or cols * rows != arr.size:
            # Fallback: infer square if layout is malformed.
            side = int(np.sqrt(arr.size))
            if side * side != arr.size:
                continue
            cols, rows = side, side

        # GridMap uses column-major style metadata (col,row). Convert to image [row, col].
        frame = arr.reshape((cols, rows)).T
        frames.append(frame)
        stamp = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9
        stamps.append(stamp)

    return frames, stamps


def _compute_fps(stamps: List[float], default_fps: float) -> float:
    if len(stamps) < 2:
        return default_fps
    diffs = np.diff(np.asarray(stamps, dtype=np.float64))
    diffs = diffs[np.isfinite(diffs) & (diffs > 1e-6)]
    if diffs.size == 0:
        return default_fps
    fps = 1.0 / float(np.median(diffs))
    return max(1.0, min(60.0, fps))


def _render_video(
    frames: List[np.ndarray],
    out_path: Path,
    fps: float,
    scale: int,
    z_min: float | None,
    z_max: float | None,
) -> None:
    valid = np.concatenate([f[np.isfinite(f)] for f in frames if np.isfinite(f).any()])
    if valid.size == 0:
        raise RuntimeError("All elevation values are NaN; cannot render map video.")

    if z_min is None or z_max is None:
        vmin = float(np.percentile(valid, 2))
        vmax = float(np.percentile(valid, 98))
        if not np.isfinite(vmin) or not np.isfinite(vmax) or vmin >= vmax:
            vmin, vmax = float(np.min(valid)), float(np.max(valid) + 1e-6)
    else:
        vmin = float(z_min)
        vmax = float(z_max)
        if vmax <= vmin:
            raise RuntimeError(f"Invalid fixed color range: z_max({vmax}) <= z_min({vmin})")

    h, w = frames[0].shape
    out_w = int(w * scale)
    out_h = int(h * scale)
    writer = cv2.VideoWriter(
        str(out_path),
        cv2.VideoWriter_fourcc(*"mp4v"),
        fps,
        (out_w, out_h),
        True,
    )
    if not writer.isOpened():
        raise RuntimeError(f"Failed to open video writer: {out_path}")

    for frame in frames:
        f = frame.copy()
        nan_mask = ~np.isfinite(f)
        f[nan_mask] = vmin
        norm = np.clip((f - vmin) / (vmax - vmin), 0.0, 1.0)
        img_u8 = (norm * 255.0).astype(np.uint8)
        color = cv2.applyColorMap(img_u8, cv2.COLORMAP_TURBO)
        color[nan_mask] = (0, 0, 0)
        if scale > 1:
            color = cv2.resize(color, (out_w, out_h), interpolation=cv2.INTER_NEAREST)
        writer.write(color)

    writer.release()


def main() -> None:
    parser = argparse.ArgumentParser(description="Export pure elevation-map video from bag.")
    parser.add_argument("--bag", required=True, help="Bag directory path")
    parser.add_argument(
        "--topic",
        default="/elevation_mapping_node/elevation_map_raw",
        help="GridMap topic",
    )
    parser.add_argument("--layer", default="elevation", help="Layer name")
    parser.add_argument("--out", required=True, help="Output mp4 path")
    parser.add_argument("--fps", type=float, default=0.0, help="Override FPS (0 = auto)")
    parser.add_argument("--scale", type=int, default=4, help="Integer upscale factor for output resolution")
    parser.add_argument("--z-min", type=float, default=None, help="Fixed lower bound for colormap")
    parser.add_argument("--z-max", type=float, default=None, help="Fixed upper bound for colormap")
    args = parser.parse_args()

    bag_dir = str(Path(args.bag).resolve())
    out_path = Path(args.out).resolve()
    out_path.parent.mkdir(parents=True, exist_ok=True)

    frames, stamps = _extract_elevation_frames(bag_dir, args.topic, args.layer)
    if not frames:
        raise RuntimeError(f"No frames found on topic '{args.topic}' with layer '{args.layer}'.")

    fps = args.fps if args.fps > 0.0 else _compute_fps(stamps, default_fps=5.0)
    scale = max(1, int(args.scale))
    _render_video(frames, out_path, fps, scale, args.z_min, args.z_max)
    print(f"Saved pure elevation-map video: {out_path}")
    print(
        f"Frames: {len(frames)}, fps: {fps:.2f}, "
        f"size: {frames[0].shape[1] * scale}x{frames[0].shape[0] * scale}"
    )


if __name__ == "__main__":
    main()
