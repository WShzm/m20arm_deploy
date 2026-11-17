#!/usr/bin/env python3
"""Parse and visualize an HDF5 robot episode."""

from __future__ import annotations

import argparse
import csv
import json
import math
import re
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import cv2
import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

try:
    import h5py
except ImportError as exc:
    raise SystemExit(
        "Missing dependency: h5py\n"
        "Install it with:\n"
        "  python3 -m pip install --user h5py"
    ) from exc


SCRIPT_PATH = Path(__file__).resolve()
RL_DEPLOY_DIR = SCRIPT_PATH.parents[1]
DEFAULT_OUTPUT_ROOT = RL_DEPLOY_DIR.parent / "record_data" / "hdf5_visualizations"
DEFAULT_HDF5 = Path("/data/record_data_20260507_111142/episode_1.hdf5")


@dataclass
class DatasetInfo:
    path: str
    shape: tuple[int, ...]
    dtype: str
    nbytes: int
    compression: str | None
    chunks: tuple[int, ...] | None
    kind: str
    attrs: dict[str, Any]
    stats: dict[str, Any] | None = None


def jsonable(value: Any) -> Any:
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, np.generic):
        return value.item()
    if isinstance(value, bytes):
        return value.decode("utf-8", errors="replace")
    if isinstance(value, (list, tuple)):
        return [jsonable(item) for item in value]
    if isinstance(value, dict):
        return {str(key): jsonable(val) for key, val in value.items()}
    return value


def safe_name(name: str) -> str:
    name = name.strip("/")
    name = name.replace("/", "__")
    return re.sub(r"[^A-Za-z0-9_.-]+", "_", name) or "root"


def format_bytes(value: int) -> str:
    size = float(value)
    for unit in ["B", "KB", "MB", "GB"]:
        if size < 1024.0 or unit == "GB":
            return f"{size:.1f}{unit}"
        size /= 1024.0
    return f"{size:.1f}GB"


def dataset_nbytes(dataset: h5py.Dataset) -> int:
    if dataset.shape is None:
        return 0
    return int(np.prod(dataset.shape, dtype=np.int64)) * dataset.dtype.itemsize


def dataset_attrs(dataset: h5py.Dataset) -> dict[str, Any]:
    return {str(key): jsonable(value) for key, value in dataset.attrs.items()}


def group_attrs(group: h5py.Group) -> dict[str, Any]:
    return {str(key): jsonable(value) for key, value in group.attrs.items()}


def sibling_dataset(file_handle: h5py.File, dataset_path: str, suffix: str) -> h5py.Dataset | None:
    parent, _, base = dataset_path.rpartition("/")
    candidate = f"{parent}/{base}{suffix}" if parent else f"{base}{suffix}"
    if candidate in file_handle and isinstance(file_handle[candidate], h5py.Dataset):
        return file_handle[candidate]
    return None


def encoded_frame_count(file_handle: h5py.File, path: str, dataset: h5py.Dataset) -> int:
    len_dataset = sibling_dataset(file_handle, path, "_len")
    if len_dataset is not None and len_dataset.ndim == 1:
        return int(len_dataset.shape[0])
    return int(dataset.shape[0]) if dataset.ndim >= 1 else 0


def is_numeric(dataset: h5py.Dataset) -> bool:
    return np.issubdtype(dataset.dtype, np.number) or np.issubdtype(dataset.dtype, np.bool_)


def is_encoded_image_dataset(file_handle: h5py.File, path: str, dataset: h5py.Dataset) -> bool:
    if dataset.dtype != np.uint8:
        return False

    len_dataset = sibling_dataset(file_handle, path, "_len")
    offset_dataset = sibling_dataset(file_handle, path, "_offset")
    if dataset.ndim == 1 and len_dataset is not None and offset_dataset is not None:
        return (
            len_dataset.ndim == 1
            and offset_dataset.ndim == 1
            and len_dataset.shape[0] == offset_dataset.shape[0]
        )

    if dataset.ndim != 2:
        return False
    if len_dataset is not None and len_dataset.shape[:1] == dataset.shape[:1]:
        return True

    sample = np.asarray(dataset[0, :16], dtype=np.uint8)
    return sample[:3].tolist() in ([0xFF, 0xD8, 0xFF], [0x89, 0x50, 0x4E])


def decode_encoded_frame(
    file_handle: h5py.File,
    path: str,
    dataset: h5py.Dataset,
    index: int,
) -> np.ndarray | None:
    len_dataset = sibling_dataset(file_handle, path, "_len")
    offset_dataset = sibling_dataset(file_handle, path, "_offset")
    if dataset.ndim == 1 and len_dataset is not None and offset_dataset is not None:
        length = int(len_dataset[index])
        offset = int(offset_dataset[index])
        if length <= 0:
            return None
        encoded = np.asarray(dataset[offset : offset + length], dtype=np.uint8)
    else:
        length = int(len_dataset[index]) if len_dataset is not None else dataset.shape[1]
        if length <= 0:
            return None
        encoded = np.asarray(dataset[index, :length], dtype=np.uint8)

    image = cv2.imdecode(encoded, cv2.IMREAD_UNCHANGED)
    if image is None:
        return None
    if image.ndim == 2:
        image = cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)
    if image.shape[2] == 4:
        image = cv2.cvtColor(image, cv2.COLOR_BGRA2BGR)
    return image


def looks_like_depth_dataset(path: str, dataset: h5py.Dataset) -> bool:
    name = path.lower()
    return (
        "depth" in name
        and dataset.ndim == 2
        and dataset.shape[0] > 1
        and np.issubdtype(dataset.dtype, np.integer)
    )


def infer_depth_shape(
    dataset: h5py.Dataset,
    encoded_image_shapes: dict[str, tuple[int, int]],
    dataset_path: str,
    args: argparse.Namespace,
) -> tuple[int, int] | None:
    if args.depth_height and args.depth_width:
        return args.depth_height, args.depth_width

    parent = dataset_path.rpartition("/")[0]
    if parent in encoded_image_shapes:
        height, width = encoded_image_shapes[parent]
        if height * width == dataset.shape[1]:
            return height, width

    common_shapes = [(480, 640), (720, 1280), (360, 640), (240, 424), (640, 480)]
    for height, width in common_shapes:
        if height * width == dataset.shape[1]:
            return height, width

    side = int(math.sqrt(dataset.shape[1]))
    if side * side == dataset.shape[1]:
        return side, side
    return None


def sample_indices(length: int, count: int) -> list[int]:
    if length <= 0:
        return []
    if count <= 1:
        return [0]
    count = min(length, count)
    return sorted(set(np.linspace(0, length - 1, count, dtype=int).tolist()))


def numeric_stats(dataset: h5py.Dataset, max_values: int) -> dict[str, Any]:
    total = int(np.prod(dataset.shape, dtype=np.int64)) if dataset.shape else 1
    sampled = total > max_values

    if dataset.shape and sampled:
        first_dim = dataset.shape[0]
        rows = max(1, max_values // max(1, int(np.prod(dataset.shape[1:], dtype=np.int64))))
        indices = sample_indices(first_dim, rows)
        data = np.asarray(dataset[indices])
    else:
        data = np.asarray(dataset[()])

    data = data.astype(np.float64, copy=False)
    finite = data[np.isfinite(data)]
    if finite.size == 0:
        return {"sampled": sampled, "finite_count": 0}

    return {
        "sampled": sampled,
        "finite_count": int(finite.size),
        "min": float(np.min(finite)),
        "max": float(np.max(finite)),
        "mean": float(np.mean(finite)),
        "std": float(np.std(finite)),
    }


def load_time_axis(file_handle: h5py.File, length: int) -> np.ndarray:
    if "metadata/timestamps" in file_handle:
        timestamps = np.asarray(file_handle["metadata/timestamps"][:], dtype=np.float64)
        if timestamps.shape[0] == length:
            timestamps = timestamps - timestamps[0]
            if np.nanmax(np.abs(timestamps)) > 10000:
                timestamps = timestamps / 1000.0
            return timestamps
    return np.arange(length, dtype=np.float64)


def plot_numeric_dataset(
    file_handle: h5py.File,
    path: str,
    dataset: h5py.Dataset,
    out_dir: Path,
    dims_per_page: int,
) -> list[Path]:
    data = np.asarray(dataset[:])
    if data.ndim == 0:
        return []
    if data.ndim > 2:
        return []

    out_dir.mkdir(parents=True, exist_ok=True)
    x = load_time_axis(file_handle, data.shape[0])
    y_label = "value"
    x_label = "time (s)" if "metadata/timestamps" in file_handle else "index"
    outputs: list[Path] = []

    if data.ndim == 1:
        fig, ax = plt.subplots(figsize=(12, 4))
        ax.plot(x, data)
        ax.set_title(path)
        ax.set_xlabel(x_label)
        ax.set_ylabel(y_label)
        ax.grid(True, alpha=0.3)
        fig.tight_layout()
        output = out_dir / f"{safe_name(path)}.png"
        fig.savefig(output, dpi=150)
        plt.close(fig)
        outputs.append(output)
        return outputs

    dim_count = data.shape[1]
    for start in range(0, dim_count, dims_per_page):
        end = min(start + dims_per_page, dim_count)
        cols = min(4, end - start)
        rows = math.ceil((end - start) / cols)
        fig, axes = plt.subplots(rows, cols, figsize=(4 * cols, 2.4 * rows), squeeze=False)
        for plot_index, dim in enumerate(range(start, end)):
            ax = axes[plot_index // cols][plot_index % cols]
            ax.plot(x, data[:, dim], linewidth=1.0)
            ax.set_title(f"{path}[{dim}]")
            ax.grid(True, alpha=0.3)
        for plot_index in range(end - start, rows * cols):
            axes[plot_index // cols][plot_index % cols].axis("off")
        fig.tight_layout()
        suffix = f"_dims_{start:02d}_{end - 1:02d}" if dim_count > dims_per_page else ""
        output = out_dir / f"{safe_name(path)}{suffix}.png"
        fig.savefig(output, dpi=150)
        plt.close(fig)
        outputs.append(output)

    return outputs


def export_numeric_csv(path: str, dataset: h5py.Dataset, out_dir: Path, max_cells: int) -> Path | None:
    if dataset.ndim > 2 or not is_numeric(dataset):
        return None
    cells = int(np.prod(dataset.shape, dtype=np.int64)) if dataset.shape else 1
    if cells > max_cells:
        return None

    out_dir.mkdir(parents=True, exist_ok=True)
    output = out_dir / f"{safe_name(path)}.csv"
    data = np.asarray(dataset[()])

    with output.open("w", newline="") as fp:
        writer = csv.writer(fp)
        if data.ndim == 0:
            writer.writerow(["value"])
            writer.writerow([jsonable(data)])
        elif data.ndim == 1:
            writer.writerow(["index", "value"])
            for index, value in enumerate(data):
                writer.writerow([index, jsonable(value)])
        else:
            writer.writerow(["index", *[f"dim_{idx}" for idx in range(data.shape[1])]])
            for index, row in enumerate(data):
                writer.writerow([index, *[jsonable(value) for value in row]])

    return output


def save_encoded_image_samples(
    file_handle: h5py.File,
    path: str,
    dataset: h5py.Dataset,
    out_dir: Path,
    frame_count: int,
) -> tuple[list[Path], tuple[int, int] | None]:
    output_dir = out_dir / safe_name(path)
    output_dir.mkdir(parents=True, exist_ok=True)
    outputs: list[Path] = []
    first_shape: tuple[int, int] | None = None

    for index in sample_indices(encoded_frame_count(file_handle, path, dataset), frame_count):
        image = decode_encoded_frame(file_handle, path, dataset, index)
        if image is None:
            continue
        first_shape = first_shape or (image.shape[0], image.shape[1])
        output = output_dir / f"frame_{index:06d}.jpg"
        cv2.imwrite(str(output), image)
        outputs.append(output)

    return outputs, first_shape


def save_encoded_image_video(
    file_handle: h5py.File,
    path: str,
    dataset: h5py.Dataset,
    out_dir: Path,
    fps: float,
) -> Path | None:
    output = out_dir / f"{safe_name(path)}.mp4"
    out_dir.mkdir(parents=True, exist_ok=True)
    writer: cv2.VideoWriter | None = None

    try:
        for index in range(encoded_frame_count(file_handle, path, dataset)):
            image = decode_encoded_frame(file_handle, path, dataset, index)
            if image is None:
                continue
            if writer is None:
                height, width = image.shape[:2]
                writer = cv2.VideoWriter(
                    str(output),
                    cv2.VideoWriter_fourcc(*"mp4v"),
                    fps,
                    (width, height),
                )
                if not writer.isOpened():
                    writer.release()
                    return None
            writer.write(image)
    finally:
        if writer is not None:
            writer.release()

    return output if output.exists() else None


def depth_to_color(depth: np.ndarray, clip_min: float, clip_max: float) -> np.ndarray:
    clipped = np.clip(depth.astype(np.float32), clip_min, clip_max)
    if clip_max <= clip_min:
        normalized = np.zeros_like(clipped, dtype=np.uint8)
    else:
        normalized = ((clipped - clip_min) * 255.0 / (clip_max - clip_min)).astype(np.uint8)
    color = cv2.applyColorMap(normalized, cv2.COLORMAP_TURBO)
    color[depth <= 0] = (0, 0, 0)
    return color


def depth_clip_range(dataset: h5py.Dataset, image_shape: tuple[int, int], sample_count: int) -> tuple[float, float]:
    values: list[np.ndarray] = []
    for index in sample_indices(dataset.shape[0], sample_count):
        depth = np.asarray(dataset[index]).reshape(image_shape)
        valid = depth[depth > 0]
        if valid.size:
            values.append(valid)
    if not values:
        return 0.0, 1.0
    merged = np.concatenate(values)
    return float(np.percentile(merged, 1)), float(np.percentile(merged, 99))


def save_depth_samples(
    path: str,
    dataset: h5py.Dataset,
    out_dir: Path,
    image_shape: tuple[int, int],
    frame_count: int,
) -> list[Path]:
    output_dir = out_dir / safe_name(path)
    output_dir.mkdir(parents=True, exist_ok=True)
    clip_min, clip_max = depth_clip_range(dataset, image_shape, frame_count)
    outputs: list[Path] = []

    for index in sample_indices(dataset.shape[0], frame_count):
        depth = np.asarray(dataset[index]).reshape(image_shape)
        color = depth_to_color(depth, clip_min, clip_max)
        output = output_dir / f"frame_{index:06d}.png"
        cv2.imwrite(str(output), color)
        outputs.append(output)

    return outputs


def save_depth_video(
    path: str,
    dataset: h5py.Dataset,
    out_dir: Path,
    image_shape: tuple[int, int],
    fps: float,
    sample_count: int,
) -> Path | None:
    output = out_dir / f"{safe_name(path)}.mp4"
    out_dir.mkdir(parents=True, exist_ok=True)
    clip_min, clip_max = depth_clip_range(dataset, image_shape, sample_count)
    height, width = image_shape
    writer = cv2.VideoWriter(
        str(output),
        cv2.VideoWriter_fourcc(*"mp4v"),
        fps,
        (width, height),
    )
    if not writer.isOpened():
        writer.release()
        return None

    try:
        for index in range(dataset.shape[0]):
            depth = np.asarray(dataset[index]).reshape(image_shape)
            writer.write(depth_to_color(depth, clip_min, clip_max))
    finally:
        writer.release()

    return output if output.exists() else None


def collect_datasets(file_handle: h5py.File) -> list[str]:
    paths: list[str] = []

    def visitor(name: str, obj: h5py.Dataset | h5py.Group) -> None:
        if isinstance(obj, h5py.Dataset):
            paths.append(name)

    file_handle.visititems(visitor)
    return paths


def write_summary_text(
    output: Path,
    hdf5_path: Path,
    script_path: Path,
    output_dir: Path,
    root_attrs: dict[str, Any],
    group_info: dict[str, dict[str, Any]],
    dataset_infos: list[DatasetInfo],
    generated: dict[str, list[str]],
) -> None:
    lines: list[str] = []
    lines.append(f"HDF5 file: {hdf5_path}")
    lines.append(f"Generated by: {script_path}")
    lines.append(f"Output directory: {output_dir}")
    lines.append(f"Root attrs: {json.dumps(root_attrs, ensure_ascii=False)}")
    lines.append("")
    lines.append("Groups:")
    for path, attrs in sorted(group_info.items()):
        lines.append(f"  /{path or ''} attrs={json.dumps(attrs, ensure_ascii=False)}")
    lines.append("")
    lines.append("Datasets:")
    for info in dataset_infos:
        lines.append(
            f"  {info.path}: shape={info.shape} dtype={info.dtype} "
            f"size={format_bytes(info.nbytes)} kind={info.kind} "
            f"chunks={info.chunks} compression={info.compression}"
        )
        if info.attrs:
            lines.append(f"    attrs={json.dumps(info.attrs, ensure_ascii=False)}")
        if info.stats:
            lines.append(f"    stats={json.dumps(info.stats, ensure_ascii=False)}")
    lines.append("")
    lines.append("Generated files:")
    for category, paths in generated.items():
        lines.append(f"  {category}: {len(paths)}")
        for path in paths[:30]:
            lines.append(f"    {path}")
        if len(paths) > 30:
            lines.append(f"    ... {len(paths) - 30} more")

    output.write_text("\n".join(lines) + "\n")


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Parse an HDF5 episode and export summaries, plots, images, and videos."
    )
    parser.add_argument(
        "hdf5_path",
        nargs="?",
        type=Path,
        default=DEFAULT_HDF5,
        help=f"HDF5 episode file. Default: {DEFAULT_HDF5}",
    )
    parser.add_argument(
        "--out-dir",
        type=Path,
        default=None,
        help=f"Output directory. Default: {DEFAULT_OUTPUT_ROOT}/<record>_<episode>",
    )
    parser.add_argument("--sample-frames", type=int, default=12, help="Image frames to save as samples.")
    parser.add_argument("--dims-per-page", type=int, default=16, help="Numeric plot dimensions per page.")
    parser.add_argument("--stats-max-values", type=int, default=500000, help="Max values read for stats.")
    parser.add_argument("--csv-max-cells", type=int, default=2000000, help="Max numeric cells exported to CSV.")
    parser.add_argument("--no-csv", action="store_true", help="Do not export small numeric datasets as CSV.")
    parser.add_argument("--no-video", action="store_true", help="Do not export image/depth videos.")
    parser.add_argument("--fps", type=float, default=None, help="Video FPS. Default: file attr fps or 30.")
    parser.add_argument("--depth-height", type=int, default=None, help="Override flattened depth image height.")
    parser.add_argument("--depth-width", type=int, default=None, help="Override flattened depth image width.")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    hdf5_path = args.hdf5_path.resolve()
    if not hdf5_path.exists():
        raise FileNotFoundError(hdf5_path)

    out_dir = args.out_dir
    if out_dir is None:
        out_dir = DEFAULT_OUTPUT_ROOT / f"{hdf5_path.parent.name}_{hdf5_path.stem}"
    out_dir.mkdir(parents=True, exist_ok=True)

    generated: dict[str, list[str]] = {
        "summary": [],
        "plots": [],
        "csv": [],
        "image_samples": [],
        "videos": [],
    }
    group_info: dict[str, dict[str, Any]] = {}
    dataset_infos: list[DatasetInfo] = []

    with h5py.File(hdf5_path, "r") as file_handle:
        root_attrs = group_attrs(file_handle)
        fps = float(args.fps or root_attrs.get("fps", 30) or 30)

        def group_visitor(name: str, obj: h5py.Dataset | h5py.Group) -> None:
            if isinstance(obj, h5py.Group):
                group_info[name] = group_attrs(obj)

        file_handle.visititems(group_visitor)

        dataset_paths = collect_datasets(file_handle)
        encoded_image_shapes: dict[str, tuple[int, int]] = {}

        for path in dataset_paths:
            dataset = file_handle[path]
            if is_encoded_image_dataset(file_handle, path, dataset):
                image = decode_encoded_frame(file_handle, path, dataset, 0)
                if image is not None:
                    encoded_image_shapes[path.rpartition("/")[0]] = image.shape[:2]

        for path in dataset_paths:
            dataset = file_handle[path]
            kind = "other"
            stats = None

            if is_encoded_image_dataset(file_handle, path, dataset):
                kind = "encoded_image"
                samples, _ = save_encoded_image_samples(
                    file_handle,
                    path,
                    dataset,
                    out_dir / "images",
                    args.sample_frames,
                )
                generated["image_samples"].extend(str(path) for path in samples)
                if not args.no_video:
                    video = save_encoded_image_video(file_handle, path, dataset, out_dir / "videos", fps)
                    if video:
                        generated["videos"].append(str(video))
            elif looks_like_depth_dataset(path, dataset):
                image_shape = infer_depth_shape(dataset, encoded_image_shapes, path, args)
                if image_shape:
                    kind = "depth_image"
                    samples = save_depth_samples(
                        path,
                        dataset,
                        out_dir / "images",
                        image_shape,
                        args.sample_frames,
                    )
                    generated["image_samples"].extend(str(path) for path in samples)
                    if not args.no_video:
                        video = save_depth_video(
                            path,
                            dataset,
                            out_dir / "videos",
                            image_shape,
                            fps,
                            args.sample_frames,
                        )
                        if video:
                            generated["videos"].append(str(video))
                stats = numeric_stats(dataset, args.stats_max_values)
            elif is_numeric(dataset):
                kind = "numeric"
                stats = numeric_stats(dataset, args.stats_max_values)
                if dataset.ndim in (1, 2):
                    for plot_path in plot_numeric_dataset(
                        file_handle,
                        path,
                        dataset,
                        out_dir / "plots",
                        args.dims_per_page,
                    ):
                        generated["plots"].append(str(plot_path))
                if not args.no_csv:
                    csv_path = export_numeric_csv(path, dataset, out_dir / "csv", args.csv_max_cells)
                    if csv_path:
                        generated["csv"].append(str(csv_path))

            dataset_infos.append(
                DatasetInfo(
                    path=path,
                    shape=tuple(int(dim) for dim in dataset.shape),
                    dtype=str(dataset.dtype),
                    nbytes=dataset_nbytes(dataset),
                    compression=dataset.compression,
                    chunks=dataset.chunks,
                    kind=kind,
                    attrs=dataset_attrs(dataset),
                    stats=stats,
                )
            )

    summary_json = out_dir / "summary.json"
    summary_txt = out_dir / "summary.txt"
    generated["summary"].extend([str(summary_json), str(summary_txt)])
    summary_payload = {
        "hdf5_path": str(hdf5_path),
        "generated_by": str(SCRIPT_PATH),
        "output_dir": str(out_dir),
        "root_attrs": root_attrs,
        "groups": group_info,
        "datasets": [jsonable(info.__dict__) for info in dataset_infos],
        "generated": generated,
    }
    summary_json.write_text(json.dumps(summary_payload, indent=2, ensure_ascii=False) + "\n")
    write_summary_text(summary_txt, hdf5_path, SCRIPT_PATH, out_dir, root_attrs, group_info, dataset_infos, generated)

    print(f"Output directory: {out_dir}")
    print(f"Summary: {summary_txt}")
    print(f"Datasets: {len(dataset_infos)}")
    print(f"Plots: {len(generated['plots'])}")
    print(f"CSV files: {len(generated['csv'])}")
    print(f"Image samples: {len(generated['image_samples'])}")
    print(f"Videos: {len(generated['videos'])}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
