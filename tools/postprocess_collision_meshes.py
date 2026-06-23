# -*- coding: utf-8 -*-
"""Generate validated single-convex collision meshes for an exported URDF."""

import argparse
import csv
import math
import os
import shutil
import sys
import tempfile
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, Iterable, List, Optional, Sequence, Tuple
from urllib.parse import unquote, urlparse
from xml.etree import ElementTree

try:
    import numpy as np
    import trimesh
    from scipy import ndimage
except ImportError as exc:  # pragma: no cover - exercised by the command line
    raise SystemExit(
        "Missing post-processing dependencies. Install them with: "
        "python -m pip install -r requirements-postprocess.txt\n{}".format(exc)
    )


FEATURE_STEP_MM = 0.5
MIN_VOLUME_RATIO = 0.60
MIN_EXTENT_RATIO = 0.70
CSV_FIELDS = [
    "mesh",
    "output_mesh",
    "input_faces",
    "output_faces",
    "requested_voxel_mm",
    "effective_voxel_mm",
    "requested_feature_mm",
    "selected_feature_mm",
    "attempts",
    "input_extents_mm",
    "processed_extents_mm",
    "filled_volume_mm3",
    "processed_volume_mm3",
    "volume_ratio",
    "connected_components",
    "watertight",
    "convex",
    "positive_volume",
    "euler_number",
    "degenerate_faces",
    "internal_shells",
    "status",
    "warning",
    "error",
    "elapsed_seconds",
]


@dataclass
class Settings:
    feature_size_mm: float = 3.0
    voxel_size_mm: float = 0.5
    collision_target_faces: int = 256
    max_voxels: int = 30_000_000
    output_suffix: str = "_collision_lowpoly"


@dataclass
class MeshTask:
    source_path: Path
    output_name: str
    scale_to_meters: float
    collision_elements: List[ElementTree.Element] = field(default_factory=list)


@dataclass
class ProcessResult:
    row: Dict[str, object]
    staged_path: Optional[Path] = None


def _vector_text(values: Sequence[float]) -> str:
    return " ".join("{:.6f}".format(float(value)) for value in values)


def _feature_schedule(maximum_mm: float) -> List[float]:
    maximum_mm = max(0.0, float(maximum_mm))
    values = []
    current = maximum_mm
    while current > 1e-9:
        values.append(round(current, 6))
        current -= FEATURE_STEP_MM
    values.append(0.0)
    return values


def _uniform_scale(mesh_element: ElementTree.Element) -> float:
    values = [float(value) for value in mesh_element.get("scale", "1 1 1").split()]
    if len(values) != 3 or any(value <= 0 for value in values):
        raise ValueError("mesh scale must contain three positive values")
    if max(values) - min(values) > 1e-12:
        raise ValueError("non-uniform mesh scale is not supported")
    return values[0]


def _resolve_mesh_path(urdf_dir: Path, filename: str) -> Path:
    if not filename:
        raise ValueError("collision mesh is missing its filename")
    if filename.startswith("package://"):
        raise ValueError("package:// mesh paths are not supported; use the exporter's relative paths")
    if filename.startswith("file://"):
        parsed = urlparse(filename)
        raw_path = unquote(parsed.path)
        if parsed.netloc:
            raw_path = "//{}{}".format(parsed.netloc, raw_path)
        if os.name == "nt" and raw_path.startswith("/") and len(raw_path) > 2 and raw_path[2] == ":":
            raw_path = raw_path[1:]
        return Path(raw_path).resolve()
    return (urdf_dir / Path(filename.replace("/", os.sep))).resolve()


def _load_mesh(path: Path):
    loaded = trimesh.load(str(path), force="mesh", process=False)
    if isinstance(loaded, trimesh.Scene):
        geometries = [geometry for geometry in loaded.geometry.values() if len(geometry.faces)]
        if not geometries:
            raise ValueError("STL scene contains no triangle geometry")
        mesh = trimesh.util.concatenate(geometries)
    else:
        mesh = loaded
    if not isinstance(mesh, trimesh.Trimesh) or len(mesh.faces) == 0:
        raise ValueError("STL contains no triangle mesh")
    mesh = mesh.copy()
    mesh.process(validate=True)
    mesh.merge_vertices()
    mesh.update_faces(mesh.nondegenerate_faces())
    mesh.remove_unreferenced_vertices()
    if len(mesh.vertices) < 4 or len(mesh.faces) < 4:
        raise ValueError("mesh is degenerate after cleanup")
    return mesh


def _effective_pitch(
    extents: np.ndarray,
    requested_pitch: float,
    maximum_feature_size: float,
    max_voxels: int,
) -> float:
    pitch = float(requested_pitch)
    if pitch <= 0:
        raise ValueError("voxel size must be positive")
    while True:
        padding = int(math.ceil(maximum_feature_size / max(2.0 * pitch, 1e-12))) + 3
        shape = np.ceil(extents / pitch).astype(np.int64) + 2 * padding + 5
        cells = int(np.prod(np.maximum(shape, 1), dtype=np.int64))
        if cells <= max_voxels:
            return pitch
        pitch *= max(1.05, (cells / float(max_voxels)) ** (1.0 / 3.0) * 1.02)


def _ball(radius: int) -> np.ndarray:
    if radius <= 0:
        return np.ones((1, 1, 1), dtype=bool)
    grid = np.ogrid[
        -radius:radius + 1,
        -radius:radius + 1,
        -radius:radius + 1,
    ]
    return (grid[0] ** 2 + grid[1] ** 2 + grid[2] ** 2) <= radius ** 2


def _occupied_extents(matrix: np.ndarray, pitch: float) -> Optional[np.ndarray]:
    indices = np.argwhere(matrix)
    if len(indices) == 0:
        return None
    return (indices.max(axis=0) - indices.min(axis=0) + 1).astype(float) * pitch


def _smooth_volume(base_matrix: np.ndarray, feature_mm: float, pitch: float):
    radius = int(math.ceil(feature_mm / max(2.0 * pitch, 1e-12)))
    padding = radius + 2
    matrix = np.pad(base_matrix, padding, mode="constant", constant_values=False)
    matrix = ndimage.binary_fill_holes(matrix)
    if radius > 0:
        structure = _ball(radius)
        matrix = ndimage.binary_closing(matrix, structure=structure)
        matrix = ndimage.binary_fill_holes(matrix)
        matrix = ndimage.binary_opening(matrix, structure=structure)
        matrix = ndimage.binary_closing(matrix, structure=structure)
        matrix = ndimage.binary_fill_holes(matrix)
    return np.asarray(matrix, dtype=bool), padding


def _boundary_points(matrix: np.ndarray, padding: int, transform: np.ndarray) -> np.ndarray:
    eroded = ndimage.binary_erosion(matrix, structure=ndimage.generate_binary_structure(3, 1))
    boundary = matrix & ~eroded
    indices = np.argwhere(boundary).astype(float)
    if len(indices) < 4:
        raise ValueError("processed voxel volume has fewer than four boundary points")
    indices -= float(padding)
    return trimesh.transform_points(indices, transform)


def _convex_hull(points: np.ndarray):
    errors = []
    option_sets = [None, "QJ Pp"]
    center = points.mean(axis=0)
    scale = float(np.max(np.linalg.norm(points - center, axis=1)))
    point_sets = [(points, None)]
    if scale > 1e-12:
        point_sets.append(((points - center) / scale, (center, scale)))

    for candidate_points, restore in point_sets:
        for options in option_sets:
            try:
                hull = trimesh.convex.convex_hull(candidate_points, qhull_options=options)
                if restore is not None:
                    restore_center, restore_scale = restore
                    hull.vertices = hull.vertices * restore_scale + restore_center
                hull.process(validate=True)
                hull.fix_normals()
                return hull
            except Exception as exc:
                errors.append(str(exc))
    raise ValueError("convex hull failed after normalization and jitter retries: {}".format(" | ".join(errors)))


def _simplify_convex_hull(hull, target_faces: int):
    if target_faces <= 0 or len(hull.faces) <= target_faces:
        return hull, ""
    warnings = []
    full_hull = hull
    for requested_faces in [target_faces, max(32, target_faces // 2), 32]:
        try:
            try:
                simplified = full_hull.simplify_quadric_decimation(face_count=requested_faces)
            except TypeError:
                reduction = 1.0 - requested_faces / float(len(full_hull.faces))
                simplified = full_hull.simplify_quadric_decimation(target_reduction=max(0.0, reduction))
            candidate = _convex_hull(np.asarray(simplified.vertices))
            errors, _metrics = validate_convex_mesh(candidate)
            if not errors:
                if len(candidate.faces) > target_faces:
                    warnings.append(
                        "valid convex hull has {} faces, above target {}".format(
                            len(candidate.faces), target_faces
                        )
                    )
                return candidate, "; ".join(warnings)
        except Exception as exc:
            warnings.append("simplification to {} faces failed: {}".format(requested_faces, exc))
    warnings.append("kept the full convex hull to preserve validity")
    return full_hull, "; ".join(warnings)


def validate_convex_mesh(mesh) -> Tuple[List[str], Dict[str, object]]:
    errors = []
    try:
        components = len(mesh.split(only_watertight=False))
    except Exception:
        components = int(getattr(mesh, "body_count", 0))
    watertight = bool(mesh.is_watertight)
    convex = bool(mesh.is_convex)
    volume = float(mesh.volume)
    positive_volume = bool(np.isfinite(volume) and volume > 1e-9)
    euler_number = int(mesh.euler_number)
    nondegenerate = np.asarray(mesh.nondegenerate_faces(), dtype=bool)
    degenerate_faces = int(len(mesh.faces) - int(nondegenerate.sum()))
    internal_shells = max(0, components - 1)

    if components != 1:
        errors.append("connected component count is {}".format(components))
    if not watertight:
        errors.append("mesh is not watertight")
    if not convex:
        errors.append("mesh is not convex")
    if not positive_volume:
        errors.append("mesh volume is not finite and positive")
    if euler_number != 2:
        errors.append("Euler number is {}, expected 2".format(euler_number))
    if degenerate_faces:
        errors.append("mesh has {} degenerate faces".format(degenerate_faces))
    if internal_shells:
        errors.append("mesh has {} internal/additional shells".format(internal_shells))

    return errors, {
        "connected_components": components,
        "watertight": watertight,
        "convex": convex,
        "positive_volume": positive_volume,
        "euler_number": euler_number,
        "degenerate_faces": degenerate_faces,
        "internal_shells": internal_shells,
        "volume": volume,
    }


def _export_and_reload(mesh, output_path: Path):
    output_path.parent.mkdir(parents=True, exist_ok=True)
    mesh.export(str(output_path), file_type="stl")
    reloaded = _load_mesh(output_path)
    errors, metrics = validate_convex_mesh(reloaded)
    if errors:
        raise ValueError("exported STL validation failed: {}".format("; ".join(errors)))
    return reloaded, metrics


def process_mesh(task: MeshTask, staged_directory: Path, settings: Settings) -> ProcessResult:
    started = time.perf_counter()
    row = {field: "" for field in CSV_FIELDS}
    row.update({
        "mesh": str(task.source_path),
        "output_mesh": task.output_name,
        "requested_voxel_mm": settings.voxel_size_mm,
        "requested_feature_mm": settings.feature_size_mm,
        "status": "failed",
    })
    try:
        mesh = _load_mesh(task.source_path)
        millimeters_per_mesh_unit = task.scale_to_meters * 1000.0
        requested_pitch = settings.voxel_size_mm / millimeters_per_mesh_unit
        maximum_feature_size = settings.feature_size_mm / millimeters_per_mesh_unit
        row["input_faces"] = len(mesh.faces)
        row["input_extents_mm"] = _vector_text(mesh.extents * millimeters_per_mesh_unit)
        pitch = _effective_pitch(
            np.asarray(mesh.extents, dtype=float),
            requested_pitch,
            maximum_feature_size,
            settings.max_voxels,
        )
        physical_pitch_mm = pitch * millimeters_per_mesh_unit
        row["effective_voxel_mm"] = round(physical_pitch_mm, 6)

        voxel_grid = mesh.voxelized(pitch, method="subdivide")
        base_matrix = np.asarray(voxel_grid.matrix, dtype=bool)
        base_matrix = ndimage.binary_fill_holes(base_matrix)
        base_extents = _occupied_extents(base_matrix, physical_pitch_mm)
        base_volume = float(base_matrix.sum()) * physical_pitch_mm ** 3
        if base_extents is None or base_volume <= 0:
            raise ValueError("voxelization produced an empty volume")
        row["filled_volume_mm3"] = round(base_volume, 6)

        selected = None
        attempts = []
        for feature_mm in _feature_schedule(settings.feature_size_mm):
            feature_mesh_units = feature_mm / millimeters_per_mesh_unit
            processed, padding = _smooth_volume(base_matrix, feature_mesh_units, pitch)
            processed_extents = _occupied_extents(processed, physical_pitch_mm)
            processed_volume = float(processed.sum()) * physical_pitch_mm ** 3
            if processed_extents is None or processed_volume <= 0:
                attempts.append("{}mm: empty".format(feature_mm))
                continue
            extent_ratios = processed_extents / np.maximum(base_extents, pitch)
            volume_ratio = processed_volume / base_volume
            if float(np.min(extent_ratios)) < MIN_EXTENT_RATIO:
                attempts.append("{}mm: extent ratio {:.3f}".format(feature_mm, float(np.min(extent_ratios))))
                continue
            if volume_ratio < MIN_VOLUME_RATIO:
                attempts.append("{}mm: volume ratio {:.3f}".format(feature_mm, volume_ratio))
                continue
            try:
                points = _boundary_points(processed, padding, np.asarray(voxel_grid.transform))
                hull = _convex_hull(points)
                hull, simplify_warning = _simplify_convex_hull(
                    hull, settings.collision_target_faces
                )
                validation_errors, _validation = validate_convex_mesh(hull)
                if validation_errors:
                    attempts.append("{}mm: {}".format(feature_mm, "; ".join(validation_errors)))
                    continue
                selected = (
                    feature_mm,
                    processed_extents,
                    processed_volume,
                    volume_ratio,
                    hull,
                    simplify_warning,
                )
                break
            except Exception as exc:
                attempts.append("{}mm: {}".format(feature_mm, exc))

        if selected is None:
            raise ValueError("all feature-size attempts failed: {}".format(" | ".join(attempts)))

        feature_mm, extents, volume, ratio, hull, warning = selected
        staged_path = staged_directory / task.output_name
        reloaded, metrics = _export_and_reload(hull, staged_path)
        row.update({
            "output_faces": len(reloaded.faces),
            "selected_feature_mm": feature_mm,
            "attempts": " | ".join(attempts),
            "processed_extents_mm": _vector_text(extents),
            "processed_volume_mm3": round(volume, 6),
            "volume_ratio": round(ratio, 6),
            "connected_components": metrics["connected_components"],
            "watertight": metrics["watertight"],
            "convex": metrics["convex"],
            "positive_volume": metrics["positive_volume"],
            "euler_number": metrics["euler_number"],
            "degenerate_faces": metrics["degenerate_faces"],
            "internal_shells": metrics["internal_shells"],
            "status": "success",
            "warning": warning,
        })
        return ProcessResult(row=row, staged_path=staged_path)
    except Exception as exc:
        row["error"] = str(exc)
        return ProcessResult(row=row)
    finally:
        row["elapsed_seconds"] = round(time.perf_counter() - started, 3)


def _collect_tasks(tree: ElementTree.ElementTree, urdf_path: Path):
    urdf_dir = urdf_path.parent
    tasks_by_path: Dict[Path, MeshTask] = {}
    used_names = set()
    collision_meshes = tree.getroot().findall(".//collision/geometry/mesh")
    if not collision_meshes:
        raise ValueError("URDF contains no collision mesh elements")

    for mesh_element in collision_meshes:
        _uniform_scale(mesh_element)
        source_path = _resolve_mesh_path(urdf_dir, mesh_element.get("filename", ""))
        if source_path.suffix.lower() != ".stl":
            raise ValueError("only STL collision meshes are supported: {}".format(source_path))
        if not source_path.is_file():
            raise FileNotFoundError("collision mesh does not exist: {}".format(source_path))
        task = tasks_by_path.get(source_path)
        if task is None:
            stem = source_path.stem
            output_name = stem + "_convex.stl"
            index = 2
            while output_name.lower() in used_names:
                output_name = "{}_{}_convex.stl".format(stem, index)
                index += 1
            used_names.add(output_name.lower())
            task = MeshTask(
                source_path=source_path,
                output_name=output_name,
                scale_to_meters=_uniform_scale(mesh_element),
            )
            tasks_by_path[source_path] = task
        elif abs(task.scale_to_meters - _uniform_scale(mesh_element)) > 1e-12:
            raise ValueError(
                "the same STL is referenced with different mesh scales: {}".format(source_path)
            )
        task.collision_elements.append(mesh_element)
    return list(tasks_by_path.values())


def _write_csv(path: Path, rows: Iterable[Dict[str, object]]) -> None:
    with path.open("w", newline="", encoding="utf-8-sig") as stream:
        writer = csv.DictWriter(stream, fieldnames=CSV_FIELDS)
        writer.writeheader()
        writer.writerows(rows)


def _replace_directory(staged: Path, destination: Path) -> None:
    backup = destination.with_name(destination.name + ".backup")
    if backup.exists():
        shutil.rmtree(backup)
    if destination.exists():
        os.replace(str(destination), str(backup))
    try:
        os.replace(str(staged), str(destination))
    except Exception:
        if backup.exists() and not destination.exists():
            os.replace(str(backup), str(destination))
        raise
    if backup.exists():
        shutil.rmtree(backup)


def process_urdf(urdf_path: Path, settings: Settings) -> Path:
    urdf_path = urdf_path.resolve()
    if not urdf_path.is_file():
        raise FileNotFoundError("URDF does not exist: {}".format(urdf_path))
    description_root = urdf_path.parent.parent
    output_mesh_dir = description_root / "meshes" / "collision_convex"
    output_urdf = urdf_path.with_name(urdf_path.stem + settings.output_suffix + ".urdf")
    debug_csv = description_root / "debug_mesh_postprocess.csv"

    tree = ElementTree.parse(str(urdf_path))
    tasks = _collect_tasks(tree, urdf_path)
    temporary_root = Path(tempfile.mkdtemp(prefix=".collision_postprocess_", dir=str(description_root)))
    staged_meshes = temporary_root / "collision_convex"
    staged_meshes.mkdir(parents=True)
    results = []
    try:
        for index, task in enumerate(tasks, 1):
            print("[{}/{}] {}".format(index, len(tasks), task.source_path.name), flush=True)
            result = process_mesh(task, staged_meshes, settings)
            results.append(result)
            if result.row["status"] != "success":
                print("  failed: {}".format(result.row["error"]), flush=True)

        _write_csv(debug_csv, [result.row for result in results])
        failures = [result for result in results if result.row["status"] != "success"]
        if failures:
            raise RuntimeError(
                "{} of {} collision meshes failed; no low-poly URDF was written. See {}".format(
                    len(failures), len(results), debug_csv
                )
            )

        relative_dir = Path("..") / "meshes" / "collision_convex"
        for task in tasks:
            filename = (relative_dir / task.output_name).as_posix()
            for mesh_element in task.collision_elements:
                mesh_element.set("filename", filename)

        ElementTree.indent(tree, space="  ")
        staged_urdf = temporary_root / output_urdf.name
        tree.write(str(staged_urdf), encoding="utf-8", xml_declaration=True)

        _replace_directory(staged_meshes, output_mesh_dir)
        os.replace(str(staged_urdf), str(output_urdf))
        print("Created {}".format(output_urdf), flush=True)
        return output_urdf
    finally:
        shutil.rmtree(temporary_root, ignore_errors=True)


def build_argument_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Generate validated single-convex collision meshes for a plain URDF."
    )
    parser.add_argument("urdf", type=Path, help="Path to the high-detail URDF")
    parser.add_argument("--feature-size-mm", type=float, default=3.0)
    parser.add_argument("--voxel-size-mm", type=float, default=0.5)
    parser.add_argument("--collision-target-faces", type=int, default=256)
    parser.add_argument("--max-voxels", type=int, default=30_000_000)
    parser.add_argument("--output-suffix", default="_collision_lowpoly")
    return parser


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = build_argument_parser().parse_args(argv)
    settings = Settings(
        feature_size_mm=args.feature_size_mm,
        voxel_size_mm=args.voxel_size_mm,
        collision_target_faces=args.collision_target_faces,
        max_voxels=args.max_voxels,
        output_suffix=args.output_suffix,
    )
    try:
        process_urdf(args.urdf, settings)
        return 0
    except Exception as exc:
        print("Error: {}".format(exc), file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
