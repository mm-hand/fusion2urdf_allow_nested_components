# -*- coding: utf-8 -*-
"""Replace mesh collision geometry in an exported URDF with simple primitives."""

import argparse
import csv
import math
import os
import sys
import tempfile
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, Iterable, List, Optional, Sequence, Tuple
from urllib.parse import unquote, urlparse
from xml.etree import ElementTree

try:
    import numpy as np
    import trimesh
except ImportError as exc:  # pragma: no cover - exercised by the command line
    raise SystemExit(
        "Missing post-processing dependencies. Install them with: "
        "python -m pip install -r requirements-postprocess.txt\n{}".format(exc)
    )


CSV_FIELDS = [
    "link",
    "collision_index",
    "source_mesh",
    "primitive_index",
    "primitive_type",
    "reason",
    "point_count",
    "trim_percent",
    "padding_mm",
    "source_scale",
    "trimmed_extents_m",
    "primitive_size_m",
    "origin_xyz",
    "origin_rpy",
]


@dataclass
class Settings:
    output_suffix: str = "_collision_primitives"
    trim_percent: float = 1.0
    padding_mm: float = 1.0
    sample_points: int = 20000
    capsule_ratio: float = 1.8
    cylinder_ratio: float = 1.35
    round_ratio_tolerance: float = 0.25
    sphere_ratio: float = 1.25


@dataclass
class Primitive:
    kind: str
    center: np.ndarray
    rotation: np.ndarray
    size: Tuple[float, ...]
    reason: str


def _format_float(value: float) -> str:
    if abs(value) < 5e-12:
        value = 0.0
    return "{:.9g}".format(float(value))


def _vector_text(values: Sequence[float]) -> str:
    return " ".join(_format_float(value) for value in values)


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
        raise ValueError("package:// mesh paths are not supported; use relative or file:// paths")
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
    if not path.exists():
        raise FileNotFoundError(path)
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


def _sample_points(mesh, scale: float, count: int) -> np.ndarray:
    count = max(1000, int(count))
    try:
        points = mesh.sample(count)
    except Exception:
        points = np.asarray(mesh.vertices)
    points = np.asarray(points, dtype=float)
    if len(points) < 4:
        points = np.asarray(mesh.vertices, dtype=float)
    points *= float(scale)
    if not np.isfinite(points).all():
        raise ValueError("mesh contains non-finite coordinates")
    return points


def _rotation_from_rpy(rpy: Sequence[float]) -> np.ndarray:
    roll, pitch, yaw = [float(value) for value in rpy]
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]])
    ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
    rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]])
    return rz @ ry @ rx


def _rpy_from_rotation(rotation: np.ndarray) -> Tuple[float, float, float]:
    sy = -float(rotation[2, 0])
    sy = min(1.0, max(-1.0, sy))
    pitch = math.asin(sy)
    cp = math.cos(pitch)
    if abs(cp) > 1e-9:
        roll = math.atan2(float(rotation[2, 1]), float(rotation[2, 2]))
        yaw = math.atan2(float(rotation[1, 0]), float(rotation[0, 0]))
    else:
        roll = 0.0
        yaw = math.atan2(-float(rotation[0, 1]), float(rotation[1, 1]))
    return roll, pitch, yaw


def _transform_from_origin(origin: Optional[ElementTree.Element]) -> np.ndarray:
    transform = np.eye(4)
    if origin is None:
        return transform
    xyz = [float(value) for value in origin.get("xyz", "0 0 0").split()]
    rpy = [float(value) for value in origin.get("rpy", "0 0 0").split()]
    if len(xyz) != 3 or len(rpy) != 3:
        raise ValueError("origin must contain three xyz and three rpy values")
    transform[:3, :3] = _rotation_from_rpy(rpy)
    transform[:3, 3] = xyz
    return transform


def _transform_from_center_rotation(center: np.ndarray, rotation: np.ndarray) -> np.ndarray:
    transform = np.eye(4)
    transform[:3, :3] = rotation
    transform[:3, 3] = center
    return transform


def _right_handed(columns: Sequence[np.ndarray]) -> np.ndarray:
    rotation = np.column_stack(columns)
    if np.linalg.det(rotation) < 0:
        rotation[:, -1] *= -1.0
    return rotation


def _principal_frame(points: np.ndarray, trim_percent: float, padding_m: float):
    mean = points.mean(axis=0)
    centered = points - mean
    covariance = np.cov(centered, rowvar=False)
    values, vectors = np.linalg.eigh(covariance)
    order = np.argsort(values)[::-1]
    axes = vectors[:, order]
    axes = _right_handed([axes[:, 0], axes[:, 1], axes[:, 2]])

    projected = centered @ axes
    trim = min(20.0, max(0.0, float(trim_percent)))
    lower = np.percentile(projected, trim, axis=0)
    upper = np.percentile(projected, 100.0 - trim, axis=0)
    center_pca = (lower + upper) * 0.5
    extents = np.maximum(upper - lower + 2.0 * padding_m, 1e-9)
    center = mean + axes @ center_pca
    return center, axes, extents


def _fit_primitives(points: np.ndarray, settings: Settings) -> Tuple[List[Primitive], np.ndarray]:
    padding_m = settings.padding_mm * 0.001
    center, axes, extents = _principal_frame(points, settings.trim_percent, padding_m)
    long_extent, mid_extent, short_extent = [float(value) for value in extents]
    long_axis, mid_axis, short_axis = axes[:, 0], axes[:, 1], axes[:, 2]

    longest_to_mid = long_extent / max(mid_extent, 1e-12)
    mid_to_short = mid_extent / max(short_extent, 1e-12)
    longest_to_short = long_extent / max(short_extent, 1e-12)
    cross_section_is_round = mid_to_short <= 1.0 + settings.round_ratio_tolerance

    if longest_to_short <= settings.sphere_ratio:
        radius = 0.5 * max(long_extent, mid_extent, short_extent)
        return [Primitive("sphere", center, np.eye(3), (radius,), "near-equal principal extents")], extents

    if longest_to_mid >= settings.capsule_ratio and cross_section_is_round:
        radius = 0.5 * max(mid_extent, short_extent)
        cylinder_length = max(long_extent - 2.0 * radius, 0.0)
        rotation = _right_handed([mid_axis, short_axis, long_axis])
        if cylinder_length <= 1e-9:
            return [Primitive("sphere", center, np.eye(3), (radius,), "capsule collapsed to sphere")], extents
        offset = long_axis * (0.5 * cylinder_length)
        return [
            Primitive("cylinder", center, rotation, (radius, cylinder_length), "elongated round section"),
            Primitive("sphere", center - offset, np.eye(3), (radius,), "capsule end"),
            Primitive("sphere", center + offset, np.eye(3), (radius,), "capsule end"),
        ], extents

    if longest_to_mid >= settings.cylinder_ratio and cross_section_is_round:
        radius = 0.5 * max(mid_extent, short_extent)
        rotation = _right_handed([mid_axis, short_axis, long_axis])
        return [Primitive("cylinder", center, rotation, (radius, long_extent), "elongated round section")], extents

    return [
        Primitive(
            "box",
            center,
            _right_handed([long_axis, mid_axis, short_axis]),
            (long_extent, mid_extent, short_extent),
            "oriented trimmed bounding box",
        )
    ], extents


def _primitive_size_text(primitive: Primitive) -> str:
    if primitive.kind == "box":
        return _vector_text(primitive.size)
    if primitive.kind == "cylinder":
        return "radius={} length={}".format(_format_float(primitive.size[0]), _format_float(primitive.size[1]))
    if primitive.kind == "sphere":
        return "radius={}".format(_format_float(primitive.size[0]))
    return ""


def _make_origin(parent_transform: np.ndarray, primitive: Primitive) -> ElementTree.Element:
    local_transform = _transform_from_center_rotation(primitive.center, primitive.rotation)
    transform = parent_transform @ local_transform
    origin = ElementTree.Element("origin")
    origin.set("xyz", _vector_text(transform[:3, 3]))
    origin.set("rpy", _vector_text(_rpy_from_rotation(transform[:3, :3])))
    return origin


def _make_collision(parent_transform: np.ndarray, primitive: Primitive, name: Optional[str]) -> ElementTree.Element:
    collision = ElementTree.Element("collision")
    if name:
        collision.set("name", name)
    collision.append(_make_origin(parent_transform, primitive))
    geometry = ElementTree.SubElement(collision, "geometry")
    if primitive.kind == "box":
        box = ElementTree.SubElement(geometry, "box")
        box.set("size", _vector_text(primitive.size))
    elif primitive.kind == "cylinder":
        cylinder = ElementTree.SubElement(geometry, "cylinder")
        cylinder.set("radius", _format_float(primitive.size[0]))
        cylinder.set("length", _format_float(primitive.size[1]))
    elif primitive.kind == "sphere":
        sphere = ElementTree.SubElement(geometry, "sphere")
        sphere.set("radius", _format_float(primitive.size[0]))
    else:
        raise ValueError("unknown primitive kind: {}".format(primitive.kind))
    return collision


def _row(
    link_name: str,
    collision_index: int,
    source_mesh: str,
    primitive_index: int,
    primitive: Primitive,
    point_count: int,
    trim_percent: float,
    padding_mm: float,
    scale: float,
    extents: np.ndarray,
    parent_transform: np.ndarray,
) -> Dict[str, object]:
    origin = _make_origin(parent_transform, primitive)
    return {
        "link": link_name,
        "collision_index": collision_index,
        "source_mesh": source_mesh,
        "primitive_index": primitive_index,
        "primitive_type": primitive.kind,
        "reason": primitive.reason,
        "point_count": point_count,
        "trim_percent": trim_percent,
        "padding_mm": padding_mm,
        "source_scale": scale,
        "trimmed_extents_m": _vector_text(extents),
        "primitive_size_m": _primitive_size_text(primitive),
        "origin_xyz": origin.get("xyz", ""),
        "origin_rpy": origin.get("rpy", ""),
    }


def _indent(element: ElementTree.Element, level: int = 0) -> None:
    text_indent = "\n" + level * "  "
    child_indent = "\n" + (level + 1) * "  "
    if len(element):
        if not element.text or not element.text.strip():
            element.text = child_indent
        for child in element:
            _indent(child, level + 1)
        if not element.tail or not element.tail.strip():
            element.tail = text_indent
    elif level and (not element.tail or not element.tail.strip()):
        element.tail = text_indent


def _description_root(urdf_path: Path) -> Path:
    if urdf_path.parent.name.lower() == "urdf":
        return urdf_path.parent.parent
    return urdf_path.parent


def _replace_link_collisions(
    link: ElementTree.Element,
    urdf_dir: Path,
    settings: Settings,
) -> List[Dict[str, object]]:
    rows = []
    children = list(link)
    replacements: Dict[int, List[ElementTree.Element]] = {}
    link_name = link.get("name", "")
    mesh_collision_counter = 0

    for child_index, child in enumerate(children):
        if child.tag != "collision":
            continue
        geometry = child.find("geometry")
        mesh_element = geometry.find("mesh") if geometry is not None else None
        if mesh_element is None:
            continue

        source_filename = mesh_element.get("filename", "")
        source_path = _resolve_mesh_path(urdf_dir, source_filename)
        mesh = _load_mesh(source_path)
        scale = _uniform_scale(mesh_element)
        points = _sample_points(mesh, scale, settings.sample_points)
        primitives, extents = _fit_primitives(points, settings)
        parent_transform = _transform_from_origin(child.find("origin"))

        base_name = child.get("name") or "collision_{}".format(mesh_collision_counter)
        new_collisions = []
        for primitive_index, primitive in enumerate(primitives):
            name = base_name if len(primitives) == 1 else "{}_{}".format(base_name, primitive_index + 1)
            new_collisions.append(_make_collision(parent_transform, primitive, name))
            rows.append(
                _row(
                    link_name,
                    mesh_collision_counter,
                    source_filename,
                    primitive_index,
                    primitive,
                    len(points),
                    settings.trim_percent,
                    settings.padding_mm,
                    scale,
                    extents,
                    parent_transform,
                )
            )
        replacements[child_index] = new_collisions
        mesh_collision_counter += 1

    if not replacements:
        return rows

    rebuilt = []
    for child_index, child in enumerate(children):
        if child_index in replacements:
            rebuilt.extend(replacements[child_index])
        else:
            rebuilt.append(child)
    link[:] = rebuilt
    return rows


def _write_debug(description_root: Path, rows: List[Dict[str, object]]) -> None:
    debug_path = description_root / "debug_collision_primitives.csv"
    with debug_path.open("w", newline="", encoding="utf-8-sig") as handle:
        writer = csv.DictWriter(handle, fieldnames=CSV_FIELDS)
        writer.writeheader()
        for row in rows:
            writer.writerow(row)


def process_urdf(urdf_path: Path, settings: Optional[Settings] = None) -> Path:
    settings = settings or Settings()
    urdf_path = Path(urdf_path).resolve()
    if not urdf_path.exists():
        raise FileNotFoundError(urdf_path)

    description_root = _description_root(urdf_path)
    output_path = urdf_path.with_name("{}{}.urdf".format(urdf_path.stem, settings.output_suffix))
    temporary_dir = Path(tempfile.mkdtemp(prefix=".primitive_collision_", dir=str(description_root)))
    temporary_urdf = temporary_dir / output_path.name

    rows: List[Dict[str, object]] = []
    try:
        tree = ElementTree.parse(urdf_path)
        root = tree.getroot()
        for link in root.findall("link"):
            rows.extend(_replace_link_collisions(link, urdf_path.parent, settings))

        _indent(root)
        tree.write(temporary_urdf, encoding="utf-8", xml_declaration=True)
        os.replace(str(temporary_urdf), str(output_path))
        _write_debug(description_root, rows)
    finally:
        try:
            temporary_urdf.unlink(missing_ok=True)
            temporary_dir.rmdir()
        except OSError:
            pass
    return output_path


def _build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Create a copy of a URDF whose mesh collisions are replaced by simple primitives."
    )
    parser.add_argument("urdf", type=Path, help="Path to the exported URDF")
    parser.add_argument("--output-suffix", default=Settings.output_suffix)
    parser.add_argument("--trim-percent", type=float, default=Settings.trim_percent)
    parser.add_argument("--padding-mm", type=float, default=Settings.padding_mm)
    parser.add_argument("--sample-points", type=int, default=Settings.sample_points)
    parser.add_argument("--capsule-ratio", type=float, default=Settings.capsule_ratio)
    parser.add_argument("--cylinder-ratio", type=float, default=Settings.cylinder_ratio)
    parser.add_argument("--round-ratio-tolerance", type=float, default=Settings.round_ratio_tolerance)
    return parser


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = _build_parser()
    args = parser.parse_args(argv)
    settings = Settings(
        output_suffix=args.output_suffix,
        trim_percent=args.trim_percent,
        padding_mm=args.padding_mm,
        sample_points=args.sample_points,
        capsule_ratio=args.capsule_ratio,
        cylinder_ratio=args.cylinder_ratio,
        round_ratio_tolerance=args.round_ratio_tolerance,
    )
    try:
        output = process_urdf(args.urdf, settings)
    except Exception as exc:
        print("Failed: {}".format(exc), file=sys.stderr)
        return 1
    print("Wrote {}".format(output))
    return 0


if __name__ == "__main__":  # pragma: no cover
    raise SystemExit(main())
