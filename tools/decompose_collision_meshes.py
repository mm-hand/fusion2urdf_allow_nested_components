# -*- coding: utf-8 -*-
"""Generate a CoACD convex-decomposition collision URDF from visual STL meshes."""

import argparse
import csv
import os
import shutil
import sys
import tempfile
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Optional, Sequence
from urllib.parse import unquote, urlparse
from xml.etree import ElementTree


CSV_FIELDS = [
    "link",
    "source_mesh",
    "status",
    "hull_count",
    "output_meshes",
    "source_faces",
    "coacd_input_faces",
    "threshold",
    "preprocess_mode",
    "preprocess_resolution",
    "coacd_resolution",
    "envelope_voxel_count",
    "envelope_close_iterations",
    "error",
]


@dataclass
class Settings:
    output_suffix: str = "_collision_coacd"
    threshold: float = 0.05
    preprocess_mode: str = "auto"
    preprocess_resolution: int = 50
    resolution: int = 2000
    max_convex_hulls: int = 16
    envelope_voxel_count: int = 64
    envelope_close_iterations: int = 3


def process_urdf(urdf_path: Path, settings: Optional[Settings] = None) -> Path:
    coacd, trimesh = _load_dependencies()
    settings = settings or Settings()
    urdf_path = Path(urdf_path).resolve()
    if not urdf_path.exists():
        raise FileNotFoundError(urdf_path)

    description_root = _description_root(urdf_path)
    output_path = urdf_path.with_name("{}{}.urdf".format(urdf_path.stem, settings.output_suffix))
    mesh_output_dir = description_root / "meshes" / "collision_coacd"
    temporary_dir = Path(tempfile.mkdtemp(prefix=".coacd_collision_", dir=str(description_root)))
    temporary_mesh_dir = temporary_dir / "collision_coacd"
    temporary_mesh_dir.mkdir()
    temporary_urdf = temporary_dir / output_path.name

    rows: List[Dict[str, object]] = []
    try:
        tree = ElementTree.parse(urdf_path)
        root = tree.getroot()
        visual_links = [
            link for link in root.findall("link")
            if link.find("visual/geometry/mesh") is not None
        ]
        _print_progress("Found {} link(s) with visual meshes to decompose.".format(len(visual_links)))
        for index, link in enumerate(visual_links, start=1):
            rows.extend(_replace_link_collisions(
                link,
                urdf_path.parent,
                temporary_mesh_dir,
                coacd,
                trimesh,
                settings,
                index,
                len(visual_links),
            ))

        _indent(root)
        tree.write(temporary_urdf, encoding="utf-8", xml_declaration=True)

        if mesh_output_dir.exists():
            shutil.rmtree(str(mesh_output_dir))
        mesh_output_dir.parent.mkdir(parents=True, exist_ok=True)
        shutil.move(str(temporary_mesh_dir), str(mesh_output_dir))
        os.replace(str(temporary_urdf), str(output_path))
        _write_debug(description_root, rows)
    finally:
        try:
            temporary_urdf.unlink(missing_ok=True)
            if temporary_mesh_dir.exists():
                shutil.rmtree(str(temporary_mesh_dir))
            temporary_dir.rmdir()
        except OSError:
            pass

    return output_path


def _replace_link_collisions(
    link: ElementTree.Element,
    urdf_dir: Path,
    output_dir: Path,
    coacd,
    trimesh,
    settings: Settings,
    progress_index: Optional[int] = None,
    progress_total: Optional[int] = None,
) -> List[Dict[str, object]]:
    rows = []
    link_name = link.get("name", "")
    visual_mesh = link.find("visual/geometry/mesh")
    if visual_mesh is None:
        return rows

    source_filename = visual_mesh.get("filename", "")
    if progress_index is not None and progress_total is not None:
        _print_progress("{} [{}/{}] Decomposing link '{}' from {}, remaining={}.".format(
            _progress_bar(progress_index - 1, progress_total),
            progress_index,
            progress_total,
            link_name,
            source_filename,
            progress_total - progress_index + 1,
        ))
    source_path = _resolve_mesh_path(urdf_dir, source_filename)
    source_mesh = _load_mesh(trimesh, source_path)
    coacd_input_mesh = _make_envelope_mesh(source_mesh, trimesh, settings)
    parts = _run_coacd(coacd, coacd_input_mesh, settings)
    if not parts:
        raise ValueError("CoACD produced no hulls for {}".format(link_name))

    visual_origin = link.find("visual/origin")
    visual_scale = visual_mesh.get("scale", "1 1 1")
    output_filenames = []
    collision_elements = []
    for index, part in enumerate(parts):
        vertices, faces = part
        hull_mesh = trimesh.Trimesh(vertices=vertices, faces=faces, process=True)
        output_name = "{}_{}.stl".format(_safe_name(link_name), index)
        output_path = output_dir / output_name
        hull_mesh.export(str(output_path))
        output_filenames.append("../meshes/collision_coacd/{}".format(output_name))
        collision_elements.append(_make_collision(index, visual_origin, output_filenames[-1], visual_scale))

    _remove_collisions(link)
    for collision in collision_elements:
        link.append(collision)

    rows.append({
        "link": link_name,
        "source_mesh": source_filename,
        "status": "success",
        "hull_count": len(parts),
        "output_meshes": ";".join(output_filenames),
        "source_faces": len(source_mesh.faces),
        "coacd_input_faces": len(coacd_input_mesh.faces),
        "threshold": settings.threshold,
        "preprocess_mode": settings.preprocess_mode,
        "preprocess_resolution": settings.preprocess_resolution,
        "coacd_resolution": settings.resolution,
        "envelope_voxel_count": settings.envelope_voxel_count,
        "envelope_close_iterations": settings.envelope_close_iterations,
        "error": "",
    })
    if progress_index is not None and progress_total is not None:
        _print_progress("{} [{}/{}] Finished link '{}' with {} hull(s), remaining={}.".format(
            _progress_bar(progress_index, progress_total),
            progress_index,
            progress_total,
            link_name,
            len(parts),
            progress_total - progress_index,
        ))
    return rows


def _make_envelope_mesh(mesh, trimesh, settings: Settings):
    import numpy as np
    try:
        from scipy import ndimage
    except ImportError as exc:
        raise RuntimeError(
            "Missing envelope dependencies. Install them with: "
            "python -m pip install -r requirements-postprocess.txt"
        ) from exc

    if settings.envelope_voxel_count <= 0:
        raise ValueError("envelope voxel count must be positive")
    extent = max(float(value) for value in mesh.extents)
    if extent <= 0.0:
        raise ValueError("mesh has zero extent")
    pitch = extent / float(settings.envelope_voxel_count)
    voxels = mesh.voxelized(pitch)
    pad_width = max(settings.envelope_close_iterations, 0) + 1
    matrix = np.pad(voxels.matrix.astype(bool), pad_width, constant_values=False)
    if settings.envelope_close_iterations > 0:
        matrix = ndimage.binary_closing(matrix, iterations=settings.envelope_close_iterations)
    matrix = ndimage.binary_fill_holes(matrix)
    grid = trimesh.voxel.VoxelGrid(matrix, transform=voxels.transform)
    try:
        envelope = grid.marching_cubes
    except ImportError as exc:
        raise RuntimeError(
            "Missing envelope dependencies. Install them with: "
            "python -m pip install -r requirements-postprocess.txt"
        ) from exc
    envelope.apply_translation((-float(pad_width), -float(pad_width), -float(pad_width)))
    envelope.apply_transform(grid.transform)
    envelope.process(validate=True)
    envelope.merge_vertices()
    envelope.remove_unreferenced_vertices()
    return envelope


def _run_coacd(coacd, mesh, settings: Settings):
    coacd_mesh = coacd.Mesh(mesh.vertices, mesh.faces)
    kwargs = {
        "threshold": settings.threshold,
        "preprocess_mode": settings.preprocess_mode,
        "preprocess_resolution": settings.preprocess_resolution,
        "resolution": settings.resolution,
    }
    if settings.max_convex_hulls > 0:
        kwargs["max_convex_hull"] = settings.max_convex_hulls
    return coacd.run_coacd(coacd_mesh, **kwargs)


def _make_collision(index: int, visual_origin: Optional[ElementTree.Element], filename: str, scale: str) -> ElementTree.Element:
    collision = ElementTree.Element("collision")
    collision.set("name", "coacd_{}".format(index))
    if visual_origin is not None:
        origin = ElementTree.SubElement(collision, "origin")
        origin.set("xyz", visual_origin.get("xyz", "0 0 0"))
        origin.set("rpy", visual_origin.get("rpy", "0 0 0"))
    geometry = ElementTree.SubElement(collision, "geometry")
    mesh = ElementTree.SubElement(geometry, "mesh")
    mesh.set("filename", filename)
    mesh.set("scale", scale)
    return collision


def _remove_collisions(link: ElementTree.Element) -> None:
    link[:] = [child for child in list(link) if child.tag != "collision"]


def _load_dependencies():
    try:
        import coacd
        import trimesh
    except ImportError as exc:
        raise RuntimeError(
            "Missing CoACD post-processing dependencies. Install them with: "
            "python -m pip install -r requirements-postprocess.txt\n{}".format(exc)
        )
    return coacd, trimesh


def _load_mesh(trimesh, path: Path):
    if not path.exists():
        raise FileNotFoundError(path)
    loaded = trimesh.load(str(path), force="mesh", process=False)
    if isinstance(loaded, trimesh.Scene):
        geometries = [geometry for geometry in loaded.geometry.values() if len(geometry.faces)]
        if not geometries:
            raise ValueError("mesh scene contains no triangle geometry")
        mesh = trimesh.util.concatenate(geometries)
    else:
        mesh = loaded
    if not isinstance(mesh, trimesh.Trimesh) or len(mesh.faces) == 0:
        raise ValueError("mesh contains no triangle geometry")
    mesh = mesh.copy()
    mesh.process(validate=True)
    mesh.merge_vertices()
    mesh.remove_unreferenced_vertices()
    return mesh


def _resolve_mesh_path(urdf_dir: Path, filename: str) -> Path:
    if not filename:
        raise ValueError("mesh is missing its filename")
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


def _description_root(urdf_path: Path) -> Path:
    if urdf_path.parent.name.lower() == "urdf":
        return urdf_path.parent.parent
    return urdf_path.parent


def _write_debug(description_root: Path, rows: List[Dict[str, object]]) -> None:
    debug_path = description_root / "debug_collision_coacd.csv"
    with debug_path.open("w", newline="", encoding="utf-8-sig") as handle:
        writer = csv.DictWriter(handle, fieldnames=CSV_FIELDS)
        writer.writeheader()
        for row in rows:
            writer.writerow(row)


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


def _safe_name(name: str) -> str:
    return "".join(ch if ch.isalnum() or ch == "_" else "_" for ch in name).strip("_") or "link"


def _progress_bar(done: int, total: int, width: int = 24) -> str:
    if total <= 0:
        return "[" + "-" * width + "]"
    filled = int(round(width * float(done) / float(total)))
    filled = max(0, min(width, filled))
    return "[{}{}]".format("#" * filled, "-" * (width - filled))


def _print_progress(message: str) -> None:
    print("[fusion2urdf-coacd] {}".format(message), flush=True)


def _build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Create a URDF copy whose collisions come from CoACD convex decomposition."
    )
    parser.add_argument("urdf", type=Path, help="Path to the exported URDF")
    parser.add_argument("--output-suffix", default=Settings.output_suffix)
    parser.add_argument("--threshold", type=float, default=Settings.threshold)
    parser.add_argument("--preprocess-mode", default=Settings.preprocess_mode)
    parser.add_argument("--preprocess-resolution", type=int, default=Settings.preprocess_resolution)
    parser.add_argument("--resolution", type=int, default=Settings.resolution)
    parser.add_argument("--max-convex-hulls", type=int, default=Settings.max_convex_hulls)
    parser.add_argument("--envelope-voxel-count", type=int, default=Settings.envelope_voxel_count)
    parser.add_argument("--envelope-close-iterations", type=int, default=Settings.envelope_close_iterations)
    return parser


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = _build_parser()
    args = parser.parse_args(argv)
    settings = Settings(
        output_suffix=args.output_suffix,
        threshold=args.threshold,
        preprocess_mode=args.preprocess_mode,
        preprocess_resolution=args.preprocess_resolution,
        resolution=args.resolution,
        max_convex_hulls=args.max_convex_hulls,
        envelope_voxel_count=args.envelope_voxel_count,
        envelope_close_iterations=args.envelope_close_iterations,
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
