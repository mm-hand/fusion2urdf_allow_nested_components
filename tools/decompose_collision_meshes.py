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
    "threshold",
    "preprocess_mode",
    "preprocess_resolution",
    "coacd_resolution",
    "error",
]


@dataclass
class Settings:
    output_suffix: str = "_collision_coacd"
    threshold: float = 0.05
    preprocess_mode: str = "auto"
    preprocess_resolution: int = 50
    resolution: int = 2000
    max_convex_hulls: int = 32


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
        for link in root.findall("link"):
            rows.extend(_replace_link_collisions(
                link,
                urdf_path.parent,
                temporary_mesh_dir,
                coacd,
                trimesh,
                settings,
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
) -> List[Dict[str, object]]:
    rows = []
    link_name = link.get("name", "")
    visual_mesh = link.find("visual/geometry/mesh")
    if visual_mesh is None:
        return rows

    source_filename = visual_mesh.get("filename", "")
    source_path = _resolve_mesh_path(urdf_dir, source_filename)
    source_mesh = _load_mesh(trimesh, source_path)
    parts = _run_coacd(coacd, source_mesh, settings)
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
        "threshold": settings.threshold,
        "preprocess_mode": settings.preprocess_mode,
        "preprocess_resolution": settings.preprocess_resolution,
        "coacd_resolution": settings.resolution,
        "error": "",
    })
    return rows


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
