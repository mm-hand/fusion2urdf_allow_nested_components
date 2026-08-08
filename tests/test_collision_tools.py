# -*- coding: utf-8 -*-

import sys
import tempfile
import types
import unittest
from pathlib import Path
from xml.etree import ElementTree

adsk = types.ModuleType("adsk")
adsk.core = types.ModuleType("adsk.core")
adsk.fusion = types.ModuleType("adsk.fusion")
adsk.fusion.CalculationAccuracy = types.SimpleNamespace(VeryHighCalculationAccuracy=0)
sys.modules.setdefault("adsk", adsk)
sys.modules.setdefault("adsk.core", adsk.core)
sys.modules.setdefault("adsk.fusion", adsk.fusion)

from Fusion_URDF_Exporter_ROS2.core import Collision, Link
from tools import decompose_collision_meshes


class PrimitiveCollisionTests(unittest.TestCase):
    def test_box_points_fall_back_to_mesh(self):
        points = _box_points(0.02, 0.008, 0.004)
        primitives, _extents = Collision._fit_primitives(points, Collision.DEFAULT_SETTINGS)

        self.assertEqual(["mesh"], [primitive["type"] for primitive in primitives])

    def test_l_shape_points_fall_back_to_mesh(self):
        points = (
            _translated(_dense_box_points(0.030, 0.010, 0.006), [0.000, 0.000, 0.000]) +
            _translated(_dense_box_points(0.010, 0.026, 0.006), [-0.010, 0.008, 0.000])
        )
        settings = dict(Collision.DEFAULT_SETTINGS)
        settings.update({
            "trim_percent": 0.0,
            "padding_mm": 0.0,
        })

        primitives, _extents = Collision._fit_primitives(points, settings)

        self.assertEqual(["mesh"], [primitive["type"] for primitive in primitives])

    def test_near_round_points_fit_sphere(self):
        points = _box_points(0.010, 0.010, 0.009)
        primitives, _extents = Collision._fit_primitives(points, Collision.DEFAULT_SETTINGS)

        self.assertEqual(["sphere"], [primitive["type"] for primitive in primitives])

    def test_cylinder_points_fit_cylinder_when_capsule_disabled(self):
        points = _cylinder_points(radius=0.002, length=0.020)
        settings = dict(Collision.DEFAULT_SETTINGS)
        settings["capsule_ratio"] = 99.0

        primitives, _extents = Collision._fit_primitives(points, settings)

        self.assertEqual(["cylinder"], [primitive["type"] for primitive in primitives])

    def test_finger_like_points_fit_capsule_primitives(self):
        points = _capsule_points(radius=0.002, length=0.020)
        settings = dict(Collision.DEFAULT_SETTINGS)
        settings["trim_percent"] = 0.0
        settings["padding_mm"] = 0.0

        primitives, _extents = Collision._fit_primitives(points, settings)

        self.assertEqual(["cylinder", "sphere", "sphere"], [primitive["type"] for primitive in primitives])

    def test_populate_collision_primitives_reads_visual_stl(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            mesh_dir = root / "meshes"
            mesh_dir.mkdir()
            _write_box_stl(mesh_dir / "base_link.stl", 20.0, 8.0, 4.0)
            links = {
                "base_link": {
                    "mesh_filename": "../meshes/base_link.stl",
                    "visual_origin_xyz": [-0.1, 0.0, 0.0],
                    "visual_origin_rpy": [0.0, 0.0, 0.0],
                }
            }

            rows = Collision.populate_collision_primitives(links, str(root), {
                "trim_percent": 0.0,
                "padding_mm": 0.0,
            })

            self.assertEqual(1, len(rows))
            self.assertEqual("mesh", links["base_link"]["collision_primitives"][0]["type"])
            self.assertEqual("../meshes/base_link.stl", links["base_link"]["collision_primitives"][0]["filename"])
            self.assertEqual("0.001 0.001 0.001", links["base_link"]["collision_primitives"][0]["scale"])
            self.assertAlmostEqual(-0.1, links["base_link"]["collision_primitives"][0]["xyz"][0], places=6)

    def test_link_defaults_to_visual_mesh_collision(self):
        link = Link.Link(
            name="base_link",
            mesh_filename="../meshes/base_link.stl",
            visual_xyz=[-0.1, 0.2, 0.3],
            visual_rpy=[0.0, 0.0, 0.0],
        )

        link.make_link_xml()
        element = ElementTree.fromstring(link.link_xml)
        visual_mesh = element.find("visual/geometry/mesh")
        collision_origin = element.find("collision/origin")
        collision_mesh = element.find("collision/geometry/mesh")

        self.assertEqual("../meshes/base_link.stl", visual_mesh.get("filename"))
        self.assertEqual("../meshes/base_link.stl", collision_mesh.get("filename"))
        self.assertEqual("0.001 0.001 0.001", collision_mesh.get("scale"))
        self.assertEqual("-0.1 0.2 0.3", collision_origin.get("xyz"))

    def test_cylinder_chain_axes_are_smoothed_when_similar(self):
        links = {
            "a": {"collision_primitives": [_cylinder_primitive([0.0, 0.0, 1.0])]},
            "b": {"collision_primitives": [_cylinder_primitive([0.08, 0.0, 0.997])]},
        }
        joints = {"j": {"parent": "a", "child": "b"}}
        settings = dict(Collision.DEFAULT_SETTINGS)

        Collision._smooth_cylinder_axes_by_chain(links, joints, settings)

        axis_a = links["a"]["collision_primitives"][0]["axis"]
        axis_b = links["b"]["collision_primitives"][0]["axis"]
        self.assertAlmostEqual(1.0, abs(_dot(axis_a, axis_b)), places=6)
        self.assertEqual("chain_1", links["a"]["collision_primitives"][0]["smoothing_group"])
        self.assertEqual("chain_1", links["b"]["collision_primitives"][0]["smoothing_group"])

    def test_capsule_spheres_are_projected_to_smoothed_axis(self):
        links = {
            "a": {"collision_primitives": _capsule_primitives([0.0, 0.0, 1.0], 0.001)},
            "b": {"collision_primitives": _capsule_primitives([0.08, 0.0, 0.997], -0.001)},
        }
        joints = {"j": {"parent": "a", "child": "b"}}

        Collision._smooth_capsule_axes_by_chain(links, joints, Collision.DEFAULT_SETTINGS)

        for link in links.values():
            cylinder = [p for p in link["collision_primitives"] if p["type"] == "cylinder"][0]
            spheres = [p for p in link["collision_primitives"] if p["type"] == "sphere"]
            self.assertEqual("chain_1", cylinder["smoothing_group"])
            for sphere in spheres:
                self.assertEqual("chain_1", sphere["smoothing_group"])
                self.assertLess(_distance_to_axis(sphere["xyz"], cylinder["xyz"], cylinder["axis"]), 1e-9)

    def test_capsule_chain_centers_are_moved_to_common_base_centerline(self):
        links = {
            "a": {"collision_primitives": _translated_primitives(
                _capsule_primitives([0.0, 0.0, 1.0], 0.0),
                [0.004, 0.0, 0.0],
            ), "link_frame_transform_cm": _translation_frame_cm(1.0, 0.0, 0.0)},
            "b": {"collision_primitives": _translated_primitives(
                _capsule_primitives([0.0, 0.0, 1.0], 0.0),
                [-0.002, 0.0, 0.0],
            ), "link_frame_transform_cm": _translation_frame_cm(-2.0, 0.0, 0.0)},
            "c": {"collision_primitives": _translated_primitives(
                _capsule_primitives([0.0, 0.0, 1.0], 0.0),
                [0.001, 0.0, 0.0],
            ), "link_frame_transform_cm": _translation_frame_cm(0.5, 0.0, 0.0)},
        }
        joints = {
            "j1": {"parent": "a", "child": "b"},
            "j2": {"parent": "b", "child": "c"},
        }

        Collision._smooth_capsule_axes_by_chain(links, joints, Collision.DEFAULT_SETTINGS)

        centers = [
            _cylinder_center_base(link)
            for link in links.values()
        ]
        for center in centers[1:]:
            self.assertAlmostEqual(centers[0][0], center[0], places=8)
            self.assertAlmostEqual(centers[0][1], center[1], places=8)
        for link in links.values():
            cylinder = [p for p in link["collision_primitives"] if p["type"] == "cylinder"][0]
            self.assertIn("base frame", cylinder["note"])
            for sphere in [p for p in link["collision_primitives"] if p["type"] == "sphere"]:
                self.assertLess(_distance_to_axis(sphere["xyz"], cylinder["xyz"], cylinder["axis"]), 1e-9)

    def test_capsule_radius_uses_binned_body_radius(self):
        points = _multi_ring_cylinder_points(radius=0.002, length=0.030, rings=9, count=48)
        points.extend(_ring_points(radius=0.007, z=-0.020, count=96))
        settings = dict(Collision.DEFAULT_SETTINGS)
        settings["trim_percent"] = 0.0
        settings["padding_mm"] = 0.0

        primitives, _extents = Collision._fit_primitives(points, settings)

        self.assertEqual(["cylinder", "sphere", "sphere"], [primitive["type"] for primitive in primitives])
        self.assertLess(primitives[0]["size"][0], 0.003)

    def test_distant_cylinder_axes_are_not_smoothed(self):
        links = {
            "a": {"collision_primitives": [_cylinder_primitive([0.0, 0.0, 1.0])]},
            "b": {"collision_primitives": [_cylinder_primitive([1.0, 0.0, 0.0])]},
        }
        joints = {"j": {"parent": "a", "child": "b"}}

        Collision._smooth_cylinder_axes_by_chain(links, joints, Collision.DEFAULT_SETTINGS)

        self.assertEqual("", links["a"]["collision_primitives"][0]["smoothing_group"])
        self.assertEqual("", links["b"]["collision_primitives"][0]["smoothing_group"])


class CoacdToolTests(unittest.TestCase):
    def test_parser_defaults_use_envelope_without_switches(self):
        parser = decompose_collision_meshes._build_parser()
        args = parser.parse_args(["robot.urdf"])

        self.assertEqual(16, args.max_convex_hulls)
        self.assertEqual(64, args.envelope_voxel_count)
        self.assertEqual(3, args.envelope_close_iterations)
        self.assertFalse(hasattr(args, "envelope"))
        self.assertFalse(hasattr(args, "no_envelope"))

    def test_progress_bar_is_stable(self):
        self.assertEqual("[############------------]", decompose_collision_meshes._progress_bar(13, 27))

    def test_missing_coacd_returns_error(self):
        old_coacd = sys.modules.pop("coacd", None)
        try:
            code = decompose_collision_meshes.main(["missing.urdf"])
        finally:
            if old_coacd is not None:
                sys.modules["coacd"] = old_coacd

        self.assertEqual(1, code)

    def test_fake_coacd_replaces_collision_with_convex_meshes(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            mesh_dir = root / "meshes"
            urdf_dir = root / "urdf"
            mesh_dir.mkdir()
            urdf_dir.mkdir()
            _write_box_stl(mesh_dir / "part.stl", 10.0, 10.0, 10.0)
            urdf_path = urdf_dir / "robot.urdf"
            urdf_path.write_text(
                """<?xml version="1.0"?>
<robot name="robot">
  <link name="base_link">
    <visual><origin xyz="0 0 0" rpy="0 0 0"/><geometry><mesh filename="../meshes/part.stl" scale="0.001 0.001 0.001"/></geometry></visual>
    <collision><geometry><box size="1 1 1"/></geometry></collision>
  </link>
</robot>
""",
                encoding="utf-8",
            )
            with _fake_coacd_and_trimesh() as fake:
                output = decompose_collision_meshes.process_urdf(urdf_path)

            tree = ElementTree.parse(output)
            visual = tree.find(".//visual/geometry/mesh")
            collisions = tree.findall(".//collision/geometry/mesh")

            self.assertEqual("../meshes/part.stl", visual.get("filename"))
            self.assertEqual(2, len(collisions))
            self.assertTrue((root / "meshes" / "collision_coacd" / "base_link_0.stl").exists())
            self.assertTrue((root / "debug_collision_coacd.csv").exists())
            self.assertTrue(fake.coacd_received_envelope)

    def test_envelope_mesh_is_non_empty(self):
        with _fake_coacd_and_trimesh():
            mesh = _FakeMesh()
            envelope = decompose_collision_meshes._make_envelope_mesh(
                mesh,
                sys.modules["trimesh"],
                decompose_collision_meshes.Settings(),
            )

        self.assertIsNot(mesh, envelope)
        self.assertGreater(len(envelope.faces), 0)


def _box_points(x, y, z):
    return [
        [sx * x * 0.5, sy * y * 0.5, sz * z * 0.5]
        for sx in (-1.0, 1.0)
        for sy in (-1.0, 1.0)
        for sz in (-1.0, 1.0)
    ]


def _dense_box_points(x, y, z):
    points = []
    for px in (-0.5, 0.0, 0.5):
        for py in (-0.5, 0.0, 0.5):
            for pz in (-0.5, 0.0, 0.5):
                points.append([px * x, py * y, pz * z])
    return points


def _translated(points, offset):
    return [[point[i] + offset[i] for i in range(3)] for point in points]


def _cylinder_primitive(axis):
    normalized = Collision._normalize(axis)
    rotation = Collision._rotation_with_z_axis(Collision._identity_rotation(), normalized)
    rpy = Collision._matrix_to_rpy(Collision._transform_from_center_rotation([0.0, 0.0, 0.0], rotation))
    return {
        "type": "cylinder",
        "axis": normalized,
        "raw_axis": normalized,
        "rpy": rpy,
        "size": (0.002, 0.020),
        "smoothing_group": "",
        "smoothed_axis": "",
        "note": "",
    }


def _sphere_primitive(center):
    return {
        "type": "sphere",
        "xyz": center,
        "rpy": [0.0, 0.0, 0.0],
        "size": (0.002,),
        "smoothing_group": "",
        "smoothed_axis": "",
        "note": "",
    }


def _capsule_primitives(axis, lateral_offset):
    cylinder = _cylinder_primitive(axis)
    cylinder["xyz"] = [0.0, 0.0, 0.0]
    normalized = Collision._normalize(axis)
    return [
        cylinder,
        _sphere_primitive([
            -0.010 * normalized[0] + lateral_offset,
            -0.010 * normalized[1],
            -0.010 * normalized[2],
        ]),
        _sphere_primitive([
            0.010 * normalized[0] + lateral_offset,
            0.010 * normalized[1],
            0.010 * normalized[2],
        ]),
    ]


def _translated_primitives(primitives, offset):
    translated = []
    for primitive in primitives:
        moved = dict(primitive)
        moved["xyz"] = [
            primitive.get("xyz", [0.0, 0.0, 0.0])[i] + offset[i]
            for i in range(3)
        ]
        translated.append(moved)
    return translated


def _translation_frame_cm(x, y, z):
    return [
        1.0, 0.0, 0.0, x,
        0.0, 1.0, 0.0, y,
        0.0, 0.0, 1.0, z,
        0.0, 0.0, 0.0, 1.0,
    ]


def _cylinder_center_base(link):
    cylinder = [p for p in link["collision_primitives"] if p["type"] == "cylinder"][0]
    return Collision._link_point_to_base(link, cylinder["xyz"])


def _distance_to_axis(point, center, axis):
    projected = Collision._project_point_to_axis(point, center, Collision._normalize(axis))
    delta = [point[i] - projected[i] for i in range(3)]
    return sum(value * value for value in delta) ** 0.5


def _dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def _cylinder_points(radius, length, count=32):
    points = []
    for z in (-length * 0.5, length * 0.5):
        points.extend(_ring_points(radius, z, count))
    return points


def _multi_ring_cylinder_points(radius, length, rings, count=32):
    points = []
    for index in range(rings):
        z = -length * 0.5 + length * float(index) / float(max(rings - 1, 1))
        points.extend(_ring_points(radius, z, count))
    return points


def _ring_points(radius, z, count=32):
    points = []
    for i in range(count):
        angle = 2.0 * 3.141592653589793 * i / count
        points.append([radius * __import__("math").cos(angle), radius * __import__("math").sin(angle), z])
    return points


def _capsule_points(radius, length, count=32):
    points = _cylinder_points(radius, length, count)
    points.append([0.0, 0.0, -length * 0.5 - radius])
    points.append([0.0, 0.0, length * 0.5 + radius])
    return points


def _write_box_stl(path, x, y, z):
    vertices = [
        (-x / 2, -y / 2, -z / 2),
        (x / 2, -y / 2, -z / 2),
        (x / 2, y / 2, -z / 2),
        (-x / 2, y / 2, -z / 2),
        (-x / 2, -y / 2, z / 2),
        (x / 2, -y / 2, z / 2),
        (x / 2, y / 2, z / 2),
        (-x / 2, y / 2, z / 2),
    ]
    triangles = [
        (0, 1, 2), (0, 2, 3),
        (4, 6, 5), (4, 7, 6),
        (0, 4, 5), (0, 5, 1),
        (1, 5, 6), (1, 6, 2),
        (2, 6, 7), (2, 7, 3),
        (3, 7, 4), (3, 4, 0),
    ]
    with path.open("w", encoding="ascii") as handle:
        handle.write("solid box\n")
        for tri in triangles:
            handle.write("facet normal 0 0 0\nouter loop\n")
            for index in tri:
                handle.write("vertex {} {} {}\n".format(*vertices[index]))
            handle.write("endloop\nendfacet\n")
        handle.write("endsolid box\n")


class _fake_coacd_and_trimesh:
    def __enter__(self):
        self.old_coacd = sys.modules.get("coacd")
        self.old_trimesh = sys.modules.get("trimesh")
        self.coacd_received_envelope = False
        coacd = types.ModuleType("coacd")

        def make_coacd_mesh(vertices, faces):
            is_envelope = bool(vertices and vertices[0][0] == 9.0)
            return types.SimpleNamespace(vertices=vertices, faces=faces, is_envelope=is_envelope)

        coacd.Mesh = make_coacd_mesh

        def run_coacd(mesh, **_kwargs):
            self.coacd_received_envelope = getattr(mesh, "is_envelope", False)
            return [
                (mesh.vertices, mesh.faces),
                (mesh.vertices, mesh.faces),
            ]

        coacd.run_coacd = run_coacd
        trimesh = types.ModuleType("trimesh")
        trimesh.Scene = _FakeScene
        trimesh.Trimesh = _FakeMesh
        trimesh.util = types.SimpleNamespace(concatenate=lambda geometries: geometries[0])
        trimesh.voxel = types.SimpleNamespace(VoxelGrid=_FakeVoxelGrid)
        trimesh.load = lambda *_args, **_kwargs: _FakeMesh()
        sys.modules["coacd"] = coacd
        sys.modules["trimesh"] = trimesh
        return self

    def __exit__(self, *_exc):
        if self.old_coacd is None:
            sys.modules.pop("coacd", None)
        else:
            sys.modules["coacd"] = self.old_coacd
        if self.old_trimesh is None:
            sys.modules.pop("trimesh", None)
        else:
            sys.modules["trimesh"] = self.old_trimesh


class _FakeScene:
    geometry = {}


class _FakeMesh:
    def __init__(self, vertices=None, faces=None, process=False):
        self.vertices = vertices if vertices is not None else [(0, 0, 0), (1, 0, 0), (0, 1, 0), (0, 0, 1)]
        self.faces = faces if faces is not None else [(0, 1, 2), (0, 1, 3)]
        self.extents = (1.0, 1.0, 1.0)
        self.is_envelope = False

    def copy(self):
        return _FakeMesh(list(self.vertices), list(self.faces))

    def voxelized(self, pitch):
        return _FakeVoxels()

    def process(self, validate=True):
        return None

    def merge_vertices(self):
        return None

    def remove_unreferenced_vertices(self):
        return None

    def apply_translation(self, _translation):
        return self

    def apply_transform(self, _transform):
        return self

    def export(self, path):
        Path(path).write_text("solid fake\nendsolid fake\n", encoding="ascii")


class _FakeVoxels:
    matrix = __import__("numpy").array([[[True]]])
    transform = [
        [1.0, 0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]


class _FakeVoxelGrid:
    def __init__(self, matrix, transform=None):
        self.matrix = matrix
        self.transform = transform

    @property
    def marching_cubes(self):
        mesh = _FakeMesh(
            vertices=[(9.0, 0.0, 0.0), (10.0, 0.0, 0.0), (9.0, 1.0, 0.0), (9.0, 0.0, 1.0)],
            faces=[(0, 1, 2), (0, 1, 3)],
        )
        mesh.is_envelope = True
        return mesh


if __name__ == "__main__":
    unittest.main()
