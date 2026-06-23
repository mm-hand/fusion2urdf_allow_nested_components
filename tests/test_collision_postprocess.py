# -*- coding: utf-8 -*-

import csv
import hashlib
import tempfile
import unittest
from pathlib import Path
from xml.etree import ElementTree

try:
    import trimesh
except ImportError:  # pragma: no cover
    trimesh = None

if trimesh is not None:
    from tools import postprocess_collision_meshes as processor
else:  # pragma: no cover
    processor = None


@unittest.skipIf(trimesh is None, "post-processing dependencies are not installed")
class CollisionPostprocessTests(unittest.TestCase):
    def _make_description(self, mesh, scale="0.001 0.001 0.001"):
        temporary = tempfile.TemporaryDirectory()
        root = Path(temporary.name)
        mesh_dir = root / "meshes"
        urdf_dir = root / "urdf"
        mesh_dir.mkdir()
        urdf_dir.mkdir()
        mesh_path = mesh_dir / "part.stl"
        mesh.export(str(mesh_path))
        urdf_path = urdf_dir / "robot.urdf"
        urdf_path.write_text(
            """<?xml version="1.0"?>
<robot name="robot">
  <link name="base_link">
    <visual><geometry><mesh filename="../meshes/part.stl" scale="{scale}"/></geometry></visual>
    <collision><origin xyz="0.1 0.2 0.3" rpy="0 0 0"/><geometry><mesh filename="../meshes/part.stl" scale="{scale}"/></geometry></collision>
  </link>
</robot>
""".format(scale=scale),
            encoding="utf-8",
        )
        return temporary, root, mesh_path, urdf_path

    def _collision_geometries(self, urdf_path):
        tree = ElementTree.parse(urdf_path)
        return [collision.find("geometry")[0].tag for collision in tree.findall(".//collision")]

    def test_generates_primitive_collision_without_changing_visual_or_source(self):
        box = trimesh.creation.box(extents=[20.0, 8.0, 4.0])
        temporary, root, mesh_path, urdf_path = self._make_description(box)
        self.addCleanup(temporary.cleanup)
        original_hash = hashlib.sha256(mesh_path.read_bytes()).hexdigest()
        original_urdf = urdf_path.read_bytes()

        output = processor.process_urdf(
            urdf_path,
            processor.Settings(trim_percent=0.0, padding_mm=0.0),
        )

        self.assertEqual(original_hash, hashlib.sha256(mesh_path.read_bytes()).hexdigest())
        self.assertEqual(original_urdf, urdf_path.read_bytes())
        tree = ElementTree.parse(output)
        visual = tree.find(".//visual/geometry/mesh")
        self.assertEqual("../meshes/part.stl", visual.get("filename"))
        self.assertEqual(["box"], self._collision_geometries(output))
        self.assertTrue((root / "debug_collision_primitives.csv").exists())

    def test_round_elongated_mesh_can_be_written_as_cylinder(self):
        cylinder = trimesh.creation.cylinder(radius=2.0, height=20.0, sections=48)
        temporary, _root, _mesh_path, urdf_path = self._make_description(cylinder)
        self.addCleanup(temporary.cleanup)

        output = processor.process_urdf(
            urdf_path,
            processor.Settings(trim_percent=0.0, padding_mm=0.0, capsule_ratio=99.0),
        )

        self.assertEqual(["cylinder"], self._collision_geometries(output))

    def test_default_finger_like_mesh_uses_capsule_like_primitives(self):
        capsule = trimesh.creation.capsule(radius=2.0, height=18.0, count=[24, 12])
        temporary, _root, _mesh_path, urdf_path = self._make_description(capsule)
        self.addCleanup(temporary.cleanup)

        output = processor.process_urdf(
            urdf_path,
            processor.Settings(trim_percent=0.0, padding_mm=0.0),
        )

        self.assertEqual(["cylinder", "sphere", "sphere"], self._collision_geometries(output))

    def test_small_surface_bump_is_trimmed_from_block_shape(self):
        block = trimesh.creation.box(extents=[10.0, 8.0, 4.0])
        bump = trimesh.creation.box(extents=[2.0, 1.0, 1.0])
        bump.apply_translation([6.0, 0.0, 0.0])
        source = trimesh.util.concatenate([block, bump])
        temporary, root, _mesh_path, urdf_path = self._make_description(source)
        self.addCleanup(temporary.cleanup)

        output = processor.process_urdf(
            urdf_path,
            processor.Settings(trim_percent=5.0, padding_mm=0.0, sample_points=10000),
        )

        tree = ElementTree.parse(output)
        size = [float(value) for value in tree.find(".//collision/geometry/box").get("size").split()]
        self.assertLess(max(size), 0.012)
        rows = list(csv.DictReader((root / "debug_collision_primitives.csv").read_text(encoding="utf-8-sig").splitlines()))
        self.assertEqual("box", rows[0]["primitive_type"])

    def test_failure_does_not_write_primitives_urdf(self):
        box = trimesh.creation.box(extents=[10.0, 10.0, 10.0])
        temporary, root, _mesh_path, urdf_path = self._make_description(box)
        self.addCleanup(temporary.cleanup)
        tree = ElementTree.parse(urdf_path)
        tree.find(".//collision/geometry/mesh").set("filename", "../meshes/missing.stl")
        tree.write(urdf_path, encoding="utf-8", xml_declaration=True)

        with self.assertRaises(FileNotFoundError):
            processor.process_urdf(urdf_path, processor.Settings())

        self.assertFalse((root / "urdf" / "robot_collision_primitives.urdf").exists())


if __name__ == "__main__":
    unittest.main()
