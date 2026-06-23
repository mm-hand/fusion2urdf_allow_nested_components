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

from tools import postprocess_collision_meshes as processor


@unittest.skipIf(trimesh is None, "post-processing dependencies are not installed")
class CollisionPostprocessTests(unittest.TestCase):
    def _make_description(self, mesh):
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
    <visual><geometry><mesh filename="../meshes/part.stl" scale="0.001 0.001 0.001"/></geometry></visual>
    <collision><geometry><mesh filename="../meshes/part.stl" scale="0.001 0.001 0.001"/></geometry></collision>
  </link>
</robot>
""",
            encoding="utf-8",
        )
        return temporary, root, mesh_path, urdf_path

    def test_generates_convex_collision_without_changing_visual_or_source(self):
        ring = trimesh.creation.annulus(r_min=3.0, r_max=8.0, height=4.0)
        detached = trimesh.creation.box(extents=[2.0, 2.0, 2.0])
        detached.apply_translation([10.0, 0.0, 0.0])
        source_mesh = trimesh.util.concatenate([ring, detached])
        temporary, root, mesh_path, urdf_path = self._make_description(source_mesh)
        self.addCleanup(temporary.cleanup)
        original_hash = hashlib.sha256(mesh_path.read_bytes()).hexdigest()
        original_urdf = urdf_path.read_bytes()

        output = processor.process_urdf(
            urdf_path,
            processor.Settings(feature_size_mm=0.0, voxel_size_mm=1.0),
        )

        self.assertEqual(original_hash, hashlib.sha256(mesh_path.read_bytes()).hexdigest())
        self.assertEqual(original_urdf, urdf_path.read_bytes())
        tree = ElementTree.parse(output)
        visual = tree.find(".//visual/geometry/mesh")
        collision = tree.find(".//collision/geometry/mesh")
        self.assertEqual("../meshes/part.stl", visual.get("filename"))
        self.assertEqual("../meshes/collision_convex/part_convex.stl", collision.get("filename"))
        collision_path = root / "meshes" / "collision_convex" / "part_convex.stl"
        collision_mesh = processor._load_mesh(collision_path)
        errors, metrics = processor.validate_convex_mesh(collision_mesh)
        self.assertEqual([], errors)
        self.assertEqual(1, metrics["connected_components"])
        self.assertTrue(metrics["watertight"])
        self.assertTrue(metrics["convex"])

    def test_thin_mesh_automatically_reduces_feature_size(self):
        thin = trimesh.creation.box(extents=[20.0, 8.0, 1.0])
        temporary, root, _mesh_path, urdf_path = self._make_description(thin)
        self.addCleanup(temporary.cleanup)

        processor.process_urdf(
            urdf_path,
            processor.Settings(feature_size_mm=3.0, voxel_size_mm=0.5),
        )

        csv_text = (root / "debug_mesh_postprocess.csv").read_text(encoding="utf-8-sig")
        self.assertIn("success", csv_text)
        row = list(csv.DictReader(csv_text.splitlines()))[0]
        self.assertLess(float(row["selected_feature_mm"]), 3.0)

    def test_failure_does_not_write_lowpoly_urdf(self):
        box = trimesh.creation.box(extents=[10.0, 10.0, 10.0])
        temporary, root, _mesh_path, urdf_path = self._make_description(box)
        self.addCleanup(temporary.cleanup)
        tree = ElementTree.parse(urdf_path)
        tree.find(".//collision/geometry/mesh").set("filename", "../meshes/missing.stl")
        tree.write(urdf_path, encoding="utf-8", xml_declaration=True)

        with self.assertRaises(FileNotFoundError):
            processor.process_urdf(urdf_path, processor.Settings())

        self.assertFalse((root / "urdf" / "robot_collision_lowpoly.urdf").exists())


if __name__ == "__main__":
    unittest.main()
