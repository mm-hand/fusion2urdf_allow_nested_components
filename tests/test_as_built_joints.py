# -*- coding: utf-8 -*-

import sys
import types
import unittest
from unittest import mock


adsk = sys.modules.get("adsk") or types.ModuleType("adsk")
adsk.core = sys.modules.get("adsk.core") or types.ModuleType("adsk.core")
adsk.fusion = sys.modules.get("adsk.fusion") or types.ModuleType("adsk.fusion")
sys.modules.setdefault("adsk", adsk)
sys.modules.setdefault("adsk.core", adsk.core)
sys.modules.setdefault("adsk.fusion", adsk.fusion)

from Fusion_URDF_Exporter_ROS2.core import Joint
from Fusion_URDF_Exporter_ROS2.utils import utils


IDENTITY = [
    1.0, 0.0, 0.0, 0.0,
    0.0, 1.0, 0.0, 0.0,
    0.0, 0.0, 1.0, 0.0,
    0.0, 0.0, 0.0, 1.0,
]


class _Matrix:
    def __init__(self, values):
        self._values = values

    def asArray(self):
        return self._values


class _Vector:
    def __init__(self, values):
        self._values = values

    def asArray(self):
        return self._values


class _Limits:
    isMaximumValueEnabled = True
    isMinimumValueEnabled = True
    maximumValue = 0.25
    minimumValue = -0.25


class _Motion:
    jointType = 1
    rotationAxisVector = _Vector([0.0, 0.0, 1.0])
    rotationLimits = _Limits()

    def __init__(self, rotation_value=0.0):
        self.rotationValue = rotation_value


class _Occurrence:
    def __init__(self, name):
        self.name = name
        self.fullPathName = name
        self.transform = _Matrix(IDENTITY)


class _AsBuiltJoint:
    name = "Index_MCP_AA"
    entityToken = "as-built-token"
    jointMotion = _Motion()

    def __init__(self):
        self.jointMotion = _Motion()
        self.occurrenceOne = _Occurrence("child")
        self.occurrenceTwo = _Occurrence("parent")
        transform = list(IDENTITY)
        transform[3] = 2.0
        transform[7] = 3.0
        transform[11] = 4.0
        self.transform = _Matrix(transform)


class _Component:
    def __init__(self, joints=None, as_built_joints=None):
        self.joints = joints or []
        self.asBuiltJoints = as_built_joints or []
        self.occurrences = []


class AsBuiltJointTests(unittest.TestCase):
    def test_joint_records_include_as_built_joint_collection(self):
        regular = types.SimpleNamespace(name="regular", entityToken="regular-token")
        as_built = _AsBuiltJoint()
        root = _Component([regular], [as_built])

        records = utils.get_all_joint_records(root)

        self.assertEqual(
            [(record["joint"].name, record["source"]) for record in records],
            [
                ("regular", "fusion_joint"),
                ("Index_MCP_AA", "fusion_as_built_joint"),
            ],
        )

    def test_as_built_joint_uses_its_transform_for_both_endpoints(self):
        joint = _AsBuiltJoint()

        one = Joint._joint_frame_transform(joint, "one", IDENTITY)
        two = Joint._joint_frame_transform(joint, "two", IDENTITY)

        self.assertEqual(utils.matrix_translation(one), [2.0, 3.0, 4.0])
        self.assertEqual(two, one)

    def test_as_built_joint_builds_revolute_urdf_record(self):
        joint = _AsBuiltJoint()
        links = {
            "parent": {
                "link_frame_transform_cm": IDENTITY,
                "occurrence_transform_cm": IDENTITY,
            },
            "child": {
                "link_frame_transform_cm": IDENTITY,
                "occurrence_transform_cm": IDENTITY,
            },
        }
        joint_types = [
            "fixed", "revolute", "prismatic", "Cylinderical",
            "PinSlot", "Planner", "Ball",
        ]

        with mock.patch.object(utils, "resolve_link_occurrence", side_effect=lambda occ: occ), \
                mock.patch.object(utils, "occurrence_link_name", side_effect=lambda occ: occ.name):
            result = Joint._make_explicit_joint_dict(
                joint,
                joint_types,
                IDENTITY,
                links,
                "fusion_as_built_joint",
            )

        self.assertNotIn("error", result)
        self.assertEqual(result["type"], "revolute")
        self.assertEqual(result["parent"], "parent")
        self.assertEqual(result["child"], "child")
        self.assertEqual(result["axis"], [0.0, 0.0, 1.0])
        self.assertEqual(result["debug"]["source"], "fusion_as_built_joint")
        self.assertEqual(
            utils.matrix_translation(result["debug"]["joint_frame_transform_cm"]),
            [2.0, 3.0, 4.0],
        )

    def test_flattened_collections_include_assembly_constraints(self):
        regular = types.SimpleNamespace(name="regular", entityToken="regular-token")
        as_built = _AsBuiltJoint()
        assembly_constraint = types.SimpleNamespace(
            name="Index_MCP_AA",
            entityToken="constraint-token",
        )
        root = types.SimpleNamespace(
            allJoints=[regular],
            allAsBuiltJoints=[as_built],
            allAssemblyConstraints=[assembly_constraint],
        )

        records = utils.get_all_joint_records(root)

        self.assertEqual(
            [record["source"] for record in records],
            [
                "fusion_joint",
                "fusion_as_built_joint",
                "fusion_assembly_constraint",
            ],
        )

    def test_local_inferred_joint_supplements_incomplete_all_joints(self):
        regular = types.SimpleNamespace(
            name="regular",
            entityToken="regular-token",
        )
        inferred = types.SimpleNamespace(
            name="Index_MCP_AA",
            entityToken="inferred-token",
            jointMotion=None,
            geometricRelationships=[],
        )
        root = _Component([regular, inferred])
        root.allJoints = [regular]
        root.allAsBuiltJoints = []
        root.allAssemblyConstraints = []

        records = utils.get_all_joint_records(root)

        self.assertEqual(
            [(record["joint"].name, record["source"]) for record in records],
            [
                ("regular", "fusion_joint"),
                ("Index_MCP_AA", "fusion_joint"),
            ],
        )

    def test_joint_positions_are_zeroed_and_restored(self):
        joint = _AsBuiltJoint()
        joint.jointMotion.rotationValue = 0.7
        root = types.SimpleNamespace(
            allJoints=[joint],
            allAsBuiltJoints=[],
            allAssemblyConstraints=[],
        )

        states = utils.zero_joint_positions(root)

        self.assertEqual(joint.jointMotion.rotationValue, 0.0)
        utils.restore_joint_positions(states)
        self.assertEqual(joint.jointMotion.rotationValue, 0.7)

    def test_angle_assembly_constraint_exports_revolute_axis(self):
        child = _Occurrence("child")
        parent = _Occurrence("parent")
        child_entity = types.SimpleNamespace(
            assemblyContext=child,
            geometry=types.SimpleNamespace(
                origin=_Vector([2.0, 3.0, 4.0]),
                normal=_Vector([1.0, 0.0, 0.0]),
            ),
        )
        parent_entity = types.SimpleNamespace(
            assemblyContext=parent,
            geometry=types.SimpleNamespace(
                origin=_Vector([2.0, 3.0, 4.0]),
                normal=_Vector([0.0, 1.0, 0.0]),
            ),
        )
        reference = types.SimpleNamespace(
            geometry=types.SimpleNamespace(
                origin=_Vector([2.0, 3.0, 4.0]),
                direction=_Vector([0.0, 0.0, 1.0]),
            ),
        )
        relationship = types.SimpleNamespace(
            name="Index_MCP_AA",
            isMate=False,
            isSuppressed=False,
            entityOne=child_entity,
            entityTwo=parent_entity,
            angleReferenceEntity=reference,
            offsetOrAngle=types.SimpleNamespace(value=0.15),
        )
        constraint = types.SimpleNamespace(
            name="AA constraint set",
            geometricRelationships=[relationship],
        )
        links = {
            "parent": {
                "link_frame_transform_cm": IDENTITY,
                "occurrence_transform_cm": IDENTITY,
            },
            "child": {
                "link_frame_transform_cm": IDENTITY,
                "occurrence_transform_cm": IDENTITY,
            },
        }

        with mock.patch.object(utils, "resolve_link_occurrence", side_effect=lambda occ: occ), \
                mock.patch.object(utils, "occurrence_link_name", side_effect=lambda occ: occ.name):
            result = Joint._make_geometric_relationship_joint_dict(
                constraint,
                IDENTITY,
                links,
                "fusion_assembly_constraint",
            )

        self.assertNotIn("error", result)
        self.assertEqual(result["type"], "continuous")
        self.assertEqual(result["parent"], "parent")
        self.assertEqual(result["child"], "child")
        self.assertEqual(result["axis"], [0.0, 0.0, 1.0])
        self.assertEqual(result["debug"]["relationship_name"], "Index_MCP_AA")
        self.assertEqual(result["debug"]["fusion_zero_angle_rad"], 0.15)


if __name__ == "__main__":
    unittest.main()
