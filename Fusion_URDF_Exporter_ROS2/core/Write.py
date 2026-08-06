# -*- coding: utf-8 -*-
"""
Pure URDF and debug file writers.
"""

import csv
import os
from . import Link, Joint
from ..utils import utils


def write_plain_urdf(joints_dict, links_dict, package_name, robot_name, save_dir):
    try:
        os.mkdir(os.path.join(save_dir, 'urdf'))
    except:
        pass

    file_name = os.path.join(save_dir, 'urdf', robot_name + '.urdf')
    with open(file_name, mode='w') as f:
        f.write('<?xml version="1.0" ?>\n')
        f.write('<robot name="{}">\n'.format(robot_name))
        f.write('\n')
        f.write('<material name="silver">\n')
        f.write('  <color rgba="0.700 0.700 0.700 1.000"/>\n')
        f.write('</material>\n')
        f.write('\n')

        for link_name in _ordered_links(links_dict):
            link_data = links_dict[link_name]
            link = Link.Link(
                name=link_name,
                mesh_filename=link_data.get('mesh_filename'),
                visual_xyz=link_data.get('visual_origin_xyz'),
                visual_rpy=link_data.get('visual_origin_rpy'),
                collision_xyz=link_data.get('collision_origin_xyz'),
                collision_rpy=link_data.get('collision_origin_rpy'),
                collision_primitives=link_data.get('collision_primitives'),
                mass=link_data.get('mass'),
                inertial_xyz=link_data.get('inertial_origin_xyz'),
                inertial_rpy=link_data.get('inertial_origin_rpy'),
                inertia_tensor=link_data.get('inertia'),
            )
            link.make_link_xml()
            f.write(link.link_xml)
            f.write('\n')

        for joint_name in joints_dict:
            joint_data = joints_dict[joint_name]
            joint = Joint.Joint(
                name=joint_name,
                joint_type=joint_data.get('type'),
                xyz=joint_data.get('origin_xyz', [0.0, 0.0, 0.0]),
                rpy=joint_data.get('origin_rpy', [0.0, 0.0, 0.0]),
                axis=joint_data.get('axis', [0.0, 0.0, 0.0]),
                parent=joint_data.get('parent'),
                child=joint_data.get('child'),
                upper_limit=joint_data.get('upper_limit', 0.0),
                lower_limit=joint_data.get('lower_limit', 0.0),
            )
            joint.make_joint_xml()
            f.write(joint.joint_xml)
            f.write('\n')

        f.write('</robot>\n')
    return file_name


def write_debug_export_graph(root, links_dict, joints_dict, save_dir, mesh_export_results=None):
    file_name = os.path.join(save_dir, 'debug_export_graph.txt')
    mesh_results_by_link = {}
    for result in mesh_export_results or []:
        mesh_results_by_link[result.get('link_name')] = result

    with open(file_name, mode='w') as f:
        f.write('Fusion URDF export debug graph\n')
        f.write('Units: Fusion transforms are centimeters. URDF origins are meters.\n')
        f.write('\n')

        f.write('links:\n')
        for link_name in _ordered_links(links_dict):
            link = links_dict[link_name]
            mesh_result = mesh_results_by_link.get(link_name)
            f.write('- link: {}\n'.format(link_name))
            f.write('  fullPathName: {}\n'.format(link.get('full_path')))
            f.write('  component.name: {}\n'.format(link.get('component_name')))
            f.write('  occurrence.name: {}\n'.format(link.get('occurrence_name')))
            f.write('  parent link: {}\n'.format(link.get('parent_link')))
            f.write('  has mesh: {}\n'.format(link.get('has_mesh')))
            f.write('  body count: {}\n'.format(link.get('body_count')))
            f.write('  occurrence transform cm: {}\n'.format(_safe_value(link.get('occurrence_transform_cm'))))
            f.write('  link frame transform cm: {}\n'.format(_safe_value(link.get('link_frame_transform_cm'))))
            f.write('  link frame source: {}\n'.format(link.get('link_frame_source')))
            f.write('  visual origin xyz/rpy: {} / {}\n'.format(
                _safe_value(link.get('visual_origin_xyz')),
                _safe_value(link.get('visual_origin_rpy')),
            ))
            f.write('  inertial origin xyz/rpy: {} / {}\n'.format(
                _safe_value(link.get('inertial_origin_xyz')),
                _safe_value(link.get('inertial_origin_rpy')),
            ))
            f.write('  collision primitives: {}\n'.format(_safe_value(link.get('collision_primitives'))))
            if mesh_result is not None:
                f.write('  expected mesh path: {}\n'.format(mesh_result.get('expected_mesh_path')))
                f.write('  copied body count: {}\n'.format(mesh_result.get('copied_body_count')))
                f.write('  exported mesh exists: {}\n'.format(mesh_result.get('exported')))
                f.write('  mesh export error: {}\n'.format(mesh_result.get('error')))
            f.write('\n')

        f.write('joints:\n')
        for joint_name in joints_dict:
            joint = joints_dict[joint_name]
            debug = joint.get('debug', {})
            f.write('- joint: {}\n'.format(joint_name))
            f.write('  source: {}\n'.format(debug.get('source')))
            f.write('  relationship: {}\n'.format(debug.get('relationship_name')))
            f.write('  Fusion zero angle rad: {}\n'.format(
                _safe_value(debug.get('fusion_zero_angle_rad'))
            ))
            f.write('  parent link: {}\n'.format(joint.get('parent')))
            f.write('  child link: {}\n'.format(joint.get('child')))
            f.write('  type: {}\n'.format(joint.get('type')))
            f.write('  occurrenceOne: {}\n'.format(debug.get('occurrence_one')))
            f.write('  occurrenceTwo: {}\n'.format(debug.get('occurrence_two')))
            f.write('  raw origin one cm: {}\n'.format(_safe_value(debug.get('raw_origin_one'))))
            f.write('  raw origin two cm: {}\n'.format(_safe_value(debug.get('raw_origin_two'))))
            f.write('  raw axis: {}\n'.format(_safe_value(debug.get('raw_axis'))))
            f.write('  selected candidate: {}\n'.format(debug.get('selected_candidate')))
            f.write('  candidate error cm: {}\n'.format(_safe_value(debug.get('candidate_error_cm'))))
            f.write('  joint frame transform cm: {}\n'.format(_safe_value(debug.get('joint_frame_transform_cm'))))
            f.write('  selected link frame transform cm: {}\n'.format(_safe_value(debug.get('selected_link_frame_transform_cm'))))
            f.write('  final URDF origin xyz/rpy: {} / {}\n'.format(
                _safe_value(joint.get('origin_xyz')),
                _safe_value(joint.get('origin_rpy')),
            ))
            f.write('  exported axis: {}\n'.format(_safe_value(joint.get('axis'))))
            f.write('  origin candidates: {}\n'.format(_safe_value(debug.get('origin_candidates'))))
            f.write('  selection reason: {}\n'.format(debug.get('selection_reason', '')))
            f.write('  warning: {}\n'.format(debug.get('origin_warning', '')))
            f.write('\n')


def write_debug_fusion_relationships(root, save_dir):
    """Write the raw Fusion relationship inventory before URDF conversion."""
    file_name = os.path.join(save_dir, 'debug_fusion_relationships.txt')
    with open(file_name, mode='w') as f:
        f.write('Fusion relationship inventory\n')
        f.write('Collected by merging flattened and component-local API collections.\n\n')
        for index, record in enumerate(utils.get_all_joint_records(root), start=1):
            obj = record.get('joint')
            f.write('- record: {}\n'.format(index))
            f.write('  source: {}\n'.format(record.get('source')))
            f.write('  name: {}\n'.format(_safe_attr(obj, 'name')))
            f.write('  object type: {}\n'.format(_safe_attr(obj, 'objectType')))
            motion = _safe_attr(obj, 'jointMotion', raw=True)
            if motion is not None:
                f.write('  joint type enum: {}\n'.format(_safe_attr(motion, 'jointType')))
                f.write('  rotation value rad: {}\n'.format(
                    _safe_attr(motion, 'rotationValue')
                ))
                f.write('  slide value cm: {}\n'.format(_safe_attr(motion, 'slideValue')))
            relationships = _safe_attr(obj, 'geometricRelationships', raw=True)
            if relationships is not None:
                try:
                    relationship_list = utils.collection_to_list(relationships)
                except:
                    relationship_list = []
                f.write('  relationship count: {}\n'.format(len(relationship_list)))
                for relationship_index, relationship in enumerate(relationship_list, start=1):
                    f.write('  - relationship: {}\n'.format(relationship_index))
                    f.write('    name: {}\n'.format(_safe_attr(relationship, 'name')))
                    f.write('    is mate: {}\n'.format(_safe_attr(relationship, 'isMate')))
                    f.write('    is suppressed: {}\n'.format(
                        _safe_attr(relationship, 'isSuppressed')
                    ))
                    f.write('    offset/angle value: {}\n'.format(
                        Joint._relationship_value(relationship)
                    ))
                    for side in ['One', 'Two']:
                        entity = _safe_attr(
                            relationship,
                            'entity' + side,
                            raw=True,
                        )
                        f.write('    entity{} type: {}\n'.format(
                            side,
                            _safe_attr(entity, 'objectType'),
                        ))
                        occurrence = Joint._entity_occurrence(entity)
                        f.write('    entity{} occurrence: {}\n'.format(
                            side,
                            Joint._safe_occ_name(occurrence),
                        ))
                    reference = _safe_attr(
                        relationship,
                        'angleReferenceEntity',
                        raw=True,
                    )
                    point, direction = Joint._entity_point_and_direction(reference)
                    f.write('    angle reference type: {}\n'.format(
                        _safe_attr(reference, 'objectType')
                    ))
                    f.write('    angle reference point cm: {}\n'.format(
                        _safe_value(point)
                    ))
                    f.write('    angle reference direction: {}\n'.format(
                        _safe_value(direction)
                    ))
            f.write('\n')


def write_debug_joint_origin_candidates(joints_dict, save_dir):
    file_name = os.path.join(save_dir, 'debug_joint_origin_candidates.csv')
    candidate_columns = [
        'geometry_one_transform',
        'geometry_two_transform',
        'occurrence_one_origin_transform',
        'occurrence_two_origin_transform',
        'occurrence_transform',
        'angle_reference_transform',
    ]
    fieldnames = [
        'joint_name',
        'unique_exported_joint_name',
        'source',
        'relationship_name',
        'fusion_zero_angle_rad',
        'joint_type',
        'parent_link',
        'child_link',
        'selected_candidate',
        'candidate_error_cm',
        'final_urdf_origin_xyz_m',
        'final_urdf_origin_rpy',
        'exported_axis',
        'raw_origin_one_cm',
        'raw_origin_two_cm',
        'raw_axis',
        'selected_link_frame_transform_cm',
        'selection_reason',
        'warning',
    ] + [column + '_cm' for column in candidate_columns]

    with open(file_name, mode='w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        for joint_name in joints_dict:
            joint = joints_dict[joint_name]
            debug = joint.get('debug', {})
            candidates = debug.get('origin_candidates', {}) or {}
            row = {
                'joint_name': _safe_value(debug.get('joint_name', joint_name)),
                'unique_exported_joint_name': _safe_value(joint_name),
                'source': _safe_value(debug.get('source')),
                'relationship_name': _safe_value(debug.get('relationship_name')),
                'fusion_zero_angle_rad': _safe_value(debug.get('fusion_zero_angle_rad')),
                'joint_type': _safe_value(joint.get('type')),
                'parent_link': _safe_value(joint.get('parent')),
                'child_link': _safe_value(joint.get('child')),
                'selected_candidate': _safe_value(debug.get('selected_candidate')),
                'candidate_error_cm': _safe_value(debug.get('candidate_error_cm')),
                'final_urdf_origin_xyz_m': _safe_value(joint.get('origin_xyz')),
                'final_urdf_origin_rpy': _safe_value(joint.get('origin_rpy')),
                'exported_axis': _safe_value(joint.get('axis')),
                'raw_origin_one_cm': _safe_value(debug.get('raw_origin_one')),
                'raw_origin_two_cm': _safe_value(debug.get('raw_origin_two')),
                'raw_axis': _safe_value(debug.get('raw_axis')),
                'selected_link_frame_transform_cm': _safe_value(debug.get('selected_link_frame_transform_cm')),
                'selection_reason': _safe_value(debug.get('selection_reason')),
                'warning': _safe_value(debug.get('origin_warning')),
            }
            for column in candidate_columns:
                row[column + '_cm'] = _safe_value(candidates.get(column))
            writer.writerow(row)


def write_debug_joint_origin_trace(joints_dict, links_dict, save_dir):
    file_name = os.path.join(save_dir, 'debug_joint_origin_trace.txt')
    with open(file_name, mode='w') as f:
        f.write('Fusion URDF joint origin calculation trace\n')
        f.write('Units: Fusion transforms are centimeters. URDF origins are meters.\n')
        f.write('\n')

        f.write('link frames:\n')
        for link_name in _ordered_links(links_dict):
            link = links_dict[link_name]
            f.write('- link: {}\n'.format(link_name))
            f.write('  frame source: {}\n'.format(link.get('link_frame_source')))
            f.write('  occurrence transform cm: {}\n'.format(_safe_value(link.get('occurrence_transform_cm'))))
            f.write('  link frame transform cm: {}\n'.format(_safe_value(link.get('link_frame_transform_cm'))))
            f.write('  visual origin xyz/rpy m/rad: {} / {}\n'.format(
                _safe_value(link.get('visual_origin_xyz')),
                _safe_value(link.get('visual_origin_rpy')),
            ))
        f.write('\n')

        f.write('joints:\n')
        for joint_name in joints_dict:
            joint = joints_dict[joint_name]
            debug = joint.get('debug', {})
            candidates = debug.get('origin_candidates', {}) or {}
            f.write('- joint: {}\n'.format(joint_name))
            f.write('  fusion name: {}\n'.format(debug.get('joint_name', joint_name)))
            f.write('  source: {}\n'.format(debug.get('source')))
            f.write('  relationship: {}\n'.format(debug.get('relationship_name')))
            f.write('  Fusion zero angle rad: {}\n'.format(
                _safe_value(debug.get('fusion_zero_angle_rad'))
            ))
            f.write('  topology: {} -> {} ({})\n'.format(
                joint.get('parent'),
                joint.get('child'),
                joint.get('type'),
            ))
            f.write('  occurrenceOne: {}\n'.format(debug.get('occurrence_one')))
            f.write('  occurrenceTwo: {}\n'.format(debug.get('occurrence_two')))
            f.write('  raw origin one cm: {}\n'.format(_safe_value(debug.get('raw_origin_one'))))
            f.write('  raw origin two cm: {}\n'.format(_safe_value(debug.get('raw_origin_two'))))
            f.write('  raw axis: {}\n'.format(_safe_value(debug.get('raw_axis'))))
            f.write('  candidates:\n')
            for name in sorted(candidates.keys()):
                f.write('    {}: {}\n'.format(name, _safe_value(candidates.get(name))))
            f.write('  selected candidate: {}\n'.format(debug.get('selected_candidate')))
            f.write('  candidate translation error cm: {}\n'.format(_safe_value(debug.get('candidate_error_cm'))))
            f.write('  selected full Fusion joint frame cm: {}\n'.format(_safe_value(debug.get('joint_frame_transform_cm'))))
            f.write('  selected base-aligned link frame cm: {}\n'.format(_safe_value(debug.get('selected_link_frame_transform_cm'))))
            f.write('  parent link frame cm: {}\n'.format(_safe_value(debug.get('parent_link_frame_transform_cm'))))
            f.write('  child link frame cm: {}\n'.format(_safe_value(debug.get('child_link_frame_transform_cm'))))
            f.write('  final URDF origin xyz/rpy: {} / {}\n'.format(
                _safe_value(joint.get('origin_xyz')),
                _safe_value(joint.get('origin_rpy')),
            ))
            f.write('  exported axis: {}\n'.format(_safe_value(joint.get('axis'))))
            f.write('  selection reason: {}\n'.format(debug.get('selection_reason', '')))
            f.write('  warning: {}\n'.format(debug.get('origin_warning', '')))
            f.write('\n')


def _ordered_links(links_dict):
    names = list(links_dict.keys())
    if 'base_link' in names:
        names.remove('base_link')
        return ['base_link'] + names
    return names


def _safe_value(value):
    if value is None:
        return ''
    if isinstance(value, dict):
        return '; '.join([
            '{}={}'.format(key, _safe_value(value[key]))
            for key in sorted(value.keys())
        ])
    if isinstance(value, list):
        return '[' + ', '.join([_safe_value(item) for item in value]) + ']'
    return str(value)


def _safe_attr(obj, attribute, raw=False):
    if obj is None:
        return None
    try:
        value = getattr(obj, attribute)
        return value if raw else _safe_value(value)
    except:
        return None
