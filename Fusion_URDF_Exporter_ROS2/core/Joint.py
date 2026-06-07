# -*- coding: utf-8 -*-
"""
URDF joint generation and generic Fusion joint-frame extraction.
"""

from xml.etree.ElementTree import Element, SubElement
from ..utils import utils


JOINT_FRAME_TRANSLATION_TOLERANCE_CM = 0.05


class Joint:
    def __init__(self, name, xyz, rpy, axis, parent, child, joint_type, upper_limit, lower_limit):
        self.name = name
        self.type = joint_type
        self.xyz = xyz
        self.rpy = rpy or [0.0, 0.0, 0.0]
        self.parent = parent
        self.child = child
        self.axis = axis
        self.upper_limit = upper_limit
        self.lower_limit = lower_limit
        self.joint_xml = None

    def make_joint_xml(self):
        joint = Element('joint')
        joint.attrib = {'name': self.name, 'type': self.type}

        origin = SubElement(joint, 'origin')
        origin.attrib = {
            'xyz': ' '.join([str(value) for value in self.xyz]),
            'rpy': ' '.join([str(value) for value in self.rpy]),
        }
        parent = SubElement(joint, 'parent')
        parent.attrib = {'link': self.parent}
        child = SubElement(joint, 'child')
        child.attrib = {'link': self.child}

        if self.type in ['revolute', 'continuous', 'prismatic']:
            axis = SubElement(joint, 'axis')
            axis.attrib = {'xyz': ' '.join([str(value) for value in self.axis])}
        if self.type in ['revolute', 'prismatic']:
            limit = SubElement(joint, 'limit')
            limit.attrib = {
                'upper': str(self.upper_limit),
                'lower': str(self.lower_limit),
                'effort': '100',
                'velocity': '100',
            }

        self.joint_xml = "\n".join(utils.prettify(joint).split("\n")[1:])


def make_joints_dict(root, msg, links_dict):
    joint_type_list = [
        'fixed', 'revolute', 'prismatic', 'Cylinderical',
        'PinSlot', 'Planner', 'Ball',
    ]
    success_msg = msg
    joints_dict = {}
    explicit_child_links = set()
    used_joint_names = set()
    sanitized_joint_name_counts = {}

    joint_records = utils.get_all_joint_records(root)
    base_link = _find_base_link(links_dict)
    if base_link is None:
        return {}, 'There is no base_link. Please set base_link and run again.'
    world_to_base = utils.matrix_inverse_rigid(
        utils.matrix_to_list(base_link.get('occurrence').transform)
    )

    for record in joint_records:
        joint = record['joint']
        sanitized_name = utils.sanitize_name(joint.name)
        sanitized_joint_name_counts[sanitized_name] = sanitized_joint_name_counts.get(sanitized_name, 0) + 1

    for record in joint_records:
        joint = record['joint']
        joint_dict = _make_explicit_joint_dict(joint, joint_type_list, world_to_base, links_dict)
        if joint_dict.get('error'):
            return joints_dict, joint_dict['error']

        child = joint_dict['child']
        if child in explicit_child_links:
            return joints_dict, '{} is the child of more than one explicit joint. URDF requires a tree structure.'.format(child)
        explicit_child_links.add(child)

        joint_name = utils.sanitize_name(joint.name)
        if sanitized_joint_name_counts.get(joint_name, 0) > 1:
            joint_name = '{}_{}'.format(child, joint_name)
        joint_name = utils.make_unique_name(joint_name, used_joint_names)
        joint_dict['debug']['exported_joint_name'] = joint_name
        joints_dict[joint_name] = joint_dict

    _add_implicit_fixed_joints(joints_dict, links_dict, explicit_child_links, used_joint_names)
    _finalize_joint_origins(joints_dict, links_dict)
    return joints_dict, success_msg


def _make_explicit_joint_dict(joint, joint_type_list, world_to_base, links_dict):
    joint_type = _joint_motion_type(joint, joint_type_list)
    parent_occ = utils.resolve_link_occurrence(joint.occurrenceTwo)
    child_occ = utils.resolve_link_occurrence(joint.occurrenceOne)
    if parent_occ is None or child_occ is None:
        return {
            'error': (
                '{} references an empty assembly with zero or multiple geometry-bearing descendants. '
                'Place the Fusion joint on a geometry-bearing link occurrence, or simplify the assembly endpoint.'
            ).format(joint.name)
        }
    parent = utils.occurrence_link_name(parent_occ)
    child = utils.occurrence_link_name(child_occ)

    if parent not in links_dict:
        return {'error': '{} parent occurrence was not exported as a link.'.format(joint.name)}
    if child not in links_dict:
        return {'error': '{} child occurrence was not exported as a link.'.format(joint.name)}
    if parent == child:
        return {'error': '{} connects a link to itself. Check Component1 and Component2.'.format(joint.name)}

    raw_origin_one = _safe_joint_origin(joint, 'one')
    raw_origin_two = _safe_joint_origin(joint, 'two')
    geometry_one = _joint_frame_transform(joint, 'one', world_to_base)
    geometry_two = _joint_frame_transform(joint, 'two', world_to_base)
    fallback_one = _fallback_joint_frame(joint.occurrenceOne, raw_origin_one, world_to_base)
    fallback_two = _fallback_joint_frame(joint.occurrenceTwo, raw_origin_two, world_to_base)

    candidates = {
        'geometry_one_transform': geometry_one,
        'geometry_two_transform': geometry_two,
        'occurrence_one_origin_transform': fallback_one,
        'occurrence_two_origin_transform': fallback_two,
    }
    selected_name, selected_transform, selection_error = _select_joint_frame(candidates)
    if selected_transform is None:
        return {'error': "{} doesn't have a usable joint origin. Please set the joint origin and run again.".format(joint.name)}
    if selection_error is not None and selection_error > JOINT_FRAME_TRANSLATION_TOLERANCE_CM:
        return {
            'error': (
                '{} has inconsistent joint origins. Candidate difference is {:.6f} cm; '
                'check Component1/Component2 and the Fusion joint origin.'
            ).format(joint.name, selection_error)
        }

    selected_link_frame = utils.world_aligned_frame(selected_transform)
    links_dict[child]['link_frame_transform_cm'] = selected_link_frame
    links_dict[child]['link_frame_source'] = 'explicit_joint:{}'.format(joint.name)

    raw_axis = _raw_axis(joint, joint_type)
    axis = [0.0, 0.0, 0.0]
    if joint_type in ['revolute', 'continuous', 'prismatic']:
        axis = _axis_in_base_frame(raw_axis, world_to_base)
        if axis is None:
            return {'error': "{} doesn't have a usable joint axis.".format(joint.name)}

    upper_limit, lower_limit, exported_type, limit_error = _limits(joint, joint_type)
    if limit_error:
        return {'error': limit_error}

    debug = {
        'source': 'fusion_joint',
        'joint_name': joint.name,
        'occurrence_one': _safe_occ_name(joint.occurrenceOne),
        'occurrence_two': _safe_occ_name(joint.occurrenceTwo),
        'resolved_parent_link': parent,
        'resolved_child_link': child,
        'joint_type': exported_type,
        'raw_axis': raw_axis,
        'axis_in_base_frame': axis,
        'raw_origin_one': raw_origin_one,
        'raw_origin_two': raw_origin_two,
        'candidate_error_cm': selection_error,
        'selected_candidate': selected_name,
        'joint_frame_transform_cm': selected_transform,
        'selected_link_frame_transform_cm': selected_link_frame,
        'origin_candidates': candidates,
        'occurrence_one_transform_cm': links_dict[child].get('occurrence_transform_cm'),
        'occurrence_two_transform_cm': links_dict[parent].get('occurrence_transform_cm'),
        'selection_reason': 'selected Fusion joint translation; link frame axes stay aligned with base_link',
        'origin_warning': '',
    }

    return {
        'type': exported_type,
        'axis': axis,
        'upper_limit': upper_limit,
        'lower_limit': lower_limit,
        'parent': parent,
        'child': child,
        'debug': debug,
    }


def _add_implicit_fixed_joints(joints_dict, links_dict, explicit_child_links, used_joint_names):
    for link_name in links_dict:
        if link_name == 'base_link' or link_name in explicit_child_links:
            continue

        parent = links_dict[link_name].get('parent_link') or 'base_link'
        if parent == link_name:
            continue

        joint_name = utils.make_unique_name(link_name + '_fixed_joint', used_joint_names)
        joints_dict[joint_name] = {
            'type': 'fixed',
            'axis': [0.0, 0.0, 0.0],
            'upper_limit': 0.0,
            'lower_limit': 0.0,
            'parent': parent,
            'child': link_name,
            'debug': {
                'source': 'implicit_fixed_joint',
                'joint_name': link_name + '_fixed_joint',
                'exported_joint_name': joint_name,
                'resolved_parent_link': parent,
                'resolved_child_link': link_name,
                'joint_type': 'fixed',
                'selected_candidate': 'assembly_parent_translation',
                'joint_frame_transform_cm': links_dict[link_name].get('link_frame_transform_cm'),
                'selected_link_frame_transform_cm': links_dict[link_name].get('link_frame_transform_cm'),
                'origin_candidates': {
                    'occurrence_transform': links_dict[link_name].get('occurrence_transform_cm'),
                },
                'selection_reason': 'preserve Fusion occurrence hierarchy using base-aligned link axes',
                'origin_warning': '',
            },
        }


def _finalize_joint_origins(joints_dict, links_dict):
    for joint_name in joints_dict:
        joint = joints_dict[joint_name]
        parent_frame = links_dict[joint['parent']].get('link_frame_transform_cm')
        child_frame = links_dict[joint['child']].get('link_frame_transform_cm')
        relative = utils.matrix_multiply(utils.matrix_inverse_rigid(parent_frame), child_frame)

        joint['origin_xyz'] = utils.cm_to_m_vector(utils.matrix_translation(relative))
        joint['origin_rpy'] = utils.rounded_vector(utils.matrix_to_urdf_rpy(relative))
        joint['xyz'] = joint['origin_xyz']
        joint['rpy'] = joint['origin_rpy']

        debug = joint.setdefault('debug', {})
        debug['parent_link_frame_transform_cm'] = parent_frame
        debug['child_link_frame_transform_cm'] = child_frame
        debug['final_urdf_origin_xyz'] = joint['origin_xyz']
        debug['final_urdf_origin_rpy'] = joint['origin_rpy']
        debug['exported_axis'] = joint['axis']


def _select_joint_frame(candidates):
    ordered = [
        ('geometry_one_transform', candidates.get('geometry_one_transform')),
        ('geometry_two_transform', candidates.get('geometry_two_transform')),
        ('occurrence_one_origin_transform', candidates.get('occurrence_one_origin_transform')),
        ('occurrence_two_origin_transform', candidates.get('occurrence_two_origin_transform')),
    ]
    available = [(name, value) for name, value in ordered if value is not None]
    if not available:
        return None, None, None

    one = candidates.get('geometry_one_transform') or candidates.get('occurrence_one_origin_transform')
    two = candidates.get('geometry_two_transform') or candidates.get('occurrence_two_origin_transform')
    error = utils.vector_distance(utils.matrix_translation(one), utils.matrix_translation(two))
    return available[0][0], available[0][1], error


def _joint_frame_transform(joint, side, world_to_base):
    try:
        matrix = joint.geometryOneTransform if side == 'one' else joint.geometryTwoTransform
        return utils.matrix_multiply(world_to_base, utils.matrix_to_list(matrix))
    except:
        return None


def _fallback_joint_frame(occ, raw_origin, world_to_base):
    if occ is None or raw_origin is None:
        return None
    occ_world = utils.matrix_to_list(occ.transform)
    if occ_world is None:
        return None
    point_world = utils.transform_point(occ_world, raw_origin)
    point_base = utils.transform_point(world_to_base, point_world)
    occ_base = utils.matrix_multiply(world_to_base, occ_world)
    frame = list(occ_base)
    frame[3], frame[7], frame[11] = point_base
    return frame


def _axis_in_base_frame(raw_axis, world_to_base):
    axis_base = utils.transform_vector(world_to_base, raw_axis)
    return utils.rounded_vector(utils.normalize_vector(axis_base))


def _raw_axis(joint, joint_type):
    try:
        if joint_type == 'revolute':
            return list(joint.jointMotion.rotationAxisVector.asArray())
        if joint_type == 'prismatic':
            return list(joint.jointMotion.slideDirectionVector.asArray())
    except:
        pass
    return [0.0, 0.0, 0.0]


def _limits(joint, joint_type):
    if joint_type == 'revolute':
        max_enabled = joint.jointMotion.rotationLimits.isMaximumValueEnabled
        min_enabled = joint.jointMotion.rotationLimits.isMinimumValueEnabled
        if max_enabled and min_enabled:
            return (
                round(joint.jointMotion.rotationLimits.maximumValue, 6),
                round(joint.jointMotion.rotationLimits.minimumValue, 6),
                'revolute',
                None,
            )
        if max_enabled and not min_enabled:
            return 0.0, 0.0, joint_type, joint.name + ' is not set its lower limit. Please set it and try again.'
        if not max_enabled and min_enabled:
            return 0.0, 0.0, joint_type, joint.name + ' is not set its upper limit. Please set it and try again.'
        return 0.0, 0.0, 'continuous', None

    if joint_type == 'prismatic':
        max_enabled = joint.jointMotion.slideLimits.isMaximumValueEnabled
        min_enabled = joint.jointMotion.slideLimits.isMinimumValueEnabled
        if max_enabled and min_enabled:
            return (
                round(joint.jointMotion.slideLimits.maximumValue / 100.0, 6),
                round(joint.jointMotion.slideLimits.minimumValue / 100.0, 6),
                'prismatic',
                None,
            )
        if max_enabled and not min_enabled:
            return 0.0, 0.0, joint_type, joint.name + ' is not set its lower limit. Please set it and try again.'
        if not max_enabled and min_enabled:
            return 0.0, 0.0, joint_type, joint.name + ' is not set its upper limit. Please set it and try again.'

    return 0.0, 0.0, joint_type, None


def _joint_motion_type(joint, joint_type_list):
    try:
        return joint_type_list[joint.jointMotion.jointType]
    except:
        return 'fixed'


def _safe_joint_origin(joint, side):
    try:
        obj = joint.geometryOrOriginOne if side == 'one' else joint.geometryOrOriginTwo
    except:
        return None
    try:
        return list(obj.origin.asArray())
    except:
        try:
            return list(obj.geometry.origin.asArray())
        except:
            return None


def _find_base_link(links_dict):
    return links_dict.get('base_link')


def _safe_occ_name(occ):
    try:
        return occ.fullPathName
    except:
        try:
            return occ.name
        except:
            return 'None'
