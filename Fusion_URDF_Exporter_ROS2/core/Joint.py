# -*- coding: utf-8 -*-
"""
Created on Sun May 12 20:17:17 2019

@author: syuntoku
"""

import adsk, re
from xml.etree.ElementTree import Element, SubElement
from ..utils import utils

class Joint:
    def __init__(self, name, xyz, axis, parent, child, joint_type, upper_limit, lower_limit):
        """
        Attributes
        ----------
        name: str
            name of the joint
        type: str
            type of the joint(ex: rev)
        xyz: [x, y, z]
            coordinate of the joint
        axis: [x, y, z]
            coordinate of axis of the joint
        parent: str
            parent link
        child: str
            child link
        joint_xml: str
            generated xml describing about the joint
        tran_xml: str
            generated xml describing about the transmission
        """
        self.name = name
        self.type = joint_type
        self.xyz = xyz
        self.parent = parent
        self.child = child
        self.joint_xml = None
        self.tran_xml = None
        self.axis = axis  # for 'revolute' and 'continuous'
        self.upper_limit = upper_limit  # for 'revolute' and 'prismatic'
        self.lower_limit = lower_limit  # for 'revolute' and 'prismatic'
        
    def make_joint_xml(self):
        """
        Generate the joint_xml and hold it by self.joint_xml
        """
        joint = Element('joint')
        joint.attrib = {'name':self.name, 'type':self.type}
        
        origin = SubElement(joint, 'origin')
        origin.attrib = {'xyz':' '.join([str(_) for _ in self.xyz]), 'rpy':'0 0 0'}
        parent = SubElement(joint, 'parent')
        parent.attrib = {'link':self.parent}
        child = SubElement(joint, 'child')
        child.attrib = {'link':self.child}
        if self.type == 'revolute' or self.type == 'continuous' or self.type == 'prismatic':        
            axis = SubElement(joint, 'axis')
            axis.attrib = {'xyz':' '.join([str(_) for _ in self.axis])}
        if self.type == 'revolute' or self.type == 'prismatic':
            limit = SubElement(joint, 'limit')
            limit.attrib = {'upper': str(self.upper_limit), 'lower': str(self.lower_limit),
                            'effort': '100', 'velocity': '100'}
            
        self.joint_xml = "\n".join(utils.prettify(joint).split("\n")[1:])

    def make_transmission_xml(self):
        """
        Generate the tran_xml and hold it by self.tran_xml
        
        
        Notes
        -----------
        mechanicalTransmission: 1
        type: transmission interface/SimpleTransmission
        hardwareInterface: PositionJointInterface        
        """        
        
        tran = Element('transmission')
        tran.attrib = {'name':self.name + '_tran'}
        
        joint_type = SubElement(tran, 'type')
        joint_type.text = 'transmission_interface/SimpleTransmission'
        
        joint = SubElement(tran, 'joint')
        joint.attrib = {'name':self.name}
        hardwareInterface_joint = SubElement(joint, 'hardwareInterface')
        hardwareInterface_joint.text = 'hardware_interface/EffortJointInterface'
        
        actuator = SubElement(tran, 'actuator')
        actuator.attrib = {'name':self.name + '_actr'}
        hardwareInterface_actr = SubElement(actuator, 'hardwareInterface')
        hardwareInterface_actr.text = 'hardware_interface/EffortJointInterface'
        mechanicalReduction = SubElement(actuator, 'mechanicalReduction')
        mechanicalReduction.text = '1'
        
        self.tran_xml = "\n".join(utils.prettify(tran).split("\n")[1:])


def make_joints_dict(root, msg):
    """
    joints_dict holds parent, axis and xyz informatino of the joints
    
    
    Parameters
    ----------
    root: adsk.fusion.Design.cast(product)
        Root component
    msg: str
        Tell the status
        
    Returns
    ----------
    joints_dict: 
        {name: {type, axis, upper_limit, lower_limit, parent, child, xyz}}
    msg: str
        Tell the status
    """

    joint_type_list = [
    'fixed', 'revolute', 'prismatic', 'Cylinderical',
    'PinSlot', 'Planner', 'Ball']  # these are the names in urdf

    def safe_origin(obj):
        try:
            return obj.origin.asArray()
        except:
            try:
                return obj.geometry.origin.asArray()
            except:
                return None

    def safe_joint_origin(joint, one_or_two):
        try:
            if one_or_two == 'one':
                obj = joint.geometryOrOriginOne
            else:
                obj = joint.geometryOrOriginTwo
        except:
            return None
        return safe_origin(obj)

    def safe_transform(occ):
        try:
            return occ.transform.asArray()
        except:
            return None

    def safe_occ_name(occ):
        if occ is None:
            return None
        try:
            return occ.fullPathName
        except:
            return occ.name

    success_msg = msg
    joints_dict = {}
    explicit_child_links = set()
    used_joint_names = set()
    all_joint_records = utils.get_all_joint_records(root)
    parent_map = utils.get_occurrence_parent_map(root)
    context_anchors = {}
    sanitized_joint_name_counts = {}

    for record in all_joint_records:
        joint = record['joint']
        sanitized_name = utils.sanitize_name(joint.name)
        sanitized_joint_name_counts[sanitized_name] = sanitized_joint_name_counts.get(sanitized_name, 0) + 1

    def is_descendant_or_same(occ, ancestor):
        if occ is None or ancestor is None:
            return False
        ancestor_key = utils.occurrence_key(ancestor)
        current = occ
        while current is not None:
            if utils.occurrence_key(current) == ancestor_key:
                return True
            current = parent_map.get(utils.occurrence_key(current))
        return False

    def ancestor_occurrences(occ):
        ancestors = []
        current = parent_map.get(utils.occurrence_key(occ))
        while current is not None:
            ancestors.append(current)
            current = parent_map.get(utils.occurrence_key(current))
        return ancestors

    def component_name(occ):
        try:
            return occ.component.name
        except:
            return ''

    def occurrence_translation(occ):
        try:
            return occ.transform.translation.asArray()
        except:
            return None

    def vector_add(v1, v2):
        if v1 is None or v2 is None:
            return None
        return [v1[i] + v2[i] for i in range(3)]

    def vector_sub(v1, v2):
        if v1 is None or v2 is None:
            return None
        return [v1[i] - v2[i] for i in range(3)]

    def vector_norm(v):
        if v is None:
            return None
        return sum([value * value for value in v]) ** 0.5

    def vector_diff_norm(v1, v2):
        delta = vector_sub(v1, v2)
        return vector_norm(delta)

    # Experimental thumb-only correction:
    # Fusion reports the thumb internal joint deltas in a local thumb frame that
    # is not aligned with the root/world frame. The matrix below maps the raw
    # thumb-chain delta vectors, in centimeters, into world-aligned deltas. It is
    # intentionally limited to joints anchored at thumb_aa_joint so the four
    # regular fingers keep the stable strategy that already works.
    THUMB_FRAME_EXPERIMENT_ENABLED = True
    THUMB_RAW_DELTA_TO_WORLD_MATRIX = [
        [-0.383685, 0.072351, -0.920626],
        [0.143261, -0.980193, -0.136738],
        [-0.912284, -0.184354, 0.365720],
    ]

    def rotate_by_row_matrix(v, matrix):
        if v is None or matrix is None:
            return None
        return [
            v[0] * matrix[0][i] + v[1] * matrix[1][i] + v[2] * matrix[2][i]
            for i in range(3)
        ]

    def is_thumb_internal_context_joint(joint_dict, context_anchor_joint):
        if not THUMB_FRAME_EXPERIMENT_ENABLED:
            return False
        if context_anchor_joint != 'thumb_aa_joint':
            return False
        parent = joint_dict.get('parent', '')
        child = joint_dict.get('child', '')
        return (
            'mmhand_thumb' in parent and
            'mmhand_finger_5' in parent and
            'mmhand_thumb' in child and
            'mmhand_finger_5' in child
        )

    def is_reasonable_parent_relative_origin(v):
        norm = vector_norm(v)
        if norm is None:
            return False
        return norm > 0.05 and norm < 5.0

    def group_key_text(group_key):
        if group_key is None:
            return None
        return '{}->{}'.format(group_key[0], group_key[1])

    def joint_motion_type(joint):
        try:
            return joint_type_list[joint.jointMotion.jointType]
        except:
            return 'unknown'

    def is_four_finger_aa_joint(joint, context_occ, parent_occ, child_occ):
        return (
            joint_motion_type(joint) != 'fixed' and
            context_occ is None and
            component_name(parent_occ) == 'finger_base' and
            component_name(child_occ) == 'abduction_adduction_link'
        )

    def is_thumb_base_entry_joint(parent_occ, child_occ, joint_dict):
        return (
            joint_dict.get('type') != 'fixed' and
            joint_dict.get('parent') != 'base_link' and
            component_name(parent_occ) == 'thumb_base' and
            component_name(child_occ) == 'abduction_adduction_link'
        )

    def get_link_frame_world_cm(link_name, fallback_occ=None, fallback_world=None):
        value, _source = get_link_frame_world_cm_with_source(link_name, fallback_occ, fallback_world)
        return value

    def get_link_frame_world_cm_with_source(link_name, fallback_occ=None, fallback_world=None):
        if link_name in link_frame_world_cm:
            return list(link_frame_world_cm[link_name]), 'cached_link_frame_world_from_previous_joint'
        translation = occurrence_translation(fallback_occ)
        if translation is not None:
            return translation, 'fallback_occurrence_transform_translation'
        if fallback_world is not None:
            return list(fallback_world), 'fallback_supplied_world_position'
        return None, 'unavailable'

    def resolve_parent_link_occurrence(occ):
        return utils.resolve_link_occurrence(occ)

    def resolve_child_link_occurrence(occ):
        return utils.resolve_link_occurrence(
            occ,
            preferred_component_names=['thumb_base', 'abduction_adduction_link'],
        )

    def link_resolution_reason(original_occ, resolved_occ):
        if original_occ is None or resolved_occ is None:
            return 'unresolved'
        if utils.occurrence_key(original_occ) == utils.occurrence_key(resolved_occ):
            return 'direct_link_occurrence'
        if component_name(resolved_occ) == 'thumb_base':
            return 'preferred_thumb_base_link'
        if component_name(resolved_occ) == 'abduction_adduction_link':
            return 'preferred_finger_entry_link'
        return 'single_link_under_assembly'

    def build_four_finger_aa_templates():
        groups = {}
        for record in all_joint_records:
            joint = record['joint']
            context_occ = record.get('context_occurrence')
            parent_occ = resolve_parent_link_occurrence(joint.occurrenceTwo)
            child_occ = resolve_child_link_occurrence(joint.occurrenceOne)
            if parent_occ is None or child_occ is None:
                continue
            if not is_four_finger_aa_joint(joint, context_occ, parent_occ, child_occ):
                continue

            raw_origin_two = safe_joint_origin(joint, 'two')
            parent_translation = occurrence_translation(joint.occurrenceTwo)
            parent_relative_origin = vector_sub(raw_origin_two, parent_translation)
            if parent_relative_origin is None:
                continue

            group_key = (component_name(parent_occ), component_name(child_occ))
            candidate = {
                'joint_name': joint.name,
                'occurrence_one': safe_occ_name(joint.occurrenceOne),
                'occurrence_two': safe_occ_name(joint.occurrenceTwo),
                'parent_relative_origin': parent_relative_origin,
                'parent_relative_norm': vector_norm(parent_relative_origin),
                'reasonable': is_reasonable_parent_relative_origin(parent_relative_origin),
                'parent_translation': parent_translation,
                'raw_origin_two': raw_origin_two,
            }
            groups.setdefault(group_key, []).append(candidate)

        templates = {}
        for group_key in groups:
            candidates = sorted(
                groups[group_key],
                key=lambda item: (
                    0 if item.get('reasonable') else 1,
                    item.get('parent_relative_norm') if item.get('parent_relative_norm') is not None else 1e99,
                )
            )
            if not candidates:
                continue
            templates[group_key] = {
                'source': candidates[0],
                'candidates': candidates,
                'group_size': len(candidates),
            }
        return templates

    link_frame_world_cm = {'base_link': [0.0, 0.0, 0.0]}
    four_finger_aa_templates = build_four_finger_aa_templates()

    for record in all_joint_records:
        joint = record['joint']
        context_occ = record.get('context_occurrence')
        joint_dict = {}
        joint_type = joint_type_list[joint.jointMotion.jointType]
        joint_dict['type'] = joint_type
        
        # swhich by the type of the joint
        joint_dict['axis'] = [0, 0, 0]
        joint_dict['upper_limit'] = 0.0
        joint_dict['lower_limit'] = 0.0
        
        raw_axis = [0, 0, 0]

        # support  "Revolute", "Rigid" and "Slider"
        if joint_type == 'revolute':
            raw_axis = [round(i, 6) for i in \
                joint.jointMotion.rotationAxisVector.asArray()] ## In Fusion, exported axis is normalized.
            joint_dict['axis'] = raw_axis
            max_enabled = joint.jointMotion.rotationLimits.isMaximumValueEnabled
            min_enabled = joint.jointMotion.rotationLimits.isMinimumValueEnabled            
            if max_enabled and min_enabled:  
                joint_dict['upper_limit'] = round(joint.jointMotion.rotationLimits.maximumValue, 6)
                joint_dict['lower_limit'] = round(joint.jointMotion.rotationLimits.minimumValue, 6)
            elif max_enabled and not min_enabled:
                msg = joint.name + 'is not set its lower limit. Please set it and try again.'
                break
            elif not max_enabled and min_enabled:
                msg = joint.name + 'is not set its upper limit. Please set it and try again.'
                break
            else:  # if there is no angle limit
                joint_dict['type'] = 'continuous'
                
        elif joint_type == 'prismatic':
            raw_axis = [round(i, 6) for i in \
                joint.jointMotion.slideDirectionVector.asArray()]  # Also normalized
            joint_dict['axis'] = raw_axis
            max_enabled = joint.jointMotion.slideLimits.isMaximumValueEnabled
            min_enabled = joint.jointMotion.slideLimits.isMinimumValueEnabled            
            if max_enabled and min_enabled:  
                joint_dict['upper_limit'] = round(joint.jointMotion.slideLimits.maximumValue/100, 6)
                joint_dict['lower_limit'] = round(joint.jointMotion.slideLimits.minimumValue/100, 6)
            elif max_enabled and not min_enabled:
                msg = joint.name + 'is not set its lower limit. Please set it and try again.'
                break
            elif not max_enabled and min_enabled:
                msg = joint.name + 'is not set its upper limit. Please set it and try again.'
                break
        elif joint_type == 'fixed':
            pass
        
        parent_occ = resolve_parent_link_occurrence(joint.occurrenceTwo)
        child_occ = resolve_child_link_occurrence(joint.occurrenceOne)
        if parent_occ is None or child_occ is None:
            msg = joint.name + ' connects to an assembly that contains multiple link components. Please create the joint on a component with geometry and try again.'
            break
        if utils.occurrence_link_name(parent_occ) == utils.occurrence_link_name(child_occ):
            msg = joint.name + ' connects a link to itself. Please check Component1/Component2 for this joint.'
            break

        if parent_occ.component.name == 'base_link':
            joint_dict['parent'] = 'base_link'
        else:
            joint_dict['parent'] = utils.occurrence_link_name(parent_occ)
        joint_dict['child'] = utils.occurrence_link_name(child_occ)
        
        
        #There seem to be a problem with geometryOrOriginTwo. To calcualte the correct orogin of the generated stl files following approach was used.
        #https://forums.autodesk.com/t5/fusion-360-api-and-scripts/difference-of-geometryororiginone-and-geometryororiginonetwo/m-p/9837767
        #Thanks to Masaki Yamamoto!
        
        # Coordinate transformation by matrix
        # M: 4x4 transformation matrix
        # a: 3D vector
        def trans(M, a):
            ex = [M[0],M[4],M[8]]
            ey = [M[1],M[5],M[9]]
            ez = [M[2],M[6],M[10]]
            oo = [M[3],M[7],M[11]]
            b = [0, 0, 0]
            for i in range(3):
                b[i] = a[0]*ex[i]+a[1]*ey[i]+a[2]*ez[i]+oo[i]
            return(b)

        def rotate(M, a):
            ex = [M[0],M[4],M[8]]
            ey = [M[1],M[5],M[9]]
            ez = [M[2],M[6],M[10]]
            b = [0, 0, 0]
            for i in range(3):
                b[i] = a[0]*ex[i]+a[1]*ey[i]+a[2]*ez[i]
            return(b)


        # Returns True if two arrays are element-wise equal within a tolerance
        def allclose(v1, v2, tol=1e-6):
            return( max([abs(a-b) for a,b in zip(v1, v2)]) < tol )

        legacy_origin = None
        origin_one_world = None
        origin_two_world = None
        context_origin_world = None
        anchored_origin_world = None
        parent_relative_origin = None
        parent_translation = None
        parent_link_frame_world = None
        child_link_frame_world = None
        final_urdf_origin = None
        anchored_origin_world_rotated_context = None
        anchored_origin_world_rotated_parent = None
        origin_candidates = {}
        template_relative_origin = None
        template_world_origin = None
        template_source_joint = None
        template_group_key = None
        template_group_size = 0
        template_candidates = None
        selection_reason = ''
        origin_warning = ''
        origin_strategy = 'unknown'
        xyz_from_one_to_joint = None
        xyz_from_two_to_joint = None
        xyz_of_joint = None
        parent_link_frame_source = None
        child_link_frame_source = None
        legacy_case_raw_origins_equal = None
        legacy_case_raw_two_equals_occurrence_one_translation = None
        context_anchor_joint = None
        context_anchor_raw_origin = None
        context_anchor_world_origin = None
        context_delta = None
        thumb_frame_experiment_delta = None
        thumb_frame_experiment_world = None
        template_delta_norm = None
        origin_trace_error = ''

        try:
            xyz_from_one_to_joint = safe_joint_origin(joint, 'one') # Relative Joint pos
            xyz_from_two_to_joint = safe_joint_origin(joint, 'two') # Relative Joint pos
            if xyz_from_one_to_joint is None or xyz_from_two_to_joint is None:
                raise Exception('Missing joint origin')
            xyz_of_one            = joint.occurrenceOne.transform.translation.asArray() # Link origin
            M_one = joint.occurrenceOne.transform.asArray() # Matrix as a 16 element array.
            M_two = joint.occurrenceTwo.transform.asArray() # Matrix as a 16 element array.
            parent_translation = joint.occurrenceTwo.transform.translation.asArray()
            M_context = None
            if context_occ is not None:
                M_context = context_occ.transform.asArray()

        # Compose joint position
            case1 = allclose(xyz_from_two_to_joint, xyz_from_one_to_joint)
            case2 = allclose(xyz_from_two_to_joint, xyz_of_one)
            legacy_case_raw_origins_equal = case1
            legacy_case_raw_two_equals_occurrence_one_translation = case2
            if case1 or case2:
                legacy_origin = xyz_from_two_to_joint
            else:
                legacy_origin = trans(M_two, xyz_from_two_to_joint)

            origin_one_world = trans(M_one, xyz_from_one_to_joint)
            origin_two_world = trans(M_two, xyz_from_two_to_joint)
            if M_context is not None:
                context_origin_world = trans(M_context, xyz_from_two_to_joint)

            context_anchor = None
            if context_occ is not None:
                context_anchor = context_anchors.get(utils.occurrence_key(context_occ))

            parent_link_frame_world, parent_link_frame_source = get_link_frame_world_cm_with_source(
                joint_dict['parent'],
                fallback_occ=parent_occ,
                fallback_world=parent_translation,
            )
            if joint_dict['type'] != 'fixed':
                parent_relative_origin = vector_sub(xyz_from_two_to_joint, parent_translation)

            parent_relative_world = vector_add(parent_link_frame_world, parent_relative_origin)

            if joint_dict['type'] != 'fixed' and context_anchor is not None:
                context_anchor_joint = context_anchor.get('joint_name')
                context_anchor_raw_origin = context_anchor.get('raw_origin')
                context_anchor_world_origin = context_anchor.get('world_origin')
                context_delta = vector_sub(xyz_from_two_to_joint, context_anchor_raw_origin)
                anchored_origin_world = vector_add(context_anchor_world_origin, context_delta)
                if context_delta is not None and M_context is not None:
                    anchored_origin_world_rotated_context = vector_add(
                        context_anchor_world_origin,
                        rotate(M_context, context_delta)
                    )
                if context_delta is not None and M_two is not None:
                    anchored_origin_world_rotated_parent = vector_add(
                        context_anchor_world_origin,
                        rotate(M_two, context_delta)
                    )
                if is_thumb_internal_context_joint(joint_dict, context_anchor_joint):
                    thumb_frame_experiment_delta = rotate_by_row_matrix(
                        context_delta,
                        THUMB_RAW_DELTA_TO_WORLD_MATRIX,
                    )
                    thumb_frame_experiment_world = vector_add(
                        context_anchor_world_origin,
                        thumb_frame_experiment_delta,
                    )

            is_four_finger_aa = is_four_finger_aa_joint(joint, context_occ, parent_occ, child_occ)
            if is_four_finger_aa:
                template_group_key = (component_name(parent_occ), component_name(child_occ))
                template_info = four_finger_aa_templates.get(template_group_key)
                if template_info is not None:
                    template_group_size = template_info.get('group_size', 0)
                    template_candidates = template_info.get('candidates')
                    template_source = template_info.get('source', {})
                    template_relative_origin = template_source.get('parent_relative_origin')
                    template_world_origin = vector_add(parent_link_frame_world, template_relative_origin)
                    template_source_joint = template_source.get('joint_name')

            origin_candidates = {
                'legacy_origin': legacy_origin,
                'raw_origin_two_as_world': xyz_from_two_to_joint,
                'occurrence_one_transformed': origin_one_world,
                'occurrence_two_transformed': origin_two_world,
                'context_transformed': context_origin_world,
                'raw_origin_two_parent_translation_relative': parent_relative_origin,
                'parent_relative_world': parent_relative_world,
                'anchored_delta_unrotated': anchored_origin_world,
                'anchored_context_delta_rotated': anchored_origin_world_rotated_context,
                'anchored_parent_delta_rotated': anchored_origin_world_rotated_parent,
                'anchored_thumb_frame_experiment': thumb_frame_experiment_world,
                'thumb_frame_experiment_delta': thumb_frame_experiment_delta,
                'template_parent_relative': template_relative_origin,
                'template_parent_relative_world': template_world_origin,
            }

            if (
                joint_dict['type'] != 'fixed' and
                is_four_finger_aa and
                template_group_size > 1 and
                template_world_origin is not None
            ):
                xyz_of_joint = template_world_origin
                origin_strategy = 'template_parent_relative_external_aa'
                if template_source_joint == joint.name:
                    selection_reason = 'this repeated finger AA joint has the smallest parent-relative offset and is used as the template'
                else:
                    selection_reason = 'reuse repeated finger AA parent-relative template from {}'.format(template_source_joint)
                template_delta_norm = vector_diff_norm(parent_relative_origin, template_relative_origin)
                if template_delta_norm is not None and template_delta_norm > 0.1:
                    origin_warning = 'own parent-relative origin differs from template by {:.6f} cm'.format(template_delta_norm)
            elif joint_dict['type'] != 'fixed' and is_thumb_base_entry_joint(parent_occ, child_occ, joint_dict) and xyz_from_two_to_joint is not None:
                xyz_of_joint = xyz_from_two_to_joint
                origin_strategy = 'thumb_base_raw_origin_two_world_entry'
                selection_reason = 'thumb_base entry joint uses Fusion raw origin two directly because Fusion reports this AA origin in world coordinates'
            elif joint_dict['type'] != 'fixed' and context_occ is None and joint_dict['parent'] != 'base_link':
                xyz_of_joint = xyz_from_two_to_joint
                origin_strategy = 'raw_origin_two_parent_translation_relative'
                selection_reason = 'external non-base joint uses Fusion raw origin two as the child link frame world position'
            elif joint_dict['type'] != 'fixed' and thumb_frame_experiment_world is not None:
                xyz_of_joint = thumb_frame_experiment_world
                origin_strategy = 'thumb_frame_experimental_rotated_delta'
                selection_reason = 'thumb internal joint uses experimental raw-delta-to-world rotation anchored at thumb_aa_joint'
            elif joint_dict['type'] != 'fixed' and context_anchor is not None:
                xyz_of_joint = anchored_origin_world
                origin_strategy = 'anchored_context_delta_unrotated'
                selection_reason = 'context joint uses the unrotated raw delta from the previously selected context anchor'
            elif joint_dict['type'] != 'fixed' and context_origin_world is not None:
                xyz_of_joint = context_origin_world
                origin_strategy = 'context_occurrence_transformed'
                selection_reason = 'context joint has no anchor yet, so raw origin two is transformed by the context occurrence'
            elif joint_dict['type'] != 'fixed':
                xyz_of_joint = origin_two_world
                origin_strategy = 'occurrence_two_transformed'
                selection_reason = 'non-fixed joint uses occurrenceTwo transformed origin'
            else:
                xyz_of_joint = legacy_origin
                origin_strategy = 'legacy_fixed_joint'
                selection_reason = 'fixed joint keeps the legacy Fusion origin rule'


            joint_dict['xyz'] = [round(i / 100.0, 6) for i in xyz_of_joint]  # converted to meter
            child_link_frame_world = [value * 100.0 for value in joint_dict['xyz']]
            child_link_frame_source = 'selected_joint_world_origin_{}_converted_to_meters'.format(origin_strategy)
            if parent_link_frame_world is not None:
                final_urdf_origin = [
                    round((child_link_frame_world[i] - parent_link_frame_world[i]) / 100.0, 6)
                    for i in range(3)
                ]

        except Exception as e:
            origin_trace_error = str(e)
            try:
                data = safe_joint_origin(joint, 'two')
                if data is None:
                    raise Exception('Missing joint origin')
                legacy_origin = data
                origin_strategy = 'legacy_fallback'
                selection_reason = 'fallback to raw Fusion joint origin because the main origin strategy failed'
                joint_dict['xyz'] = [round(i / 100.0, 6) for i in data]  # converted to meter
                xyz_of_joint = data
                parent_link_frame_world, parent_link_frame_source = get_link_frame_world_cm_with_source(joint_dict['parent'], fallback_occ=parent_occ)
                child_link_frame_world = [value * 100.0 for value in joint_dict['xyz']]
                child_link_frame_source = 'legacy_fallback_raw_origin_two_converted_to_meters'
                if parent_link_frame_world is not None:
                    final_urdf_origin = [
                        round((child_link_frame_world[i] - parent_link_frame_world[i]) / 100.0, 6)
                        for i in range(3)
                    ]
            except:
                msg = joint.name + " doesn't have joint origin. Please set it and run again."
                break

        joint_name = utils.sanitize_name(joint.name)
        if sanitized_joint_name_counts.get(joint_name, 0) > 1:
            joint_name = '{}_{}'.format(joint_dict['child'], joint_name)
        joint_name = utils.make_unique_name(joint_name, used_joint_names)

        joint_dict['debug'] = {
            'source': 'fusion_joint',
            'joint_name': joint.name,
            'exported_joint_name': joint_name,
            'occurrence_one': safe_occ_name(joint.occurrenceOne),
            'occurrence_two': safe_occ_name(joint.occurrenceTwo),
            'occurrence_one_resolution': link_resolution_reason(joint.occurrenceOne, child_occ),
            'occurrence_two_resolution': link_resolution_reason(joint.occurrenceTwo, parent_occ),
            'resolved_parent_link': joint_dict['parent'],
            'resolved_child_link': joint_dict['child'],
            'joint_type': joint_dict['type'],
            'raw_axis': raw_axis,
            'raw_origin_one': xyz_from_one_to_joint,
            'raw_origin_two': xyz_from_two_to_joint,
            'legacy_origin': legacy_origin,
            'origin_one_transformed': origin_one_world,
            'origin_two_transformed': origin_two_world,
            'context_origin_transformed': context_origin_world,
            'anchored_origin_transformed': anchored_origin_world,
            'parent_translation': parent_translation,
            'parent_link_frame_world': parent_link_frame_world,
            'parent_link_frame_source': parent_link_frame_source,
            'child_link_frame_world': child_link_frame_world,
            'child_link_frame_source': child_link_frame_source,
            'final_urdf_origin': final_urdf_origin,
            'parent_relative_origin': parent_relative_origin,
            'selected_joint_world_origin': xyz_of_joint,
            'legacy_case_raw_origins_equal': legacy_case_raw_origins_equal,
            'legacy_case_raw_two_equals_occurrence_one_translation': legacy_case_raw_two_equals_occurrence_one_translation,
            'context_anchor_joint': context_anchor_joint,
            'context_anchor_raw_origin': context_anchor_raw_origin,
            'context_anchor_world_origin': context_anchor_world_origin,
            'context_delta': context_delta,
            'thumb_frame_experiment_enabled': THUMB_FRAME_EXPERIMENT_ENABLED,
            'thumb_frame_experiment_rotation': THUMB_RAW_DELTA_TO_WORLD_MATRIX,
            'thumb_frame_experiment_delta': thumb_frame_experiment_delta,
            'template_delta_norm': template_delta_norm,
            'origin_strategy': origin_strategy,
            'selection_reason': selection_reason,
            'origin_warning': origin_warning,
            'origin_trace_error': origin_trace_error,
            'origin_candidates': origin_candidates,
            'template_group_key': group_key_text(template_group_key),
            'template_group_size': template_group_size,
            'template_source_joint': template_source_joint,
            'template_candidates': template_candidates,
            'template_parent_relative_origin': template_relative_origin,
            'template_world_origin': template_world_origin,
            'context_occurrence': safe_occ_name(context_occ),
            'context_occurrence_transform': safe_transform(context_occ),
            'occurrence_one_transform': safe_transform(joint.occurrenceOne),
            'occurrence_two_transform': safe_transform(joint.occurrenceTwo),
            'exported_xyz': joint_dict['xyz'],
            'exported_axis': joint_dict['axis'],
        }

        explicit_child_links.add(joint_dict['child'])
        joints_dict[joint_name] = joint_dict
        link_frame_world_cm[joint_dict['child']] = [value * 100.0 for value in joint_dict['xyz']]

        try:
            for ancestor in ancestor_occurrences(child_occ):
                if is_descendant_or_same(parent_occ, ancestor):
                    continue
                ancestor_key = utils.occurrence_key(ancestor)
                if ancestor_key in context_anchors:
                    continue
                context_anchors[ancestor_key] = {
                    'raw_origin': xyz_from_one_to_joint,
                    'world_origin': [value * 100.0 for value in joint_dict['xyz']],
                    'joint_name': joint_name,
                }
        except:
            pass

    if msg == success_msg:
        for occ in utils.get_link_occurrences(root):
            child = utils.occurrence_link_name(occ)
            if child == 'base_link' or child in explicit_child_links:
                continue

            parent_occ = utils.get_parent_link_occurrence(occ, parent_map)
            if parent_occ is None:
                continue

            if parent_occ.component.name == 'base_link':
                parent = 'base_link'
            else:
                parent = utils.occurrence_link_name(parent_occ)
            if parent == child:
                continue

            try:
                xyz = [round(i / 100.0, 6) for i in occ.transform.translation.asArray()]
            except:
                xyz = [0.0, 0.0, 0.0]
            child_link_frame_world = [value * 100.0 for value in xyz]
            parent_link_frame_world, parent_link_frame_source = get_link_frame_world_cm_with_source(parent, fallback_occ=parent_occ)
            final_urdf_origin = None
            if parent_link_frame_world is not None:
                final_urdf_origin = [
                    round((child_link_frame_world[i] - parent_link_frame_world[i]) / 100.0, 6)
                    for i in range(3)
                ]

            joint_dict = {
                'type': 'fixed',
                'axis': [0, 0, 0],
                'upper_limit': 0.0,
                'lower_limit': 0.0,
                'parent': parent,
                'child': child,
                'xyz': xyz,
            }
            joint_name = utils.make_unique_name(child + '_fixed_joint', used_joint_names)
            joint_dict['debug'] = {
                'source': 'implicit_fixed_joint',
                'joint_name': child + '_fixed_joint',
                'exported_joint_name': joint_name,
                'occurrence_one': safe_occ_name(occ),
                'occurrence_two': safe_occ_name(parent_occ),
                'resolved_parent_link': parent,
                'resolved_child_link': child,
                'joint_type': 'fixed',
                'raw_axis': [0, 0, 0],
                'raw_origin_one': None,
                'raw_origin_two': None,
                'legacy_origin': xyz,
                'origin_one_transformed': None,
                'origin_two_transformed': None,
                'context_origin_transformed': None,
                'anchored_origin_transformed': None,
                'parent_translation': None,
                'parent_link_frame_world': parent_link_frame_world,
                'parent_link_frame_source': parent_link_frame_source,
                'child_link_frame_world': child_link_frame_world,
                'child_link_frame_source': 'implicit_fixed_child_occurrence_translation',
                'final_urdf_origin': final_urdf_origin,
                'parent_relative_origin': None,
                'selected_joint_world_origin': child_link_frame_world,
                'legacy_case_raw_origins_equal': None,
                'legacy_case_raw_two_equals_occurrence_one_translation': None,
                'context_anchor_joint': None,
                'context_anchor_raw_origin': None,
                'context_anchor_world_origin': None,
                'context_delta': None,
                'template_delta_norm': None,
                'origin_strategy': 'implicit_fixed_occurrence_translation',
                'selection_reason': 'implicit assembly hierarchy joint uses the child occurrence translation',
                'origin_warning': '',
                'origin_trace_error': '',
                'origin_candidates': {
                    'occurrence_translation': child_link_frame_world,
                },
                'template_group_key': None,
                'template_group_size': 0,
                'template_source_joint': None,
                'template_candidates': None,
                'template_parent_relative_origin': None,
                'template_world_origin': None,
                'context_occurrence': None,
                'context_occurrence_transform': None,
                'occurrence_one_transform': safe_transform(occ),
                'occurrence_two_transform': safe_transform(parent_occ),
                'exported_xyz': xyz,
                'exported_axis': [0, 0, 0],
            }
            explicit_child_links.add(child)
            joints_dict[joint_name] = joint_dict
            link_frame_world_cm[child] = child_link_frame_world
    return joints_dict, msg
