# -*- coding: utf-8 -*-
"""
URDF link generation and Fusion occurrence link data.
"""

import adsk
from xml.etree.ElementTree import Element, SubElement
from ..utils import utils


def _format_vector(values):
    return ' '.join([str(value) for value in values])


class Link:
    def __init__(
        self,
        name,
        mesh_filename=None,
        visual_xyz=None,
        visual_rpy=None,
        collision_xyz=None,
        collision_rpy=None,
        collision_primitives=None,
        mass=None,
        inertial_xyz=None,
        inertial_rpy=None,
        inertia_tensor=None,
    ):
        self.name = name
        self.mesh_filename = mesh_filename
        self.visual_xyz = visual_xyz or [0.0, 0.0, 0.0]
        self.visual_rpy = visual_rpy or [0.0, 0.0, 0.0]
        self.collision_xyz = collision_xyz or list(self.visual_xyz)
        self.collision_rpy = collision_rpy or list(self.visual_rpy)
        self.collision_primitives = collision_primitives or []
        self.mass = mass
        self.inertial_xyz = inertial_xyz
        self.inertial_rpy = inertial_rpy or [0.0, 0.0, 0.0]
        self.inertia_tensor = inertia_tensor
        self.link_xml = None

    def make_link_xml(self):
        link = Element('link')
        link.attrib = {'name': self.name}

        if self.mass is not None and self.inertia_tensor is not None:
            inertial = SubElement(link, 'inertial')
            origin_i = SubElement(inertial, 'origin')
            origin_i.attrib = {
                'xyz': _format_vector(self.inertial_xyz or [0.0, 0.0, 0.0]),
                'rpy': _format_vector(self.inertial_rpy),
            }
            mass = SubElement(inertial, 'mass')
            mass.attrib = {'value': str(self.mass)}
            inertia = SubElement(inertial, 'inertia')
            inertia.attrib = {
                'ixx': str(self.inertia_tensor[0]),
                'iyy': str(self.inertia_tensor[1]),
                'izz': str(self.inertia_tensor[2]),
                'ixy': str(self.inertia_tensor[3]),
                'iyz': str(self.inertia_tensor[4]),
                'ixz': str(self.inertia_tensor[5]),
            }

        if self.mesh_filename is not None:
            visual = SubElement(link, 'visual')
            origin_v = SubElement(visual, 'origin')
            origin_v.attrib = {
                'xyz': _format_vector(self.visual_xyz),
                'rpy': _format_vector(self.visual_rpy),
            }
            geometry_v = SubElement(visual, 'geometry')
            mesh_v = SubElement(geometry_v, 'mesh')
            mesh_v.attrib = {
                'filename': self.mesh_filename,
                'scale': '0.001 0.001 0.001',
            }
            material = SubElement(visual, 'material')
            material.attrib = {'name': 'silver'}

            collision_primitives = self.collision_primitives or [{
                'type': 'mesh',
                'xyz': self.collision_xyz,
                'rpy': self.collision_rpy,
                'filename': self.mesh_filename,
                'scale': '0.001 0.001 0.001',
            }]
            for index, primitive in enumerate(collision_primitives):
                collision = SubElement(link, 'collision')
                collision.attrib = {'name': 'collision_{}'.format(index)}
                origin_c = SubElement(collision, 'origin')
                origin_c.attrib = {
                    'xyz': _format_vector(primitive.get('xyz', [0.0, 0.0, 0.0])),
                    'rpy': _format_vector(primitive.get('rpy', [0.0, 0.0, 0.0])),
                }
                geometry_c = SubElement(collision, 'geometry')
                _make_collision_geometry(geometry_c, primitive)

        self.link_xml = "\n".join(utils.prettify(link).split("\n")[1:])


def _make_collision_geometry(parent, primitive):
    primitive_type = primitive.get('type')
    size = primitive.get('size', [])
    if primitive_type == 'cylinder':
        cylinder = SubElement(parent, 'cylinder')
        cylinder.attrib = {
            'radius': str(size[0]),
            'length': str(size[1]),
        }
    elif primitive_type == 'sphere':
        sphere = SubElement(parent, 'sphere')
        sphere.attrib = {'radius': str(size[0])}
    elif primitive_type == 'mesh':
        mesh = SubElement(parent, 'mesh')
        mesh.attrib = {
            'filename': primitive.get('filename'),
            'scale': primitive.get('scale', '0.001 0.001 0.001'),
        }
    else:
        raise ValueError('Unknown collision primitive type: {}'.format(primitive_type))


def make_links_dict(root, msg):
    """
    Build all URDF link records from Fusion occurrences.
    """
    success_msg = msg
    occurrences = utils.get_export_link_occurrences(root)
    parent_map = utils.get_occurrence_parent_map(root)
    link_keys = set([utils.occurrence_key(occ) for occ in occurrences])

    base_occ = None
    for occ in occurrences:
        try:
            if occ.component.name == 'base_link':
                base_occ = occ
                break
        except:
            pass
    if base_occ is None:
        return {}, 'There is no base_link. Please set base_link and run again.'

    world_to_base = utils.matrix_inverse_rigid(utils.matrix_to_list(base_occ.transform))
    links_dict = {}

    for occ in occurrences:
        link_name = utils.occurrence_link_name(occ)
        world_transform = utils.matrix_to_list(occ.transform)
        occurrence_transform = utils.matrix_multiply(world_to_base, world_transform)
        link_frame_transform = utils.world_aligned_frame(occurrence_transform)
        parent_occ = utils.get_parent_link_occurrence(occ, parent_map, link_keys)
        parent_link = None
        if parent_occ is not None:
            parent_link = utils.occurrence_link_name(parent_occ)

        links_dict[link_name] = {
            'name': link_name,
            'occurrence': occ,
            'occurrence_key': utils.occurrence_key(occ),
            'full_path': _safe_occ_name(occ),
            'component_name': _safe_component_name(occ),
            'occurrence_name': getattr(occ, 'name', None),
            'parent_link': parent_link,
            'has_mesh': utils.occurrence_has_bodies(occ),
            'body_count': utils.occurrence_body_count(occ),
            'occurrence_transform_cm': occurrence_transform,
            'world_to_base_transform_cm': world_to_base,
            'link_frame_transform_cm': link_frame_transform,
            'link_frame_source': 'occurrence_translation_world_aligned',
        }

    return links_dict, success_msg


def populate_link_geometry(links_dict, msg):
    """
    Add inertial and visual/collision origin data after joint frames are known.
    """
    for link_name in links_dict:
        link = links_dict[link_name]
        if not link.get('has_mesh'):
            continue

        inertial = _get_direct_inertial(link.get('occurrence'))
        if inertial is None:
            return links_dict, '{} does not have direct physical geometry.'.format(link_name)

        mass, center_of_mass_world_cm, inertia = inertial
        center_of_mass_base_cm = utils.transform_point(
            link.get('world_to_base_transform_cm'),
            center_of_mass_world_cm,
        )
        link_frame_translation_cm = utils.matrix_translation(link.get('link_frame_transform_cm'))
        visual_origin_cm = [-value for value in link_frame_translation_cm]
        center_of_mass_link_cm = [
            center_of_mass_base_cm[i] - link_frame_translation_cm[i]
            for i in range(3)
        ]
        origin_rpy = [0.0, 0.0, 0.0]

        link['mesh_filename'] = '../meshes/{}.stl'.format(link_name)
        link['visual_origin_xyz'] = utils.cm_to_m_vector(visual_origin_cm)
        link['visual_origin_rpy'] = origin_rpy
        link['collision_origin_xyz'] = list(link['visual_origin_xyz'])
        link['collision_origin_rpy'] = list(origin_rpy)
        link['mass'] = mass
        link['inertial_origin_xyz'] = utils.cm_to_m_vector(center_of_mass_link_cm)
        link['inertial_origin_rpy'] = origin_rpy
        link['inertia'] = inertia

    return links_dict, msg


def _get_direct_inertial(occ):
    bodies = utils.get_direct_bodies(occ)
    mass = 0.0
    center_of_mass_cm = [0.0, 0.0, 0.0]
    moment_inertia_cm = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]

    for body in bodies:
        prop = body.getPhysicalProperties(adsk.fusion.CalculationAccuracy.VeryHighCalculationAccuracy)
        body_mass = prop.mass
        body_center = prop.centerOfMass.asArray()
        mass += body_mass
        center_of_mass_cm = [
            total + body_mass * value
            for total, value in zip(center_of_mass_cm, body_center)
        ]

        (_, xx, yy, zz, xy, yz, xz) = prop.getXYZMomentsOfInertia()
        moment_inertia_cm = [
            total + value
            for total, value in zip(moment_inertia_cm, [xx, yy, zz, xy, yz, xz])
        ]

    if mass == 0:
        return None

    center_of_mass_cm = [value / mass for value in center_of_mass_cm]
    center_of_mass_m = [value / 100.0 for value in center_of_mass_cm]
    moment_inertia_m = [value / 10000.0 for value in moment_inertia_cm]
    inertia = utils.origin2center_of_mass(moment_inertia_m, center_of_mass_m, mass)
    return mass, center_of_mass_cm, inertia


def _safe_occ_name(occ):
    try:
        return occ.fullPathName
    except:
        try:
            return occ.name
        except:
            return 'None'


def _safe_component_name(occ):
    try:
        return occ.component.name
    except:
        return 'None'
