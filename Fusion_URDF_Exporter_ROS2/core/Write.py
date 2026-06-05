# -*- coding: utf-8 -*-
"""
Created on Sun May 12 20:46:26 2019

@author: syuntoku
"""

import adsk, os
from xml.etree.ElementTree import Element, SubElement
from . import Link, Joint, launch_templates
from ..utils import utils

def write_link_urdf(joints_dict, repo, links_xyz_dict, file_name, inertial_dict, mesh_path_prefix=None):
    """
    Write links information into urdf "repo/file_name"


    Parameters
    ----------
    joints_dict: dict
        information of the each joint
    repo: str
        the name of the repository to save the xml file
    links_xyz_dict: vacant dict
        xyz information of the each link
    file_name: str
        urdf full path
    inertial_dict:
        information of the each inertial
    mesh_path_prefix:
        optional mesh path prefix used by plain URDF output

    Note
    ----------
    In this function, links_xyz_dict is set for write_joint_tran_urdf.
    The origin of the coordinate of center_of_mass is the coordinate of the link
    """
    with open(file_name, mode='a') as f:
        # for base_link
        center_of_mass = inertial_dict['base_link']['center_of_mass']
        mesh_filename = None
        if mesh_path_prefix is not None:
            mesh_filename = mesh_path_prefix + 'base_link.stl'
        link = Link.Link(name='base_link', xyz=[0,0,0],
            center_of_mass=center_of_mass, repo=repo,
            mass=inertial_dict['base_link']['mass'],
            inertia_tensor=inertial_dict['base_link']['inertia'],
            mesh_filename=mesh_filename)
        links_xyz_dict[link.name] = link.xyz
        link.make_link_xml()
        f.write(link.link_xml)
        f.write('\n')

        # others
        written_links = set(['base_link'])
        for joint in joints_dict:
            name = joints_dict[joint]['child']
            if name in written_links:
                continue
            mesh_filename = None
            if mesh_path_prefix is not None:
                mesh_filename = mesh_path_prefix + name + '.stl'
            center_of_mass = \
                [ i-j for i, j in zip(inertial_dict[name]['center_of_mass'], joints_dict[joint]['xyz'])]
            link = Link.Link(name=name, xyz=joints_dict[joint]['xyz'],\
                center_of_mass=center_of_mass,\
                repo=repo, mass=inertial_dict[name]['mass'],\
                inertia_tensor=inertial_dict[name]['inertia'],
                mesh_filename=mesh_filename)
            links_xyz_dict[link.name] = link.xyz
            link.make_link_xml()
            f.write(link.link_xml)
            f.write('\n')
            written_links.add(name)


def write_joint_urdf(joints_dict, repo, links_xyz_dict, file_name):
    """
    Write joints and transmission information into urdf "repo/file_name"


    Parameters
    ----------
    joints_dict: dict
        information of the each joint
    repo: str
        the name of the repository to save the xml file
    links_xyz_dict: dict
        xyz information of the each link
    file_name: str
        urdf full path
    """

    with open(file_name, mode='a') as f:
        for j in joints_dict:
            parent = joints_dict[j]['parent']
            child = joints_dict[j]['child']
            joint_type = joints_dict[j]['type']
            upper_limit = joints_dict[j]['upper_limit']
            lower_limit = joints_dict[j]['lower_limit']
            try:
                xyz = [round(p-c, 6) for p, c in \
                    zip(links_xyz_dict[parent], links_xyz_dict[child])]  # xyz = parent - child
            except KeyError as ke:
                app = adsk.core.Application.get()
                ui = app.userInterface
                ui.messageBox("There seems to be an error with the connection between\n\n%s\nand\n%s\n\nCheck \
whether the connections\nparent=component2=%s\nchild=component1=%s\nare correct or if you need \
to swap component1<=>component2"
                % (parent, child, parent, child), "Error!")
                quit()

            joint = Joint.Joint(name=j, joint_type = joint_type, xyz=xyz, \
            axis=joints_dict[j]['axis'], parent=parent, child=child, \
            upper_limit=upper_limit, lower_limit=lower_limit)
            joint.make_joint_xml()
            joint.make_transmission_xml()
            f.write(joint.joint_xml)
            f.write('\n')

def write_gazebo_endtag(file_name):
    """
    Write about gazebo_plugin and the </robot> tag at the end of the urdf


    Parameters
    ----------
    file_name: str
        urdf full path
    """
    with open(file_name, mode='a') as f:
        f.write('</robot>\n')


def write_urdf(joints_dict, links_xyz_dict, inertial_dict, package_name, robot_name, save_dir):
    try: os.mkdir(save_dir + '/urdf')
    except: pass

    file_name = save_dir + '/urdf/' + robot_name + '.xacro'  # the name of urdf file
    repo = package_name + '/meshes/'  # the repository of binary stl files
    with open(file_name, mode='w') as f:
        f.write('<?xml version="1.0" ?>\n')
        f.write('<robot name="{}" xmlns:xacro="http://www.ros.org/wiki/xacro">\n'.format(robot_name))
        f.write('\n')
        f.write('<xacro:include filename="$(find {})/urdf/materials.xacro" />'.format(package_name))
        f.write('\n')
        f.write('<xacro:include filename="$(find {})/urdf/{}.trans" />'.format(package_name, robot_name))
        f.write('\n')
        f.write('<xacro:include filename="$(find {})/urdf/{}.gazebo" />'.format(package_name, robot_name))
        f.write('\n')

    write_link_urdf(joints_dict, repo, links_xyz_dict, file_name, inertial_dict)
    write_joint_urdf(joints_dict, repo, links_xyz_dict, file_name)
    write_gazebo_endtag(file_name)

def write_urdf_sim(joints_dict, links_xyz_dict, inertial_dict, package_name, robot_name, save_dir):
    try: os.mkdir(save_dir + '/urdf')
    except: pass

    file_name = save_dir + '/urdf/' + robot_name + '.xacro'  # the name of urdf file
    repo = package_name + '/meshes/'  # the repository of binary stl files
    with open(file_name, mode='w') as f:
        f.write('<?xml version="1.0" ?>\n')
        f.write('<robot name="{}" xmlns:xacro="http://www.ros.org/wiki/xacro">\n'.format(robot_name))
        f.write('\n')
        f.write('<xacro:include filename="$(find {})/urdf/materials.xacro" />'.format(package_name))
        f.write('\n')
        f.write('<xacro:include filename="$(find {})/urdf/{}.ros2control" />'.format(package_name, robot_name))
        f.write('\n')
        f.write('<xacro:include filename="$(find {})/urdf/{}.gazebo" />'.format(package_name, robot_name))
        f.write('\n')

    write_link_urdf(joints_dict, repo, links_xyz_dict, file_name, inertial_dict)
    write_joint_urdf(joints_dict, repo, links_xyz_dict, file_name)
    write_gazebo_endtag(file_name)


def write_plain_urdf(joints_dict, links_xyz_dict, inertial_dict, package_name, robot_name, save_dir):
    try: os.mkdir(save_dir + '/urdf')
    except: pass

    file_name = save_dir + '/urdf/' + robot_name + '.urdf'
    repo = package_name + '/meshes/'
    with open(file_name, mode='w') as f:
        f.write('<?xml version="1.0" ?>\n')
        f.write('<robot name="{}">\n'.format(robot_name))
        f.write('\n')
        f.write('<material name="silver">\n')
        f.write('  <color rgba="0.700 0.700 0.700 1.000"/>\n')
        f.write('</material>\n')
        f.write('\n')

    write_link_urdf(joints_dict, repo, links_xyz_dict, file_name, inertial_dict, mesh_path_prefix='../meshes/')
    write_joint_urdf(joints_dict, repo, links_xyz_dict, file_name)
    write_gazebo_endtag(file_name)


def write_materials_xacro(joints_dict, links_xyz_dict, inertial_dict, package_name, robot_name, save_dir):
    try: os.mkdir(save_dir + '/urdf')
    except: pass

    file_name = save_dir + '/urdf/materials.xacro'  # the name of urdf file
    with open(file_name, mode='w') as f:
        f.write('<?xml version="1.0" ?>\n')
        f.write('<robot name="{}" xmlns:xacro="http://www.ros.org/wiki/xacro" >\n'.format(robot_name))
        f.write('\n')
        f.write('<material name="silver">\n')
        f.write('  <color rgba="0.700 0.700 0.700 1.000"/>\n')
        f.write('</material>\n')
        f.write('\n')
        f.write('</robot>\n')

def write_transmissions_xacro(joints_dict, links_xyz_dict, inertial_dict, package_name, robot_name, save_dir):
    """
    Write joints and transmission information into urdf "repo/file_name"


    Parameters
    ----------
    joints_dict: dict
        information of the each joint
    repo: str
        the name of the repository to save the xml file
    links_xyz_dict: dict
        xyz information of the each link
    file_name: str
        urdf full path
    """

    file_name = save_dir + '/urdf/{}.trans'.format(robot_name)  # the name of urdf file
    with open(file_name, mode='w') as f:
        f.write('<?xml version="1.0" ?>\n')
        f.write('<robot name="{}" xmlns:xacro="http://www.ros.org/wiki/xacro" >\n'.format(robot_name))
        f.write('\n')

        for j in joints_dict:
            parent = joints_dict[j]['parent']
            child = joints_dict[j]['child']
            joint_type = joints_dict[j]['type']
            upper_limit = joints_dict[j]['upper_limit']
            lower_limit = joints_dict[j]['lower_limit']
            try:
                xyz = [round(p-c, 6) for p, c in \
                    zip(links_xyz_dict[parent], links_xyz_dict[child])]  # xyz = parent - child
            except KeyError as ke:
                app = adsk.core.Application.get()
                ui = app.userInterface
                ui.messageBox("There seems to be an error with the connection between\n\n%s\nand\n%s\n\nCheck \
whether the connections\nparent=component2=%s\nchild=component1=%s\nare correct or if you need \
to swap component1<=>component2"
                % (parent, child, parent, child), "Error!")
                quit()

            joint = Joint.Joint(name=j, joint_type = joint_type, xyz=xyz, \
            axis=joints_dict[j]['axis'], parent=parent, child=child, \
            upper_limit=upper_limit, lower_limit=lower_limit)
            if joint_type != 'fixed':
                joint.make_transmission_xml()
                f.write(joint.tran_xml)
                f.write('\n')

        f.write('</robot>\n')


def write_ros2control_xacro(joints_dict, links_xyz_dict, inertial_dict, package_name, robot_name, save_dir):
    """
    Write joints and ros2 control information into urdf "repo/file_name"


    Parameters
    ----------
    joints_dict: dict
        information of the each joint
    repo: str
        the name of the repository to save the xml file
    links_xyz_dict: dict
        xyz information of the each link
    file_name: str
        urdf full path
    """

    file_name = save_dir + '/urdf/{}.ros2control'.format(robot_name)  # the name of urdf file
    with open(file_name, mode='w') as f:
        f.write('<?xml version="1.0" ?>\n')
        f.write('<robot name="{}" xmlns:xacro="http://www.ros.org/wiki/xacro" >\n'.format(robot_name))
        f.write('\n')

        '''
        for j in joints_dict:
            parent = joints_dict[j]['parent']
            child = joints_dict[j]['child']
            joint_type = joints_dict[j]['type']
            upper_limit = joints_dict[j]['upper_limit']
            lower_limit = joints_dict[j]['lower_limit']
            try:
                xyz = [round(p-c, 6) for p, c in \
                    zip(links_xyz_dict[parent], links_xyz_dict[child])]  # xyz = parent - child
            except KeyError as ke:
                app = adsk.core.Application.get()
                ui = app.userInterface
                ui.messageBox("There seems to be an error with the connection between\n\n%s\nand\n%s\n\nCheck \
whether the connections\nparent=component2=%s\nchild=component1=%s\nare correct or if you need \
to swap component1<=>component2"
                % (parent, child, parent, child), "Error!")
                quit()

            joint = Joint.Joint(name=j, joint_type = joint_type, xyz=xyz, \
            axis=joints_dict[j]['axis'], parent=parent, child=child, \
            upper_limit=upper_limit, lower_limit=lower_limit)
            if joint_type != 'fixed':
                joint.make_transmission_xml()
                f.write(joint.tran_xml)
                f.write('\n')
        '''
        f.write('</robot>\n')



def write_gazebo_xacro(joints_dict, links_xyz_dict, inertial_dict, package_name, robot_name, save_dir):
    try: os.mkdir(save_dir + '/urdf')
    except: pass

    file_name = save_dir + '/urdf/' + robot_name + '.gazebo'  # the name of urdf file
    repo = robot_name + '/meshes/'  # the repository of binary stl files
    #repo = package_name + '/' + robot_name + '/bin_stl/'  # the repository of binary stl files
    with open(file_name, mode='w') as f:
        f.write('<?xml version="1.0" ?>\n')
        f.write('<robot name="{}" xmlns:xacro="http://www.ros.org/wiki/xacro" >\n'.format(robot_name))
        f.write('\n')
        f.write('<xacro:property name="body_color" value="Gazebo/Silver" />\n')
        f.write('\n')

        gazebo = Element('gazebo')
        plugin = SubElement(gazebo, 'plugin')
        plugin.attrib = {'name':'control', 'filename':'libgazebo_ros_control.so'}
        gazebo_xml = "\n".join(utils.prettify(gazebo).split("\n")[1:])
        f.write(gazebo_xml)

        # for base_link
        f.write('<gazebo reference="base_link">\n')
        f.write('  <material>${body_color}</material>\n')
        f.write('  <mu1>0.2</mu1>\n')
        f.write('  <mu2>0.2</mu2>\n')
        f.write('  <self_collide>true</self_collide>\n')
        f.write('  <gravity>true</gravity>\n')
        f.write('</gazebo>\n')
        f.write('\n')

        # others
        written_refs = set(['base_link'])
        for joint in joints_dict:
            name = joints_dict[joint]['child']
            if name in written_refs:
                continue
            f.write('<gazebo reference="{}">\n'.format(name))
            f.write('  <material>${body_color}</material>\n')
            f.write('  <mu1>0.2</mu1>\n')
            f.write('  <mu2>0.2</mu2>\n')
            f.write('  <self_collide>true</self_collide>\n')
            f.write('</gazebo>\n')
            f.write('\n')
            written_refs.add(name)

        f.write('</robot>\n')

def write_gazebo_sim_xacro(joints_dict, links_xyz_dict, inertial_dict, package_name, robot_name, save_dir):
    try: os.mkdir(save_dir + '/urdf')
    except: pass

    file_name = save_dir + '/urdf/' + robot_name + '.gazebo'  # the name of urdf file
    repo = robot_name + '/meshes/'  # the repository of binary stl files
    #repo = package_name + '/' + robot_name + '/bin_stl/'  # the repository of binary stl files
    with open(file_name, mode='w') as f:
        f.write('<?xml version="1.0" ?>\n')
        f.write('<robot name="{}" xmlns:xacro="http://www.ros.org/wiki/xacro" >\n'.format(robot_name))
        f.write('\n')
        f.write('<xacro:property name="body_color" value="Gazebo/Silver" />\n')
        f.write('\n')

        #gazebo = Element('gazebo')
        #plugin = SubElement(gazebo, 'plugin')
        #plugin.attrib = {'name':'control', 'filename':'libgazebo_ros_control.so'}
        #gazebo_xml = "\n".join(utils.prettify(gazebo).split("\n")[1:])
        #f.write(gazebo_xml)

        # for base_link
        f.write('<gazebo reference="base_link">\n')
        f.write('  <material>${body_color}</material>\n')
        f.write('  <mu1>0.2</mu1>\n')
        f.write('  <mu2>0.2</mu2>\n')
        f.write('  <self_collide>true</self_collide>\n')
        f.write('  <gravity>true</gravity>\n')
        f.write('</gazebo>\n')
        f.write('\n')

        # others
        written_refs = set(['base_link'])
        for joint in joints_dict:
            name = joints_dict[joint]['child']
            if name in written_refs:
                continue
            f.write('<gazebo reference="{}">\n'.format(name))
            f.write('  <material>${body_color}</material>\n')
            f.write('  <mu1>0.2</mu1>\n')
            f.write('  <mu2>0.2</mu2>\n')
            f.write('  <self_collide>true</self_collide>\n')
            f.write('</gazebo>\n')
            f.write('\n')
            written_refs.add(name)

        f.write('</robot>\n')


def write_debug_export_graph(root, joints_dict, save_dir, mesh_export_results=None, occurrence_records=None):
    """
    Write a diagnostic graph for debugging Fusion occurrence and joint export.
    """
    file_name = os.path.join(save_dir, 'debug_export_graph.txt')
    parent_map = None
    if occurrence_records is None:
        parent_map = utils.get_occurrence_parent_map(root)
    mesh_results_by_link = {}
    for result in mesh_export_results or []:
        mesh_results_by_link[result.get('link_name')] = result

    def safe_occ_name(occ):
        if occ is None:
            return 'None'
        try:
            return occ.fullPathName
        except:
            return occ.name

    def safe_component_name(occ):
        try:
            return occ.component.name
        except:
            return 'None'

    def safe_value(value):
        if value is None:
            return 'None'
        if isinstance(value, list):
            return '[' + ', '.join([safe_value(i) for i in value]) + ']'
        return str(value)

    with open(file_name, mode='w') as f:
        f.write('Fusion URDF export debug graph\n')
        f.write('\n')
        f.write('occurrences:\n')
        if occurrence_records is None:
            occurrence_records = []
            for occ in utils.get_all_occurrences(root):
                parent = parent_map.get(utils.occurrence_key(occ))
                occurrence_records.append({
                    'fullPathName': safe_occ_name(occ),
                    'component_name': safe_component_name(occ),
                    'occurrence_name': getattr(occ, 'name', 'None'),
                    'link_name': utils.occurrence_link_name(occ),
                    'parent_occurrence': safe_occ_name(parent),
                    'has_direct_bodies': utils.occurrence_has_bodies(occ),
                    'body_count': utils.occurrence_body_count(occ),
                })

        for occ in occurrence_records:
            mesh_result = mesh_results_by_link.get(occ.get('link_name'))
            f.write('- fullPathName: {}\n'.format(occ.get('fullPathName')))
            f.write('  component.name: {}\n'.format(occ.get('component_name')))
            f.write('  occurrence.name: {}\n'.format(occ.get('occurrence_name')))
            f.write('  link_name: {}\n'.format(occ.get('link_name')))
            f.write('  parent occurrence: {}\n'.format(occ.get('parent_occurrence')))
            f.write('  has direct bodies: {}\n'.format(occ.get('has_direct_bodies')))
            f.write('  body count: {}\n'.format(occ.get('body_count')))
            f.write('  occurrence transform: {}\n'.format(safe_value(occ.get('transform'))))
            if mesh_result is not None:
                f.write('  mesh expected: True\n')
                f.write('  expected mesh path: {}\n'.format(mesh_result.get('expected_mesh_path')))
                f.write('  copied body count: {}\n'.format(mesh_result.get('copied_body_count')))
                f.write('  exported mesh exists: {}\n'.format(mesh_result.get('exported')))
                f.write('  mesh export error: {}\n'.format(mesh_result.get('error')))
            else:
                f.write('  mesh expected: False\n')
            f.write('\n')

        f.write('joints:\n')
        for joint_name in joints_dict:
            joint = joints_dict[joint_name]
            debug = joint.get('debug', {})
            f.write('- joint name: {}\n'.format(debug.get('joint_name', joint_name)))
            f.write('  unique exported joint name: {}\n'.format(joint_name))
            f.write('  source: {}\n'.format(debug.get('source', 'unknown')))
            f.write('  occurrenceOne: {}\n'.format(debug.get('occurrence_one', 'None')))
            f.write('  occurrenceTwo: {}\n'.format(debug.get('occurrence_two', 'None')))
            f.write('  resolved parent link: {}\n'.format(joint.get('parent')))
            f.write('  resolved child link: {}\n'.format(joint.get('child')))
            f.write('  joint type: {}\n'.format(joint.get('type')))
            f.write('  raw axis from Fusion: {}\n'.format(safe_value(debug.get('raw_axis'))))
            f.write('  raw origin one: {}\n'.format(safe_value(debug.get('raw_origin_one'))))
            f.write('  raw origin two: {}\n'.format(safe_value(debug.get('raw_origin_two'))))
            f.write('  legacy origin: {}\n'.format(safe_value(debug.get('legacy_origin'))))
            f.write('  origin one transformed: {}\n'.format(safe_value(debug.get('origin_one_transformed'))))
            f.write('  origin two transformed: {}\n'.format(safe_value(debug.get('origin_two_transformed'))))
            f.write('  context origin transformed: {}\n'.format(safe_value(debug.get('context_origin_transformed'))))
            f.write('  anchored origin transformed: {}\n'.format(safe_value(debug.get('anchored_origin_transformed'))))
            f.write('  parent translation: {}\n'.format(safe_value(debug.get('parent_translation'))))
            f.write('  parent relative origin: {}\n'.format(safe_value(debug.get('parent_relative_origin'))))
            f.write('  origin strategy: {}\n'.format(debug.get('origin_strategy', 'unknown')))
            f.write('  context occurrence: {}\n'.format(debug.get('context_occurrence', 'None')))
            f.write('  context occurrence transform: {}\n'.format(safe_value(debug.get('context_occurrence_transform'))))
            f.write('  occurrenceOne transform: {}\n'.format(safe_value(debug.get('occurrence_one_transform'))))
            f.write('  occurrenceTwo transform: {}\n'.format(safe_value(debug.get('occurrence_two_transform'))))
            f.write('  exported xyz: {}\n'.format(safe_value(joint.get('xyz'))))
            f.write('  exported axis: {}\n'.format(safe_value(joint.get('axis'))))
            f.write('\n')



def write_display_launch(package_name, robot_name, save_dir):
    """
    write display launch file "save_dir/launch/display.launch"


    Parameter
    ---------
    robot_name: str
    name of the robot
    save_dir: str
    path of the repository to save
    """
    try: os.mkdir(save_dir + '/launch')
    except: pass

    file_text = launch_templates.get_display_launch_text(package_name, robot_name)

    file_name = os.path.join(save_dir, 'launch', 'display.launch.py')
    with open(file_name, mode='w') as f:
        f.write(file_text)

def write_gazebo_launch(package_name, robot_name, save_dir):
    """
    write gazebo launch file "save_dir/launch/gazebo.launch"


    Parameter
    ---------
    robot_name: str
        name of the robot
    save_dir: str
        path of the repository to save
    """

    try: os.mkdir(save_dir + '/launch')
    except: pass

    file_text = launch_templates.get_gazebo_launch_text(package_name, robot_name)

    file_name = os.path.join(save_dir, 'launch', 'gazebo.launch.py')
    with open(file_name, mode='w') as f:
        f.write(file_text)


def write_gazebo_sim_launch(package_name, robot_name, save_dir):
    """
    write gazebo launch file "save_dir/launch/gazebo.launch"


    Parameter
    ---------
    robot_name: str
        name of the robot
    save_dir: str
        path of the repository to save
    """

    try: os.mkdir(save_dir + '/launch')
    except: pass

    file_text = launch_templates.get_gazebo_sim_launch_text(package_name, robot_name)

    file_name = os.path.join(save_dir, 'launch', 'gazebo.launch.py')
    with open(file_name, mode='w') as f:
        f.write(file_text)
