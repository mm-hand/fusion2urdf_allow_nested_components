# -*- coding: utf-8 -*-
"""
Created on Sun May 12 19:15:34 2019

@author: syuntoku
"""

import adsk, adsk.core, adsk.fusion
import os.path, re
from xml.etree import ElementTree
from xml.dom import minidom
from shutil import copytree
import fileinput
import sys

def sanitize_name(name):
    """
    Convert a Fusion name/path into a URDF and filename friendly name.
    """
    return re.sub('[^A-Za-z0-9_]', '_', name).strip('_')


def collection_to_list(collection):
    """
    Convert Fusion API collections to ordinary Python lists.
    """
    try:
        return [item for item in collection]
    except:
        return [collection.item(i) for i in range(collection.count)]


def get_child_occurrences(occ):
    """
    Return the direct children of an occurrence, if Fusion exposes them.
    """
    try:
        return collection_to_list(occ.childOccurrences)
    except:
        return []


def get_direct_bodies(occ):
    """
    Return bodies owned directly by this occurrence's component.

    Occurrence-level body/property queries can include nested child occurrence
    geometry, which would double count child links in URDF.
    """
    try:
        bodies = collection_to_list(occ.component.bRepBodies)
    except:
        try:
            bodies = collection_to_list(occ.bRepBodies)
        except:
            bodies = []

    body_proxies = []
    for body in bodies:
        try:
            body_proxies.append(body.createForAssemblyContext(occ))
        except:
            body_proxies.append(body)
    return body_proxies


def occurrence_has_bodies(occ):
    """
    Return True when an occurrence directly owns geometry for a URDF link.
    """
    return len(get_direct_bodies(occ)) > 0


def occurrence_body_count(occ):
    """
    Return the number of bodies directly owned by this occurrence.
    """
    return len(get_direct_bodies(occ))


def get_link_occurrences(root):
    """
    Return every occurrence under the root that directly owns geometry.
    These occurrences are treated as URDF links.
    """
    links = []

    def walk(occ):
        if occurrence_has_bodies(occ):
            links.append(occ)
        children = get_child_occurrences(occ)
        for child in children:
            walk(child)

    for occ in root.occurrences:
        walk(occ)

    return links


def get_leaf_occurrences(root):
    """
    Return the lowest-level occurrences under the root component.
    """
    leaves = []

    def walk(occ):
        children = get_child_occurrences(occ)
        if children:
            for child in children:
                walk(child)
        else:
            leaves.append(occ)

    for occ in root.occurrences:
        walk(occ)

    return leaves


def get_all_occurrences(root):
    """
    Return every occurrence under the root component.
    """
    occs = []

    def walk(occ):
        occs.append(occ)
        for child in get_child_occurrences(occ):
            walk(child)

    for occ in root.occurrences:
        walk(occ)

    return occs


def get_link_occurrences_under(occ):
    """
    Return link occurrences under a specific occurrence.
    """
    links = []

    def walk(current):
        if occurrence_has_bodies(current):
            links.append(current)
        children = get_child_occurrences(current)
        for child in children:
            walk(child)

    walk(occ)
    return links


def get_leaf_occurrences_under(occ):
    """
    Return leaf occurrences under a specific occurrence.
    """
    leaves = []

    def walk(current):
        children = get_child_occurrences(current)
        if children:
            for child in children:
                walk(child)
        else:
            leaves.append(current)

    walk(occ)
    return leaves


def occurrence_link_name(occ):
    """
    Return the URDF link name for an occurrence.

    fullPathName keeps names unique when different branches contain
    occurrences with the same local name.
    """
    if occ.component.name == 'base_link':
        return 'base_link'

    try:
        name = occ.fullPathName
    except:
        name = occ.name

    link_name = sanitize_name(name)
    if not link_name:
        link_name = sanitize_name(occ.name)
    return link_name


def resolve_link_occurrence(occ):
    """
    Resolve a joint occurrence to the leaf occurrence used as a URDF link.

    If the joint references an occurrence that directly owns geometry, use it.
    If it references an empty assembly that contains exactly one link, use that
    link. Assemblies containing multiple links are ambiguous for one URDF joint.
    """
    if occurrence_has_bodies(occ):
        return occ

    links = get_link_occurrences_under(occ)
    if len(links) == 1:
        return links[0]
    return None


def get_all_joints(root):
    """
    Collect joints from the root and nested components.
    """
    joints = []
    seen = set()

    def add_joint(joint):
        try:
            key = joint.entityToken
        except:
            key = joint.name
        if key not in seen:
            seen.add(key)
            joints.append(joint)

    def add_joints_from_component(component):
        try:
            for joint in component.joints:
                add_joint(joint)
        except:
            pass

    add_joints_from_component(root)
    for occ in get_all_occurrences(root):
        add_joints_from_component(occ.component)

    return joints


def copy_occs(root):
    """
    duplicate all link components
    """
    def copy_body(allOccs, occs):
        """
        copy the old occs to new component
        """

        bodies = get_direct_bodies(occs)
        transform = adsk.core.Matrix3D.create()

        # Create new components from occs
        # This support even when a component has some occses.

        new_occs = allOccs.addNewComponent(transform)  # this create new occs
        if occs.component.name == 'base_link':
            occs.component.name = 'old_component'
            new_occs.component.name = 'base_link'
        else:
            new_occs.component.name = occurrence_link_name(occs)
        new_occs = allOccs.item((allOccs.count-1))
        for body in bodies:
            body.copyToComponent(new_occs)
        return new_occs

    allOccs = root.occurrences
    oldOccs = []
    copied_occs = []
    coppy_list = get_link_occurrences(root)
    for occs in coppy_list:
        if occurrence_body_count(occs) > 0:
            copied_occs.append(copy_body(allOccs, occs))
            oldOccs.append(occs)

    for occs in oldOccs:
        occs.component.name = 'old_component'

    return copied_occs


def export_stl(design, save_dir, occurrences):
    """
    export stl files into "sace_dir/"


    Parameters
    ----------
    design: adsk.fusion.Design.cast(product)
    save_dir: str
        directory path to save
    occurrences: list of copied link occurrences
    """

    # create a single exportManager instance
    exportMgr = design.exportManager
    # get the script location
    try: os.mkdir(save_dir + '/meshes')
    except: pass
    scriptDir = save_dir + '/meshes'
    # export the occurrence one by one in the component to a specified file
    for occ in occurrences:
        if 'old_component' not in occ.component.name:
            try:
                print(occ.component.name)
                fileName = scriptDir + "/" + occ.component.name
                # create stl exportOptions
                stlExportOptions = exportMgr.createSTLExportOptions(occ, fileName)
                stlExportOptions.sendToPrintUtility = False
                stlExportOptions.isBinaryFormat = True
                # options are .MeshRefinementLow .MeshRefinementMedium .MeshRefinementHigh
                stlExportOptions.meshRefinement = adsk.fusion.MeshRefinementSettings.MeshRefinementLow
                exportMgr.execute(stlExportOptions)
            except:
                print('Component ' + occ.component.name + 'has something wrong.')


def file_dialog(ui):
    """
    display the dialog to save the file
    """
    # Set styles of folder dialog.
    folderDlg = ui.createFolderDialog()
    folderDlg.title = 'Fusion Folder Dialog'

    # Show folder dialog
    dlgResult = folderDlg.showDialog()
    if dlgResult == adsk.core.DialogResults.DialogOK:
        return folderDlg.folder
    return False


def origin2center_of_mass(inertia, center_of_mass, mass):
    """
    convert the moment of the inertia about the world coordinate into
    that about center of mass coordinate


    Parameters
    ----------
    moment of inertia about the world coordinate:  [xx, yy, zz, xy, yz, xz]
    center_of_mass: [x, y, z]


    Returns
    ----------
    moment of inertia about center of mass : [xx, yy, zz, xy, yz, xz]
    """
    x = center_of_mass[0]
    y = center_of_mass[1]
    z = center_of_mass[2]
    translation_matrix = [y**2+z**2, x**2+z**2, x**2+y**2,
                         -x*y, -y*z, -x*z]
    return [ round(i - mass*t, 6) for i, t in zip(inertia, translation_matrix)]


def prettify(elem):
    """
    Return a pretty-printed XML string for the Element.
    Parameters
    ----------
    elem : xml.etree.ElementTree.Element


    Returns
    ----------
    pretified xml : str
    """
    rough_string = ElementTree.tostring(elem, 'utf-8')
    reparsed = minidom.parseString(rough_string)
    return reparsed.toprettyxml(indent="  ")

def create_package(package_name, save_dir, package_dir):
    try: os.mkdir(save_dir + '/launch')
    except: pass

    try: os.mkdir(save_dir + '/urdf')
    except: pass

    try: os.mkdir(save_dir + '/config')
    except: pass

    try: os.mkdir(save_dir + '/' +package_name)
    except: pass
    with open(os.path.join(save_dir, package_name, '__init__.py'), 'w'):
        pass

    try: os.mkdir(save_dir + '/resource')
    except: pass
    with open(os.path.join(save_dir, 'resource', package_name), 'w'):
        pass

    try: os.mkdir(save_dir + '/test')
    except: pass

    copytree(package_dir, save_dir, dirs_exist_ok=True)

def update_setup_py(save_dir, package_name):
    file_name = save_dir + '/setup.py'

    for line in fileinput.input(file_name, inplace=True):
        if "package_name = 'fusion2urdf_ros2'" in line:
            sys.stdout.write("package_name = '" + package_name + "'\n")
        else:
            sys.stdout.write(line)

def update_setup_cfg(save_dir, package_name):
    file_name = save_dir + '/setup.cfg'

    for line in fileinput.input(file_name, inplace=True):
        if "script-dir" in line:
            sys.stdout.write("script-dir=$base/lib/" + package_name + "\n")
        elif "install-scripts" in line:
            sys.stdout.write("install-scripts=$base/lib/" + package_name + "\n")
        else:
            sys.stdout.write(line)

def update_package_xml(save_dir, package_name):
    file_name = save_dir + '/package.xml'

    for line in fileinput.input(file_name, inplace=True):
        if '<name>' in line:
            sys.stdout.write("<name>" + package_name + "</name>\n")
        elif '<description>' in line:
            sys.stdout.write("<description>The " + package_name + " package</description>\n")
        else:
            sys.stdout.write(line)
