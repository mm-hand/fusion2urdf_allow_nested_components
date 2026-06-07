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


def make_unique_name(name, used_names):
    """
    Return a sanitized name that is unique within used_names.
    """
    base_name = sanitize_name(name)
    if not base_name:
        base_name = 'unnamed'

    unique_name = base_name
    index = 2
    while unique_name in used_names:
        unique_name = '{}_{}'.format(base_name, index)
        index += 1

    used_names.add(unique_name)
    return unique_name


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


def get_direct_body_count(occ):
    """
    Return direct body count without creating assembly-context body proxies.
    Some Fusion proxy occurrences can throw InternalValidationError when body
    proxies are created only for link discovery.
    """
    try:
        return occ.component.bRepBodies.count
    except:
        try:
            return occ.bRepBodies.count
        except:
            return 0


def occurrence_has_bodies(occ):
    """
    Return True when an occurrence directly owns geometry for a URDF link.
    """
    return get_direct_body_count(occ) > 0


def occurrence_body_count(occ):
    """
    Return the number of bodies directly owned by this occurrence.
    """
    return get_direct_body_count(occ)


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


def occurrence_key(occ):
    """
    Return a stable key for mapping an occurrence during one export run.
    """
    try:
        return occ.fullPathName
    except:
        pass
    try:
        return occ.name
    except:
        pass
    try:
        return occ.entityToken
    except:
        return str(id(occ))


def get_occurrence_parent_map(root):
    """
    Return a map from occurrence key to its direct parent occurrence.
    """
    parent_map = {}

    def walk(occ, parent):
        parent_map[occurrence_key(occ)] = parent
        for child in get_child_occurrences(occ):
            walk(child, occ)

    for occ in root.occurrences:
        walk(occ, None)

    return parent_map


def get_parent_link_occurrence(occ, parent_map):
    """
    Return the nearest ancestor occurrence that is exported as a URDF link.
    """
    parent = parent_map.get(occurrence_key(occ))
    while parent is not None:
        if occurrence_has_bodies(parent):
            return parent
        parent = parent_map.get(occurrence_key(parent))
    return None


def get_occurrence_debug_records(root):
    """
    Capture occurrence debug data before temporary export components rename the
    original assembly.
    """
    parent_map = get_occurrence_parent_map(root)
    records = []

    def safe_occ_name(occ):
        if occ is None:
            return 'None'
        try:
            return occ.fullPathName
        except:
            return occ.name

    for occ in get_all_occurrences(root):
        parent = parent_map.get(occurrence_key(occ))
        records.append({
            'key': occurrence_key(occ),
            'fullPathName': safe_occ_name(occ),
            'component_name': occ.component.name,
            'occurrence_name': getattr(occ, 'name', 'None'),
            'link_name': occurrence_link_name(occ),
            'parent_occurrence': safe_occ_name(parent),
            'has_direct_bodies': occurrence_has_bodies(occ),
            'body_count': occurrence_body_count(occ),
            'transform': occ.transform.asArray(),
        })
    return records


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


def resolve_link_occurrence(occ, preferred_component_names=None):
    """
    Resolve a joint occurrence to the leaf occurrence used as a URDF link.

    If the joint references an occurrence that directly owns geometry, use it.
    If it references an empty assembly that contains exactly one link, use that
    link. If a preferred component name is provided, use the matching child link
    under an assembly before treating multiple links as ambiguous.
    """
    if occurrence_has_bodies(occ):
        return occ

    links = get_link_occurrences_under(occ)
    if preferred_component_names is not None:
        for preferred_name in preferred_component_names:
            matches = []
            for link in links:
                try:
                    if link.component.name == preferred_name:
                        matches.append(link)
                except:
                    pass
            if len(matches) == 1:
                return matches[0]

    if len(links) == 1:
        return links[0]
    return None


def get_all_joint_records(root):
    """
    Collect joints from the root and nested components with their occurrence
    context.
    """
    joint_records = []
    seen = set()

    def add_joint(joint, context_occ=None):
        contextual_joint = joint
        context_key = 'root'
        if context_occ is not None:
            context_key = occurrence_key(context_occ)
            try:
                contextual_joint = joint.createForAssemblyContext(context_occ)
            except:
                contextual_joint = joint

        try:
            key = context_key + '|' + contextual_joint.entityToken
        except:
            key = context_key + '|' + contextual_joint.name
        if key not in seen:
            seen.add(key)
            joint_records.append({
                'joint': contextual_joint,
                'context_occurrence': context_occ,
            })

    def add_joints_from_component(component, context_occ=None):
        try:
            for joint in component.joints:
                add_joint(joint, context_occ)
        except:
            pass

    add_joints_from_component(root)
    for occ in get_all_occurrences(root):
        add_joints_from_component(occ.component, occ)

    return joint_records


def get_all_joints(root):
    """
    Collect joints from the root and nested components.
    """
    return [record['joint'] for record in get_all_joint_records(root)]


def copy_occs(root):
    """
    duplicate all link components
    """
    def copy_body(allOccs, occs, link_name):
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
            new_occs.component.name = link_name
        new_occs = allOccs.item((allOccs.count-1))
        copied_body_count = 0
        copy_errors = []
        for body in bodies:
            try:
                body.copyToComponent(new_occs)
                copied_body_count += 1
            except Exception as e:
                copy_errors.append(str(e))
        return {
            'occurrence': new_occs,
            'link_name': link_name,
            'source_full_path': safe_full_path(occs),
            'source_body_count': len(bodies),
            'copied_body_count': copied_body_count,
            'copy_errors': copy_errors,
        }

    def safe_full_path(occ):
        try:
            return occ.fullPathName
        except:
            return occ.name

    allOccs = root.occurrences
    oldOccs = []
    copied_occs = []
    copy_records = []
    for occs in get_link_occurrences(root):
        body_count = occurrence_body_count(occs)
        if body_count > 0:
            copy_records.append({
                'occurrence': occs,
                'link_name': occurrence_link_name(occs),
            })

    for record in copy_records:
        occs = record['occurrence']
        copied_occs.append(copy_body(allOccs, occs, record['link_name']))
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
    results = []
    for item in occurrences:
        occ = item['occurrence']
        link_name = item['link_name']
        expected_path = os.path.join(scriptDir, link_name + '.stl')
        result = {
            'link_name': link_name,
            'source_full_path': item.get('source_full_path'),
            'source_body_count': item.get('source_body_count', 0),
            'copied_body_count': item.get('copied_body_count', 0),
            'expected_mesh_path': expected_path,
            'exported': False,
            'error': None,
        }
        if item.get('copy_errors'):
            result['error'] = '; '.join(item['copy_errors'])
            results.append(result)
            continue

        if result['copied_body_count'] == 0:
            result['error'] = 'No bodies were copied to the export component.'
            results.append(result)
            continue

        try:
            print(link_name)
            fileName = scriptDir + "/" + link_name
            # create stl exportOptions
            stlExportOptions = exportMgr.createSTLExportOptions(occ, fileName)
            stlExportOptions.sendToPrintUtility = False
            stlExportOptions.isBinaryFormat = True
            # options are .MeshRefinementLow .MeshRefinementMedium .MeshRefinementHigh
            stlExportOptions.meshRefinement = adsk.fusion.MeshRefinementSettings.MeshRefinementLow
            exportMgr.execute(stlExportOptions)
            result['exported'] = os.path.exists(expected_path)
            if not result['exported']:
                result['error'] = 'Expected mesh file was not created.'
        except Exception as e:
            result['error'] = str(e)
            print('Component ' + link_name + ' has something wrong.')
        results.append(result)
    return results


def get_mesh_export_failures(mesh_export_results):
    return [result for result in mesh_export_results if not result.get('exported')]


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
