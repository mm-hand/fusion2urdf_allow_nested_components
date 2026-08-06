# -*- coding: utf-8 -*-
"""
Created on Sun May 12 19:15:34 2019

@author: syuntoku
"""

import adsk, adsk.core, adsk.fusion
import math
import os.path, re
from xml.etree import ElementTree
from xml.dom import minidom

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


def matrix_to_list(matrix):
    try:
        return list(matrix.asArray())
    except:
        return None


def identity_matrix():
    return [
        1.0, 0.0, 0.0, 0.0,
        0.0, 1.0, 0.0, 0.0,
        0.0, 0.0, 1.0, 0.0,
        0.0, 0.0, 0.0, 1.0,
    ]


def matrix_multiply(a, b):
    if a is None or b is None:
        return None
    result = [0.0] * 16
    for row in range(4):
        for col in range(4):
            result[row * 4 + col] = sum(
                a[row * 4 + k] * b[k * 4 + col]
                for k in range(4)
            )
    return result


def matrix_inverse_rigid(m):
    if m is None:
        return None
    result = identity_matrix()
    for row in range(3):
        for col in range(3):
            result[row * 4 + col] = m[col * 4 + row]
    t = [m[3], m[7], m[11]]
    inv_t = [
        -sum(result[row * 4 + col] * t[col] for col in range(3))
        for row in range(3)
    ]
    result[3], result[7], result[11] = inv_t
    return result


def transform_point(m, point):
    if m is None or point is None:
        return None
    return [
        m[row * 4 + 0] * point[0] +
        m[row * 4 + 1] * point[1] +
        m[row * 4 + 2] * point[2] +
        m[row * 4 + 3]
        for row in range(3)
    ]


def transform_vector(m, vector):
    if m is None or vector is None:
        return None
    return [
        m[row * 4 + 0] * vector[0] +
        m[row * 4 + 1] * vector[1] +
        m[row * 4 + 2] * vector[2]
        for row in range(3)
    ]


def matrix_translation(m):
    if m is None:
        return None
    return [m[3], m[7], m[11]]


def world_aligned_frame(transform):
    """
    Return an identity-rotation frame at transform's translation.
    """
    if transform is None:
        return None
    frame = identity_matrix()
    frame[3], frame[7], frame[11] = matrix_translation(transform)
    return frame


def matrix_to_urdf_rpy(m):
    if m is None:
        return [0.0, 0.0, 0.0]

    r00, r01, r02 = m[0], m[1], m[2]
    r10, r11, r12 = m[4], m[5], m[6]
    r20, r21, r22 = m[8], m[9], m[10]
    sy = math.sqrt(r00 * r00 + r10 * r10)

    if sy > 1e-9:
        roll = math.atan2(r21, r22)
        pitch = math.atan2(-r20, sy)
        yaw = math.atan2(r10, r00)
    else:
        roll = math.atan2(-r12, r11)
        pitch = math.atan2(-r20, sy)
        yaw = 0.0

    return [roll, pitch, yaw]


def normalize_vector(vector):
    if vector is None:
        return None
    norm = math.sqrt(sum(value * value for value in vector))
    if norm < 1e-12:
        return None
    return [value / norm for value in vector]


def vector_distance(a, b):
    if a is None or b is None:
        return None
    return math.sqrt(sum((a[i] - b[i]) * (a[i] - b[i]) for i in range(3)))


def cm_to_m_vector(vector, precision=6):
    if vector is None:
        return None
    return [round(value / 100.0, precision) for value in vector]


def rounded_vector(vector, precision=6):
    if vector is None:
        return None
    return [round(value, precision) for value in vector]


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


def get_direct_native_bodies(occ):
    """
    Return bodies owned directly by this occurrence's component in component
    local coordinates.
    """
    try:
        return collection_to_list(occ.component.bRepBodies)
    except:
        return []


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


def get_export_link_occurrences(root):
    """
    Return occurrences that should be represented as URDF links.

    Only occurrences that directly own geometry become URDF links. Empty
    assembly occurrences are intentionally skipped; when a Fusion joint points
    at an empty assembly, resolve_link_occurrence may map it to a single
    geometry-bearing descendant.
    """
    return get_link_occurrences(root)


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


def get_parent_link_occurrence(occ, parent_map, link_keys=None):
    """
    Return the nearest ancestor occurrence that is exported as a URDF link.
    """
    parent = parent_map.get(occurrence_key(occ))
    while parent is not None:
        if link_keys is not None:
            if occurrence_key(parent) in link_keys:
                return parent
        elif occurrence_has_bodies(parent):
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


def resolve_link_occurrence(occ):
    """
    Resolve a joint occurrence to the occurrence used as a URDF link.

    Joint endpoints should normally reference a geometry-bearing occurrence.
    If Fusion reports an empty assembly occurrence, use its only geometry
    descendant. Multiple geometry descendants are ambiguous and should be fixed
    in the Fusion model.
    """
    if occurrence_has_bodies(occ):
        return occ

    links = get_link_occurrences_under(occ)
    if len(links) == 1:
        return links[0]
    return None


def get_all_joint_records(root):
    """
    Collect joints and assembly constraints in root-component context.

    Fusion keeps ordinary joints, as-built joints, and the newer face-based
    assembly constraints in separate collections.  Prefer the flattened
    ``all*`` collections because they provide root-assembly proxies.  Also
    merge the local collections because Fusion's preview inferred-joint API can
    omit inferred joints from ``allJoints`` even though they are present in the
    component's ``joints`` collection and visible in the browser.
    """
    joint_records = []
    seen = set()

    def add_joint(joint, context_occ=None, source='fusion_joint'):
        contextual_joint = joint
        if context_occ is not None:
            try:
                contextual_joint = joint.createForAssemblyContext(context_occ)
            except:
                contextual_joint = joint

        assembly_context = context_occ
        try:
            if contextual_joint.assemblyContext is not None:
                assembly_context = contextual_joint.assemblyContext
        except:
            pass
        context_key = (
            occurrence_key(assembly_context)
            if assembly_context is not None
            else 'root'
        )

        native_joint = contextual_joint
        try:
            if contextual_joint.nativeObject is not None:
                native_joint = contextual_joint.nativeObject
        except:
            pass
        try:
            entity_key = native_joint.entityToken
        except:
            try:
                entity_key = native_joint.name
            except:
                entity_key = str(id(native_joint))
        key = source + '|' + context_key + '|' + str(entity_key)
        if key not in seen:
            seen.add(key)
            joint_records.append({
                'joint': contextual_joint,
                'context_occurrence': context_occ,
                'source': source,
            })

    def add_joint_collection(component, collection_name, context_occ, source):
        try:
            for joint in getattr(component, collection_name):
                add_joint(joint, context_occ, source)
        except:
            pass

    def add_joints_from_component(component, context_occ=None):
        add_joint_collection(component, 'joints', context_occ, 'fusion_joint')
        add_joint_collection(component, 'asBuiltJoints', context_occ, 'fusion_as_built_joint')
        add_joint_collection(
            component,
            'assemblyConstraints',
            context_occ,
            'fusion_assembly_constraint',
        )

    flattened_collection_names = [
        ('allJoints', 'fusion_joint'),
        ('allAsBuiltJoints', 'fusion_as_built_joint'),
        ('allAssemblyConstraints', 'fusion_assembly_constraint'),
    ]
    for collection_name, source in flattened_collection_names:
        add_joint_collection(root, collection_name, None, source)

    # The all* collections are not reliable for preview inferred joints in all
    # Fusion builds.  Merge local collections and let add_joint de-duplicate
    # native/root objects and assembly-context proxies.
    add_joints_from_component(root)
    try:
        occurrences = get_all_occurrences(root)
    except:
        occurrences = []
    for occ in occurrences:
        add_joints_from_component(occ.component, occ)

    return joint_records


def get_all_joints(root):
    """
    Collect joints and assembly constraints from the complete assembly.
    """
    return [record['joint'] for record in get_all_joint_records(root)]


def zero_joint_positions(root):
    """
    Temporarily drive ordinary and as-built revolute/slider joints to q=0.

    Returns opaque state records for ``restore_joint_positions``.  Fusion
    exposes the current driven value separately from the joint's definition;
    exporting at q=0 prevents the current canvas pose from being baked into the
    URDF as its zero configuration.
    """
    states = []
    seen = set()
    for record in get_all_joint_records(root):
        if record.get('source') == 'fusion_assembly_constraint':
            continue
        joint = record.get('joint')
        try:
            key = joint.entityToken
        except:
            key = str(id(joint))
        if key in seen:
            continue
        seen.add(key)

        try:
            motion = joint.jointMotion
            joint_type = motion.jointType
        except:
            continue

        attribute = None
        if joint_type == 1:
            attribute = 'rotationValue'
        elif joint_type == 2:
            attribute = 'slideValue'
        if attribute is None:
            continue

        try:
            value = getattr(motion, attribute)
            states.append({
                'motion': motion,
                'attribute': attribute,
                'value': value,
                'joint_name': getattr(joint, 'name', ''),
                'zeroed': False,
            })
            setattr(motion, attribute, 0.0)
            states[-1]['zeroed'] = True
        except:
            pass
    return states


def restore_joint_positions(states):
    """Restore joint values captured by ``zero_joint_positions``."""
    for state in reversed(states or []):
        if not state.get('zeroed'):
            continue
        try:
            setattr(state['motion'], state['attribute'], state['value'])
        except:
            pass


def copy_occs(root):
    """
    Duplicate link geometry into temporary identity components for STL export.

    Bodies are copied through assembly-context proxies, so repeated component
    instances keep their occurrence placement in the exported STL.
    """
    def copy_body(allOccs, occs, link_name):
        """
        copy assembly-context bodies to a temporary component
        """
        bodies = get_direct_bodies(occs)
        transform = adsk.core.Matrix3D.create()

        new_occs = allOccs.addNewComponent(transform)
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
    copied_occs = []
    copy_records = []
    for occs in get_export_link_occurrences(root):
        body_count = occurrence_body_count(occs)
        if body_count > 0:
            copy_records.append({
                'occurrence': occs,
                'link_name': occurrence_link_name(occs),
            })

    for record in copy_records:
        occs = record['occurrence']
        copied_occs.append(copy_body(allOccs, occs, record['link_name']))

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
