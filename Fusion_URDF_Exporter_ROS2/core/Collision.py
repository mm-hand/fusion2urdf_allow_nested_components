# -*- coding: utf-8 -*-
"""
Primitive collision fitting for exported STL meshes.

This module intentionally uses only the Python standard library so it can run
inside Fusion 360's bundled Python environment.
"""

import csv
import math
import os
import struct


CSV_FIELDS = [
    'link',
    'source_mesh',
    'primitive_index',
    'primitive_type',
    'reason',
    'point_count',
    'trim_percent',
    'padding_mm',
    'trimmed_extents_m',
    'primitive_size_m',
    'origin_xyz',
    'origin_rpy',
    'raw_axis',
    'smoothed_axis',
    'smoothing_group',
    'note',
]


DEFAULT_SETTINGS = {
    'trim_percent': 1.0,
    'padding_mm': 1.0,
    'max_points': 20000,
    'capsule_ratio': 1.8,
    'cylinder_ratio': 1.35,
    'round_ratio_tolerance': 0.25,
    'sphere_ratio': 1.25,
    'radius_percentile': 92.0,
    'radius_bins': 9,
    'radius_axial_trim_percent': 15.0,
    'radius_bin_min_fraction': 0.02,
    'radius_bin_select_percentile': 50.0,
    'axis_smoothing_angle_deg': 18.0,
    'axis_smoothing_min_group': 2,
}


def populate_collision_primitives(links_dict, save_dir, joints_dict=None, settings=None):
    if settings is None and isinstance(joints_dict, dict) and any(key in DEFAULT_SETTINGS for key in joints_dict):
        settings = joints_dict
        joints_dict = None
    settings = _settings(settings)
    rows = []
    for link_name in _ordered_links(links_dict):
        link = links_dict[link_name]
        mesh_filename = link.get('mesh_filename')
        if not mesh_filename:
            continue

        mesh_path = os.path.join(save_dir, 'meshes', link_name + '.stl')
        points = _read_stl_points_m(mesh_path, settings['max_points'])
        primitives, extents = _fit_primitives(points, settings)
        link['collision_point_count'] = len(points)
        link['collision_extents'] = extents
        collision_origin = _transform_from_xyz_rpy(
            link.get('visual_origin_xyz', [0.0, 0.0, 0.0]),
            link.get('visual_origin_rpy', [0.0, 0.0, 0.0]),
        )

        link['collision_primitives'] = []
        for index, primitive in enumerate(primitives):
            collision = _transform_multiply(
                collision_origin,
                _transform_from_center_rotation(primitive['center'], primitive['rotation']),
            )
            transformed_axis = _matrix_axis(collision, 2) if primitive['type'] == 'cylinder' else [0.0, 0.0, 0.0]
            primitive_data = {
                'type': primitive['type'],
                'xyz': _round_vector(_matrix_translation(collision)),
                'rpy': _round_vector(_matrix_to_rpy(collision)),
                'size': tuple(_round_value(value) for value in primitive['size']),
                'reason': primitive['reason'],
                'axis': _round_vector(transformed_axis),
                'raw_axis': _round_vector(transformed_axis),
                'smoothing_group': '',
                'smoothed_axis': '',
                'note': '',
            }
            if primitive['type'] == 'mesh':
                primitive_data['filename'] = mesh_filename
                primitive_data['scale'] = '0.001 0.001 0.001'
            link['collision_primitives'].append(primitive_data)
    _smooth_capsule_axes_by_chain(links_dict, joints_dict or {}, settings)

    for link_name in _ordered_links(links_dict):
        link = links_dict[link_name]
        mesh_filename = link.get('mesh_filename')
        for index, primitive in enumerate(link.get('collision_primitives') or []):
            rows.append(_debug_row(
                link_name,
                mesh_filename,
                index,
                primitive,
                link.get('collision_point_count', 0),
                settings,
                link.get('collision_extents', [0.0, 0.0, 0.0]),
            ))

    return rows


def write_debug_collision_primitives(rows, save_dir):
    file_name = os.path.join(save_dir, 'debug_collision_primitives.csv')
    with open(file_name, mode='w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=CSV_FIELDS)
        writer.writeheader()
        for row in rows:
            writer.writerow(row)


def _settings(settings):
    merged = dict(DEFAULT_SETTINGS)
    if settings:
        merged.update(settings)
    return merged


def _ordered_links(links_dict):
    names = list(links_dict.keys())
    if 'base_link' in names:
        names.remove('base_link')
        return ['base_link'] + names
    return names


def _read_stl_points_m(path, max_points):
    if not os.path.exists(path):
        raise FileNotFoundError(path)
    with open(path, 'rb') as f:
        data = f.read()

    points = _read_binary_stl_points(data)
    if points is None:
        try:
            points = _read_ascii_stl_points(data.decode('utf-8', errors='ignore'))
        except:
            points = []
    if len(points) < 4:
        raise ValueError('STL has fewer than four vertices: {}'.format(path))

    step = max(1, int(math.ceil(float(len(points)) / float(max_points))))
    sampled = points[::step]
    return [[value * 0.001 for value in point] for point in sampled]


def _read_binary_stl_points(data):
    if len(data) < 84:
        return None
    count = struct.unpack_from('<I', data, 80)[0]
    expected = 84 + count * 50
    if expected != len(data):
        return None
    points = []
    offset = 84
    for _i in range(count):
        offset += 12
        for _j in range(3):
            points.append(list(struct.unpack_from('<fff', data, offset)))
            offset += 12
        offset += 2
    return points


def _read_ascii_stl_points(text):
    points = []
    for line in text.splitlines():
        words = line.strip().split()
        if len(words) == 4 and words[0].lower() == 'vertex':
            points.append([float(words[1]), float(words[2]), float(words[3])])
    return points


def _fit_primitives(points, settings):
    padding_m = settings['padding_mm'] * 0.001
    center, axes, extents = _principal_frame(points, settings['trim_percent'], padding_m)
    long_extent, mid_extent, short_extent = extents
    long_axis, mid_axis, short_axis = axes[0], axes[1], axes[2]

    longest_to_mid = long_extent / max(mid_extent, 1e-12)
    mid_to_short = mid_extent / max(short_extent, 1e-12)
    longest_to_short = long_extent / max(short_extent, 1e-12)
    round_section = mid_to_short <= 1.0 + settings['round_ratio_tolerance']

    if longest_to_short <= settings['sphere_ratio']:
        radius = 0.5 * max(extents)
        return [_primitive('sphere', center, _identity_rotation(), (radius,), 'near-equal principal extents')], extents

    if longest_to_mid >= settings['capsule_ratio'] and round_section:
        radius = _robust_radius(points, center, long_axis, settings)
        cylinder_length = max(long_extent - 2.0 * radius, 0.0)
        if cylinder_length <= 1e-9:
            return [_primitive('sphere', center, _identity_rotation(), (radius,), 'capsule collapsed to sphere')], extents
        rotation = _right_handed([mid_axis, short_axis, long_axis])
        offset = [long_axis[i] * 0.5 * cylinder_length for i in range(3)]
        return [
            _primitive('cylinder', center, rotation, (radius, cylinder_length), 'elongated round section', axis=long_axis),
            _primitive('sphere', _sub(center, offset), _identity_rotation(), (radius,), 'capsule end'),
            _primitive('sphere', _add(center, offset), _identity_rotation(), (radius,), 'capsule end'),
        ], extents

    if longest_to_mid >= settings['cylinder_ratio'] and round_section:
        radius = _robust_radius(points, center, long_axis, settings)
        rotation = _right_handed([mid_axis, short_axis, long_axis])
        return [_primitive('cylinder', center, rotation, (radius, long_extent), 'elongated round section', axis=long_axis)], extents

    return [_primitive('mesh', [0.0, 0.0, 0.0], _identity_rotation(), (), 'visual mesh fallback')], extents


def _robust_radius(points, center, axis, settings):
    binned_radius = _binned_body_radius(points, center, axis, settings)
    if binned_radius is not None:
        return binned_radius
    return _global_radial_percentile(points, center, axis, settings)


def _binned_body_radius(points, center, axis, settings):
    normalized_axis = _normalize(axis)
    axial_values = [_dot(_sub(point, center), normalized_axis) for point in points]
    trim = min(40.0, max(0.0, float(settings.get('radius_axial_trim_percent', 15.0))))
    lower = _percentile(axial_values, trim)
    upper = _percentile(axial_values, 100.0 - trim)
    if upper <= lower:
        return None

    bin_count = max(3, int(settings.get('radius_bins', 9)))
    bins = [[] for _i in range(bin_count)]
    min_points = max(4, int(math.ceil(len(points) * float(settings.get('radius_bin_min_fraction', 0.02)))))
    for point, axial in zip(points, axial_values):
        if axial < lower or axial > upper:
            continue
        position = (axial - lower) / max(upper - lower, 1e-12)
        index = min(bin_count - 1, max(0, int(position * bin_count)))
        projected = _project_point_to_axis(point, center, normalized_axis)
        delta = _sub(point, projected)
        bins[index].append(math.sqrt(_dot(delta, delta)))

    bin_radii = []
    percentile = min(100.0, max(50.0, float(settings.get('radius_percentile', 92.0))))
    for distances in bins:
        if len(distances) >= min_points:
            bin_radii.append(_percentile(distances, percentile))
    if len(bin_radii) < 2:
        return None

    selected_percentile = min(100.0, max(0.0, float(settings.get('radius_bin_select_percentile', 50.0))))
    padding_m = settings['padding_mm'] * 0.001
    return max(_percentile(bin_radii, selected_percentile) + padding_m, 1e-9)


def _global_radial_percentile(points, center, axis, settings):
    distances = []
    normalized_axis = _normalize(axis)
    for point in points:
        projected = _project_point_to_axis(point, center, normalized_axis)
        delta = _sub(point, projected)
        distances.append(math.sqrt(_dot(delta, delta)))
    percentile = min(100.0, max(50.0, float(settings.get('radius_percentile', 92.0))))
    padding_m = settings['padding_mm'] * 0.001
    return max(_percentile(distances, percentile) + padding_m, 1e-9)


def _principal_frame(points, trim_percent, padding_m):
    mean = _mean(points)
    centered = [_sub(point, mean) for point in points]
    covariance = _covariance(centered)
    eigenvalues, eigenvectors = _jacobi_eigen(covariance)
    order = sorted(range(3), key=lambda i: eigenvalues[i], reverse=True)
    axes = _right_handed([eigenvectors[i] for i in order])
    projected = [[_dot(point, axis) for axis in axes] for point in centered]

    trim = min(20.0, max(0.0, float(trim_percent)))
    lower = [_percentile([point[i] for point in projected], trim) for i in range(3)]
    upper = [_percentile([point[i] for point in projected], 100.0 - trim) for i in range(3)]
    center_pca = [(lower[i] + upper[i]) * 0.5 for i in range(3)]
    extents = [max(upper[i] - lower[i] + 2.0 * padding_m, 1e-9) for i in range(3)]
    center = _add(mean, _linear_combination(axes, center_pca))
    return center, axes, extents


def _jacobi_eigen(matrix):
    a = [list(row) for row in matrix]
    v = _identity_rotation()
    for _iteration in range(32):
        p, q = 0, 1
        max_value = abs(a[p][q])
        for i in range(3):
            for j in range(i + 1, 3):
                if abs(a[i][j]) > max_value:
                    max_value = abs(a[i][j])
                    p, q = i, j
        if max_value < 1e-12:
            break

        if abs(a[p][p] - a[q][q]) < 1e-12:
            angle = math.pi / 4.0
        else:
            angle = 0.5 * math.atan2(2.0 * a[p][q], a[q][q] - a[p][p])
        c = math.cos(angle)
        s = math.sin(angle)

        for k in range(3):
            apk, aqk = a[p][k], a[q][k]
            a[p][k] = c * apk - s * aqk
            a[q][k] = s * apk + c * aqk
        for k in range(3):
            akp, akq = a[k][p], a[k][q]
            a[k][p] = c * akp - s * akq
            a[k][q] = s * akp + c * akq
        for k in range(3):
            vkp, vkq = v[k][p], v[k][q]
            v[k][p] = c * vkp - s * vkq
            v[k][q] = s * vkp + c * vkq

    values = [a[i][i] for i in range(3)]
    vectors = [[v[row][col] for row in range(3)] for col in range(3)]
    return values, [_normalize(vector) for vector in vectors]


def _primitive(kind, center, rotation, size, reason, **metadata):
    primitive = {
        'type': kind,
        'center': center,
        'rotation': rotation,
        'size': size,
        'reason': reason,
    }
    primitive.update(metadata)
    return primitive


def _smooth_capsule_axes_by_chain(links_dict, joints_dict, settings):
    capsule_by_link = {}
    for link_name, link in links_dict.items():
        group = _capsule_group_for_link(link)
        if group is not None:
            capsule_by_link[link_name] = group

    graph = {}
    for joint in (joints_dict or {}).values():
        parent = joint.get('parent')
        child = joint.get('child')
        if parent in capsule_by_link and child in capsule_by_link:
            graph.setdefault(parent, set()).add(child)
            graph.setdefault(child, set()).add(parent)

    visited = set()
    group_index = 1
    for start in capsule_by_link:
        if start in visited:
            continue
        stack = [start]
        component = []
        visited.add(start)
        while stack:
            current = stack.pop()
            component.append(current)
            for neighbor in graph.get(current, set()):
                if neighbor not in visited:
                    visited.add(neighbor)
                    stack.append(neighbor)
        for group in _axis_similarity_groups(component, capsule_by_link, settings):
            if len(group) < settings['axis_smoothing_min_group']:
                for link_name in group:
                    capsule_by_link[link_name]['cylinder']['note'] = 'not smoothed: group too small'
                continue
            _apply_capsule_axis_smoothing(group, capsule_by_link, 'chain_{}'.format(group_index))
            group_index += 1


def _smooth_cylinder_axes_by_chain(links_dict, joints_dict, settings):
    _smooth_capsule_axes_by_chain(links_dict, joints_dict, settings)


def _capsule_group_for_link(link):
    primitives = link.get('collision_primitives') or []
    cylinders = [primitive for primitive in primitives if primitive.get('type') == 'cylinder']
    if len(cylinders) != 1:
        for primitive in cylinders:
            primitive['note'] = 'not smoothed: multiple cylinders in link'
        return None

    cylinder = cylinders[0]
    spheres = [primitive for primitive in primitives if primitive.get('type') == 'sphere']
    if len(spheres) > 2:
        cylinder['note'] = 'not smoothed: more than two spheres in link'
        return None
    spheres.sort(key=lambda primitive: _primitive_distance_to_axis(primitive, cylinder))
    return {
        'cylinder': cylinder,
        'spheres': spheres[:2],
        'link': link,
    }


def _axis_similarity_groups(component, capsule_by_link, settings):
    threshold = math.cos(math.radians(settings['axis_smoothing_angle_deg']))
    groups = []
    for link_name in component:
        axis = _capsule_axis_base(capsule_by_link[link_name])
        placed = False
        for group in groups:
            reference = _average_axis(group, capsule_by_link)
            if abs(_dot(_normalize(axis), reference)) >= threshold:
                group.append(link_name)
                placed = True
                break
        if not placed:
            groups.append([link_name])
    return groups


def _apply_capsule_axis_smoothing(group, capsule_by_link, group_name):
    average = _average_axis(group, capsule_by_link)
    line_point = _common_centerline_point(group, capsule_by_link, average)
    for link_name in group:
        capsule = capsule_by_link[link_name]
        link = capsule.get('link', {})
        primitive = capsule['cylinder']
        axis = _capsule_axis_base(capsule)
        if _dot(axis, average) < 0.0:
            average_for_base = [-value for value in average]
        else:
            average_for_base = average
        average_for_link = _base_axis_to_link(link, average_for_base)
        rotation = _rotation_columns_from_rpy(primitive.get('rpy', [0.0, 0.0, 0.0]))
        smoothed_rotation = _rotation_with_z_axis(rotation, average_for_link)
        primitive['rpy'] = _round_vector(_matrix_to_rpy(_transform_from_center_rotation([0.0, 0.0, 0.0], smoothed_rotation)))
        primitive['axis'] = _round_vector(average_for_link)
        old_center_base = _link_point_to_base(link, primitive.get('xyz', [0.0, 0.0, 0.0]))
        new_center_base = _project_point_to_axis(old_center_base, line_point, average_for_base)
        center_shift_base = _sub(new_center_base, old_center_base)
        primitive['xyz'] = _round_vector(_base_point_to_link(link, new_center_base))
        primitive['smoothed_axis'] = _vector_text(average_for_base)
        primitive['smoothing_group'] = group_name
        primitive['note'] = 'axis and centerline smoothed in base frame'
        _project_capsule_spheres_to_axis(capsule, average_for_base, group_name, center_shift_base)


def _common_centerline_point(group, capsule_by_link, axis):
    normalized_axis = _normalize(axis)
    lateral_sum = [0.0, 0.0, 0.0]
    for link_name in group:
        capsule = capsule_by_link[link_name]
        center = _link_point_to_base(capsule.get('link', {}), capsule['cylinder'].get('xyz', [0.0, 0.0, 0.0]))
        axial = [normalized_axis[i] * _dot(center, normalized_axis) for i in range(3)]
        lateral_sum = _add(lateral_sum, _sub(center, axial))
    count = float(max(len(group), 1))
    return [value / count for value in lateral_sum]


def _project_capsule_spheres_to_axis(capsule, axis, group_name, center_shift_base=None):
    link = capsule.get('link', {})
    cylinder = capsule['cylinder']
    center = _link_point_to_base(link, cylinder.get('xyz', [0.0, 0.0, 0.0]))
    normalized_axis = _normalize(axis)
    for sphere in capsule.get('spheres', []):
        point = _link_point_to_base(link, sphere.get('xyz', [0.0, 0.0, 0.0]))
        if center_shift_base is not None:
            point = _add(point, center_shift_base)
        sphere['xyz'] = _round_vector(_project_point_to_axis(point, center, normalized_axis))
        sphere['xyz'] = _round_vector(_base_point_to_link(link, sphere['xyz']))
        sphere['smoothing_group'] = group_name
        sphere['smoothed_axis'] = _vector_text(normalized_axis)
        sphere['note'] = 'sphere center projected to smoothed base-frame capsule centerline'


def _capsule_axis_base(capsule):
    return _link_axis_to_base(capsule.get('link', {}), capsule['cylinder'].get('axis', [0.0, 0.0, 1.0]))


def _link_point_to_base(link, point_m):
    frame = _link_frame_cm(link)
    return _cm_to_m_vector(_matrix_transform_point(frame, _m_to_cm_vector(point_m)))


def _base_point_to_link(link, point_m):
    frame = _matrix_inverse_rigid(_link_frame_cm(link))
    return _cm_to_m_vector(_matrix_transform_point(frame, _m_to_cm_vector(point_m)))


def _link_axis_to_base(link, axis):
    return _normalize(_matrix_transform_vector(_link_frame_cm(link), axis))


def _base_axis_to_link(link, axis):
    frame = _matrix_inverse_rigid(_link_frame_cm(link))
    return _normalize(_matrix_transform_vector(frame, axis))


def _link_frame_cm(link):
    return link.get('link_frame_transform_cm') or _identity_transform()


def _identity_transform():
    return [
        1.0, 0.0, 0.0, 0.0,
        0.0, 1.0, 0.0, 0.0,
        0.0, 0.0, 1.0, 0.0,
        0.0, 0.0, 0.0, 1.0,
    ]


def _matrix_inverse_rigid(matrix):
    result = _identity_transform()
    for row in range(3):
        for col in range(3):
            result[row * 4 + col] = matrix[col * 4 + row]
    translation = [matrix[3], matrix[7], matrix[11]]
    result[3] = -sum(result[0 * 4 + col] * translation[col] for col in range(3))
    result[7] = -sum(result[1 * 4 + col] * translation[col] for col in range(3))
    result[11] = -sum(result[2 * 4 + col] * translation[col] for col in range(3))
    return result


def _matrix_transform_point(matrix, point):
    return [
        matrix[row * 4 + 0] * point[0] +
        matrix[row * 4 + 1] * point[1] +
        matrix[row * 4 + 2] * point[2] +
        matrix[row * 4 + 3]
        for row in range(3)
    ]


def _matrix_transform_vector(matrix, vector):
    return [
        matrix[row * 4 + 0] * vector[0] +
        matrix[row * 4 + 1] * vector[1] +
        matrix[row * 4 + 2] * vector[2]
        for row in range(3)
    ]


def _m_to_cm_vector(vector):
    return [value * 100.0 for value in vector]


def _cm_to_m_vector(vector):
    return [value / 100.0 for value in vector]


def _primitive_distance_to_axis(primitive, cylinder):
    point = primitive.get('xyz', [0.0, 0.0, 0.0])
    center = cylinder.get('xyz', [0.0, 0.0, 0.0])
    axis = _normalize(cylinder.get('axis', [0.0, 0.0, 1.0]))
    projected = _project_point_to_axis(point, center, axis)
    return math.sqrt(_dot(_sub(point, projected), _sub(point, projected)))


def _project_point_to_axis(point, center, axis):
    offset = _sub(point, center)
    distance = _dot(offset, axis)
    return _add(center, [axis[i] * distance for i in range(3)])


def _average_axis(group, capsule_by_link):
    total = [0.0, 0.0, 0.0]
    for index, link_name in enumerate(group):
        axis = _capsule_axis_base(capsule_by_link[link_name])
        if index > 0 and _dot(total, axis) < 0.0:
            axis = [-value for value in axis]
        total = _add(total, axis)
    return _normalize(total)


def _rotation_columns_from_rpy(rpy):
    transform = _transform_from_xyz_rpy([0.0, 0.0, 0.0], rpy)
    return [_matrix_axis(transform, index) for index in range(3)]


def _rotation_with_z_axis(rotation, z_axis):
    z = _normalize(z_axis)
    x = rotation[0]
    x = _sub(x, [z[i] * _dot(x, z) for i in range(3)])
    if _dot(x, x) < 1e-12:
        x = _perpendicular_axis(z)
    x = _normalize(x)
    y = _normalize(_cross(z, x))
    x = _normalize(_cross(y, z))
    return _right_handed([x, y, z])


def _perpendicular_axis(axis):
    if abs(axis[0]) < 0.8:
        reference = [1.0, 0.0, 0.0]
    else:
        reference = [0.0, 1.0, 0.0]
    return _normalize(_cross(axis, reference))


def _debug_row(link_name, mesh_filename, index, primitive, point_count, settings, extents):
    return {
        'link': link_name,
        'source_mesh': mesh_filename,
        'primitive_index': index,
        'primitive_type': primitive['type'],
        'reason': primitive.get('reason', ''),
        'point_count': point_count,
        'trim_percent': settings['trim_percent'],
        'padding_mm': settings['padding_mm'],
        'trimmed_extents_m': _vector_text(extents),
        'primitive_size_m': _size_text(primitive),
        'origin_xyz': _vector_text(primitive['xyz']),
        'origin_rpy': _vector_text(primitive['rpy']),
        'raw_axis': _vector_text(primitive.get('raw_axis', [0.0, 0.0, 0.0])),
        'smoothed_axis': primitive.get('smoothed_axis', ''),
        'smoothing_group': primitive.get('smoothing_group', ''),
        'note': primitive.get('note', ''),
    }


def _size_text(primitive):
    if primitive['type'] == 'cylinder':
        return 'radius={} length={}'.format(_format_float(primitive['size'][0]), _format_float(primitive['size'][1]))
    if primitive['type'] == 'sphere':
        return 'radius={}'.format(_format_float(primitive['size'][0]))
    if primitive['type'] == 'mesh':
        return primitive.get('filename', '')
    return ''


def _transform_from_xyz_rpy(xyz, rpy):
    roll, pitch, yaw = [float(value) for value in rpy]
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rotation = [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ]
    columns = [[rotation[row][col] for row in range(3)] for col in range(3)]
    return _transform_from_center_rotation(xyz, columns)


def _transform_from_center_rotation(center, rotation):
    return [
        rotation[0][0], rotation[1][0], rotation[2][0], center[0],
        rotation[0][1], rotation[1][1], rotation[2][1], center[1],
        rotation[0][2], rotation[1][2], rotation[2][2], center[2],
        0.0, 0.0, 0.0, 1.0,
    ]


def _transform_multiply(a, b):
    result = [0.0] * 16
    for row in range(4):
        for col in range(4):
            result[row * 4 + col] = sum(a[row * 4 + k] * b[k * 4 + col] for k in range(4))
    return result


def _matrix_translation(matrix):
    return [matrix[3], matrix[7], matrix[11]]


def _matrix_axis(matrix, index):
    return [matrix[row * 4 + index] for row in range(3)]


def _matrix_to_rpy(matrix):
    r00, r01, r02 = matrix[0], matrix[1], matrix[2]
    r10, r11, r12 = matrix[4], matrix[5], matrix[6]
    r20, r21, r22 = matrix[8], matrix[9], matrix[10]
    sy = math.sqrt(r00 * r00 + r10 * r10)
    if sy > 1e-9:
        return [math.atan2(r21, r22), math.atan2(-r20, sy), math.atan2(r10, r00)]
    return [math.atan2(-r12, r11), math.atan2(-r20, sy), 0.0]


def _identity_rotation():
    return [
        [1.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
        [0.0, 0.0, 1.0],
    ]


def _right_handed(columns):
    x = _normalize(columns[0])
    y = _normalize(columns[1])
    z = _normalize(columns[2])
    if _dot(_cross(x, y), z) < 0.0:
        z = [-value for value in z]
    return [x, y, z]


def _mean(points):
    count = float(len(points))
    return [sum(point[i] for point in points) / count for i in range(3)]


def _covariance(points):
    denom = max(float(len(points) - 1), 1.0)
    return [
        [sum(point[i] * point[j] for point in points) / denom for j in range(3)]
        for i in range(3)
    ]


def _percentile(values, percent):
    ordered = sorted(values)
    if not ordered:
        return 0.0
    position = (len(ordered) - 1) * percent / 100.0
    lower = int(math.floor(position))
    upper = int(math.ceil(position))
    if lower == upper:
        return ordered[lower]
    fraction = position - lower
    return ordered[lower] * (1.0 - fraction) + ordered[upper] * fraction


def _linear_combination(axes, values):
    return [
        sum(axes[col][row] * values[col] for col in range(3))
        for row in range(3)
    ]


def _dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def _cross(a, b):
    return [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]


def _normalize(vector):
    length = math.sqrt(max(_dot(vector, vector), 0.0))
    if length < 1e-12:
        return [1.0, 0.0, 0.0]
    return [value / length for value in vector]


def _add(a, b):
    return [a[i] + b[i] for i in range(3)]


def _sub(a, b):
    return [a[i] - b[i] for i in range(3)]


def _round_value(value):
    if abs(value) < 5e-12:
        value = 0.0
    return round(float(value), 9)


def _round_vector(values):
    return [_round_value(value) for value in values]


def _format_float(value):
    return '{:.9g}'.format(_round_value(value))


def _vector_text(values):
    return ' '.join(_format_float(value) for value in values)
