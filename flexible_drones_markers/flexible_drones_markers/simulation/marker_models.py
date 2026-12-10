# Copyright 2026 Christopher Newport University
# Capable Humanitarian Robotics and Intelligent Systems Lab (CHRISLAB)
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Create textured SDF marker models from a data-driven scene description."""

from __future__ import annotations

from pathlib import Path
import re
from typing import Any
import xml.etree.ElementTree as ET

import yaml


SUPPORTED_TYPES = {'aruco', 'apriltag'}
_MODEL_NAME_PATTERN = re.compile(r'^[A-Za-z][A-Za-z0-9_-]*$')


def load_marker_scene(path: str | Path) -> list[dict[str, Any]]:
    """Load, merge, and validate marker records from a YAML scene file."""
    with Path(path).open(encoding='utf-8') as stream:
        document = yaml.safe_load(stream) or {}
    if not isinstance(document, dict):
        raise ValueError('Marker scene must be a YAML mapping.')
    defaults = document.get('defaults', {})
    records = document.get('markers', [])
    if not isinstance(defaults, dict):
        raise ValueError('"defaults" must be a mapping.')
    if not isinstance(records, list):
        raise ValueError('"markers" must be a list.')

    markers = []
    names = set()
    for index, record in enumerate(records):
        if not isinstance(record, dict):
            raise ValueError(f'Marker {index} must be a mapping.')
        marker = {**defaults, **record}
        _validate_marker(marker, index)
        if marker['name'] in names:
            raise ValueError(f'Duplicate marker name "{marker["name"]}".')
        names.add(marker['name'])
        if marker.get('enabled', True):
            markers.append(marker)
    return markers


def _validate_marker(marker: dict[str, Any], index: int) -> None:
    """Validate one merged marker record and normalize numeric values."""
    required = ('name', 'id', 'dictionary', 'size', 'pose')
    missing = [key for key in required if key not in marker]
    if missing:
        raise ValueError(f'Marker {index} is missing: {", ".join(missing)}.')

    name = str(marker['name'])
    if not _MODEL_NAME_PATTERN.fullmatch(name):
        raise ValueError(
            f'Marker name "{name}" must start with a letter and contain only '
            'letters, numbers, underscores, or hyphens.'
        )
    marker['name'] = name
    marker_type = str(marker.get('type', 'aruco')).lower()
    if marker_type not in SUPPORTED_TYPES:
        raise ValueError(
            f'Marker "{name}" has unsupported type "{marker_type}"; '
            f'expected one of {sorted(SUPPORTED_TYPES)}.'
        )
    marker['type'] = marker_type
    marker['id'] = int(marker['id'])
    if marker['id'] < 0:
        raise ValueError(f'Marker "{name}" id must be non-negative.')
    marker['dictionary'] = str(marker['dictionary'])
    marker['size'] = float(marker['size'])
    marker['pixels'] = int(marker.get('pixels', 512))
    marker['border_bits'] = int(marker.get('border_bits', 1))
    marker['backing_size'] = float(marker.get('backing_size', marker['size'] * 1.2))
    marker['backing_thickness'] = float(marker.get('backing_thickness', 0.005))
    if marker['size'] <= 0.0 or marker['backing_size'] < marker['size']:
        raise ValueError(
            f'Marker "{name}" requires size > 0 and backing_size >= size.'
        )
    if marker['pixels'] <= 0 or marker['border_bits'] <= 0:
        raise ValueError(f'Marker "{name}" pixels and border_bits must be positive.')
    if marker['backing_thickness'] <= 0.0:
        raise ValueError(f'Marker "{name}" backing_thickness must be positive.')
    pose = marker['pose']
    if not isinstance(pose, list) or len(pose) != 6:
        raise ValueError(
            f'Marker "{name}" pose must be [x, y, z, roll, pitch, yaw].'
        )
    marker['pose'] = [float(value) for value in pose]


def render_marker_image(marker: dict[str, Any], output_path: str | Path) -> Path:
    """Render an ArUco or AprilTag dictionary entry as a lossless PNG."""
    try:
        import cv2
    except ImportError as exc:
        if exc.name != 'cv2':
            raise RuntimeError(
                'OpenCV failed to import. This usually means cv2 is installed '
                'but is incompatible with the active Python or NumPy '
                f'environment. Original error: {exc}'
            ) from exc
        raise RuntimeError(
            'OpenCV with the aruco module is required (install python3-opencv).'
        ) from exc
    aruco = getattr(cv2, 'aruco', None)
    dictionary_id = getattr(aruco, marker['dictionary'], None) if aruco else None
    if dictionary_id is None:
        raise ValueError(
            f'OpenCV does not provide dictionary "{marker["dictionary"]}".'
        )
    dictionary = aruco.getPredefinedDictionary(dictionary_id)
    marker_id = marker['id']
    if marker_id >= dictionary.bytesList.shape[0]:
        raise ValueError(
            f'Marker "{marker["name"]}" id {marker_id} is outside '
            f'{marker["dictionary"]} (0-{dictionary.bytesList.shape[0] - 1}).'
        )
    if hasattr(aruco, 'generateImageMarker'):
        image = aruco.generateImageMarker(
            dictionary, marker_id, marker['pixels'], borderBits=marker['border_bits']
        )
    else:
        image = aruco.drawMarker(
            dictionary, marker_id, marker['pixels'], borderBits=marker['border_bits']
        )
    if getattr(image, 'ndim', 0) == 2:
        image = cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)
    path = Path(output_path).resolve()
    path.parent.mkdir(parents=True, exist_ok=True)
    if not cv2.imwrite(str(path), image):
        raise RuntimeError(f'Failed to write marker texture to {path}.')
    return path


def _write_marker_mesh(
    marker: dict[str, Any], texture_path: str | Path, output_path: str | Path
) -> Path:
    """Write a textured quad mesh with explicit UVs for Gazebo rendering."""
    half_size = marker['size'] / 2.0
    ns = 'http://www.collada.org/2005/11/COLLADASchema'
    collada = ET.Element('COLLADA', {
        'xmlns': ns,
        'version': '1.4.1',
    })
    asset = ET.SubElement(collada, 'asset')
    ET.SubElement(asset, 'unit', {'name': 'meter', 'meter': '1'})
    ET.SubElement(asset, 'up_axis').text = 'Z_UP'

    images = ET.SubElement(collada, 'library_images')
    image = ET.SubElement(images, 'image', {'id': 'marker_image'})
    ET.SubElement(image, 'init_from').text = Path(texture_path).resolve().as_uri()

    effects = ET.SubElement(collada, 'library_effects')
    effect = ET.SubElement(effects, 'effect', {'id': 'marker_effect'})
    profile = ET.SubElement(effect, 'profile_COMMON')
    surface_param = ET.SubElement(profile, 'newparam', {'sid': 'marker_surface'})
    surface = ET.SubElement(surface_param, 'surface', {'type': '2D'})
    ET.SubElement(surface, 'init_from').text = 'marker_image'
    sampler_param = ET.SubElement(profile, 'newparam', {'sid': 'marker_sampler'})
    sampler = ET.SubElement(sampler_param, 'sampler2D')
    ET.SubElement(sampler, 'source').text = 'marker_surface'
    technique = ET.SubElement(profile, 'technique', {'sid': 'common'})
    lambert = ET.SubElement(technique, 'lambert')
    diffuse = ET.SubElement(lambert, 'diffuse')
    ET.SubElement(diffuse, 'texture', {
        'texture': 'marker_sampler',
        'texcoord': 'UVMap',
    })

    materials = ET.SubElement(collada, 'library_materials')
    material = ET.SubElement(materials, 'material', {
        'id': 'marker_material',
        'name': 'marker_material',
    })
    ET.SubElement(material, 'instance_effect', {'url': '#marker_effect'})

    geometries = ET.SubElement(collada, 'library_geometries')
    geometry = ET.SubElement(geometries, 'geometry', {
        'id': 'marker_geometry',
        'name': 'marker_geometry',
    })
    mesh = ET.SubElement(geometry, 'mesh')

    positions = ET.SubElement(mesh, 'source', {'id': 'marker_positions'})
    ET.SubElement(positions, 'float_array', {
        'id': 'marker_positions_array',
        'count': '12',
    }).text = (
        f'{-half_size:.9g} {-half_size:.9g} 0 '
        f'{half_size:.9g} {-half_size:.9g} 0 '
        f'{half_size:.9g} {half_size:.9g} 0 '
        f'{-half_size:.9g} {half_size:.9g} 0'
    )
    position_common = ET.SubElement(positions, 'technique_common')
    position_accessor = ET.SubElement(position_common, 'accessor', {
        'source': '#marker_positions_array',
        'count': '4',
        'stride': '3',
    })
    for name in ('X', 'Y', 'Z'):
        ET.SubElement(position_accessor, 'param', {'name': name, 'type': 'float'})

    normals = ET.SubElement(mesh, 'source', {'id': 'marker_normals'})
    ET.SubElement(normals, 'float_array', {
        'id': 'marker_normals_array',
        'count': '3',
    }).text = '0 0 1'
    normal_common = ET.SubElement(normals, 'technique_common')
    normal_accessor = ET.SubElement(normal_common, 'accessor', {
        'source': '#marker_normals_array',
        'count': '1',
        'stride': '3',
    })
    for name in ('X', 'Y', 'Z'):
        ET.SubElement(normal_accessor, 'param', {'name': name, 'type': 'float'})

    uvs = ET.SubElement(mesh, 'source', {'id': 'marker_uvs'})
    ET.SubElement(uvs, 'float_array', {
        'id': 'marker_uvs_array',
        'count': '8',
    }).text = '0 0 1 0 1 1 0 1'
    uv_common = ET.SubElement(uvs, 'technique_common')
    uv_accessor = ET.SubElement(uv_common, 'accessor', {
        'source': '#marker_uvs_array',
        'count': '4',
        'stride': '2',
    })
    for name in ('S', 'T'):
        ET.SubElement(uv_accessor, 'param', {'name': name, 'type': 'float'})

    vertices = ET.SubElement(mesh, 'vertices', {'id': 'marker_vertices'})
    ET.SubElement(vertices, 'input', {
        'semantic': 'POSITION',
        'source': '#marker_positions',
    })
    triangles = ET.SubElement(mesh, 'triangles', {
        'material': 'marker_material',
        'count': '2',
    })
    ET.SubElement(triangles, 'input', {
        'semantic': 'VERTEX',
        'source': '#marker_vertices',
        'offset': '0',
    })
    ET.SubElement(triangles, 'input', {
        'semantic': 'NORMAL',
        'source': '#marker_normals',
        'offset': '1',
    })
    ET.SubElement(triangles, 'input', {
        'semantic': 'TEXCOORD',
        'source': '#marker_uvs',
        'offset': '2',
        'set': '0',
    })
    ET.SubElement(triangles, 'p').text = '0 0 0 1 0 1 2 0 2 0 0 0 2 0 2 3 0 3'

    scenes = ET.SubElement(collada, 'library_visual_scenes')
    scene = ET.SubElement(scenes, 'visual_scene', {'id': 'Scene'})
    node = ET.SubElement(scene, 'node', {'id': 'marker_node'})
    instance = ET.SubElement(node, 'instance_geometry', {'url': '#marker_geometry'})
    bind_material = ET.SubElement(instance, 'bind_material')
    common = ET.SubElement(bind_material, 'technique_common')
    instance_material = ET.SubElement(common, 'instance_material', {
        'symbol': 'marker_material',
        'target': '#marker_material',
    })
    ET.SubElement(instance_material, 'bind_vertex_input', {
        'semantic': 'UVMap',
        'input_semantic': 'TEXCOORD',
        'input_set': '0',
    })
    root_scene = ET.SubElement(collada, 'scene')
    ET.SubElement(root_scene, 'instance_visual_scene', {'url': '#Scene'})

    ET.indent(collada, space='  ')
    path = Path(output_path).resolve()
    path.parent.mkdir(parents=True, exist_ok=True)
    ET.ElementTree(collada).write(path, encoding='utf-8', xml_declaration=True)
    return path


def write_marker_sdf(
    marker: dict[str, Any], texture_path: str | Path, output_path: str | Path
) -> Path:
    """Write a static Gazebo Ionic SDF model with a PBR marker texture."""
    sdf = ET.Element('sdf', {'version': '1.10'})
    model = ET.SubElement(sdf, 'model', {'name': marker['name']})
    ET.SubElement(model, 'static').text = 'true'
    link = ET.SubElement(model, 'link', {'name': 'marker_link'})

    backing = ET.SubElement(link, 'visual', {'name': 'backing'})
    backing_pose = ET.SubElement(backing, 'pose')
    backing_pose.text = f'0 0 {-marker["backing_thickness"] / 2.0:.9g} 0 0 0'
    backing_box = ET.SubElement(ET.SubElement(backing, 'geometry'), 'box')
    backing_size = (
        f'{marker["backing_size"]:.9g} {marker["backing_size"]:.9g} '
        f'{marker["backing_thickness"]:.9g}'
    )
    ET.SubElement(backing_box, 'size').text = backing_size
    backing_material = ET.SubElement(backing, 'material')
    ET.SubElement(backing_material, 'ambient').text = '1 1 1 1'
    ET.SubElement(backing_material, 'diffuse').text = '1 1 1 1'
    collision = ET.SubElement(link, 'collision', {'name': 'backing_collision'})
    ET.SubElement(collision, 'pose').text = backing_pose.text
    collision_box = ET.SubElement(ET.SubElement(collision, 'geometry'), 'box')
    ET.SubElement(collision_box, 'size').text = backing_size

    path = Path(output_path).resolve()
    marker_mesh = _write_marker_mesh(
        marker, texture_path, path.with_name(f'{marker["name"]}_face.dae')
    )

    face = ET.SubElement(link, 'visual', {'name': 'marker_face'})
    ET.SubElement(face, 'pose').text = '0 0 0.00001 0 0 0'
    mesh = ET.SubElement(ET.SubElement(face, 'geometry'), 'mesh')
    ET.SubElement(mesh, 'uri').text = marker_mesh.as_uri()

    ET.indent(sdf, space='  ')
    path.parent.mkdir(parents=True, exist_ok=True)
    ET.ElementTree(sdf).write(path, encoding='utf-8', xml_declaration=True)
    return path
