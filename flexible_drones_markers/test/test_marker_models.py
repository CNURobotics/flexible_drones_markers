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

"""Tests for data-driven Gazebo marker model generation."""

import sys
import xml.etree.ElementTree as ET

from flexible_drones_markers.simulation.marker_models import (
    load_marker_scene,
    render_marker_image,
    write_marker_sdf,
)
import pytest
import yaml


def _write_scene(tmp_path, document):
    path = tmp_path / 'markers.yaml'
    path.write_text(yaml.safe_dump(document), encoding='utf-8')
    return path


def test_load_scene_merges_defaults_and_skips_disabled(tmp_path):
    """Apply shared rendering data and ignore disabled records."""
    path = _write_scene(tmp_path, {
        'defaults': {
            'type': 'aruco', 'dictionary': 'DICT_4X4_50', 'size': 0.2,
        },
        'markers': [
            {'name': 'marker_a', 'id': 3, 'pose': [1, 2, 3, 0, 0, 1.57]},
            {
                'name': 'marker_b', 'id': 4, 'pose': [0, 0, 0, 0, 0, 0],
                'enabled': False,
            },
        ],
    })
    markers = load_marker_scene(path)
    assert len(markers) == 1
    assert markers[0]['name'] == 'marker_a'
    assert markers[0]['dictionary'] == 'DICT_4X4_50'
    assert markers[0]['pose'] == [1.0, 2.0, 3.0, 0.0, 0.0, 1.57]


@pytest.mark.parametrize('name', ['has a space', '1_starts_with_number', '../path'])
def test_load_scene_rejects_invalid_model_names(tmp_path, name):
    """Prevent names that cannot safely identify Gazebo and TF entities."""
    path = _write_scene(tmp_path, {
        'defaults': {'dictionary': 'DICT_4X4_50', 'size': 0.2},
        'markers': [{'name': name, 'id': 0, 'pose': [0, 0, 0, 0, 0, 0]}],
    })
    with pytest.raises(ValueError, match='Marker name'):
        load_marker_scene(path)


def test_write_sdf_uses_exact_marker_size_and_texture_uri(tmp_path):
    """Keep detector marker length independent of the larger backing plate."""
    marker = {
        'name': 'marker_a', 'size': 0.2, 'backing_size': 0.24,
        'backing_thickness': 0.005,
    }
    texture = tmp_path / 'marker.png'
    texture.touch()
    sdf_path = write_marker_sdf(marker, texture, tmp_path / 'marker.sdf')
    root = ET.parse(sdf_path).getroot()
    mesh_uri = root.findtext('.//visual[@name="marker_face"]/geometry/mesh/uri')
    assert mesh_uri == (tmp_path / 'marker_a_face.dae').resolve().as_uri()
    assert root.findtext('.//visual[@name="backing"]/geometry/box/size') == (
        '0.24 0.24 0.005'
    )

    mesh_root = ET.parse(tmp_path / 'marker_a_face.dae').getroot()
    ns = {'c': 'http://www.collada.org/2005/11/COLLADASchema'}
    assert mesh_root.findtext(
        './/c:image/c:init_from', namespaces=ns
    ) == texture.resolve().as_uri()
    assert mesh_root.findtext(
        './/c:source[@id="marker_positions"]/c:float_array', namespaces=ns
    ) == '-0.1 -0.1 0 0.1 -0.1 0 0.1 0.1 0 -0.1 0.1 0'
    assert mesh_root.findtext(
        './/c:source[@id="marker_uvs"]/c:float_array', namespaces=ns
    ) == '0 0 1 0 1 1 0 1'


def test_render_marker_image_reports_nested_opencv_import_error(monkeypatch, tmp_path):
    """Preserve dependency ABI errors raised while cv2 imports."""
    real_import = __import__

    def fake_import(name, *args, **kwargs):
        if name == 'cv2':
            raise ImportError(
                'numpy.core.multiarray failed to import',
                name='numpy.core.multiarray',
            )
        return real_import(name, *args, **kwargs)

    marker = {
        'name': 'marker_a', 'dictionary': 'DICT_4X4_50', 'id': 0,
        'pixels': 16, 'border_bits': 1,
    }
    monkeypatch.setattr('builtins.__import__', fake_import)

    with pytest.raises(RuntimeError, match='OpenCV failed to import') as excinfo:
        render_marker_image(marker, tmp_path / 'marker.png')

    assert 'numpy.core.multiarray failed to import' in str(excinfo.value)


def test_render_marker_image_writes_color_texture(monkeypatch, tmp_path):
    """Write RGB-compatible marker textures for Gazebo materials."""

    class FakeBytesList:
        shape = (2,)

    class FakeDictionary:
        bytesList = FakeBytesList()

    class FakeImage:

        def __init__(self, ndim):
            self.ndim = ndim

    class FakeAruco:
        DICT_4X4_50 = 10

        def getPredefinedDictionary(self, dictionary_id):
            assert dictionary_id == self.DICT_4X4_50
            return FakeDictionary()

        def generateImageMarker(self, dictionary, marker_id, pixels, borderBits):
            assert dictionary is not None
            assert marker_id == 1
            assert pixels == 16
            assert borderBits == 1
            return FakeImage(ndim=2)

    class FakeCv2:
        COLOR_GRAY2BGR = 20

        def __init__(self):
            self.aruco = FakeAruco()
            self.written_image = None

        def cvtColor(self, image, conversion):
            assert image.ndim == 2
            assert conversion == self.COLOR_GRAY2BGR
            return FakeImage(ndim=3)

        def imwrite(self, path, image):
            self.written_image = image
            return path.endswith('marker.png')

    fake_cv2 = FakeCv2()
    monkeypatch.setitem(sys.modules, 'cv2', fake_cv2)

    marker = {
        'name': 'marker_a', 'dictionary': 'DICT_4X4_50', 'id': 1,
        'pixels': 16, 'border_bits': 1,
    }

    render_marker_image(marker, tmp_path / 'marker.png')

    assert fake_cv2.written_image.ndim == 3
