"""Check chassis label poses and the two independent texture sets."""

import json
from math import pi
from pathlib import Path
from xml.etree import ElementTree as ET

import pytest

from Dell_description.chassis_markers import add_chassis_markers


SHARE = Path(__file__).resolve().parents[1]


def test_fixed_labels():
    config = json.loads((SHARE / 'config/chassis_markers.json').read_text())
    folder = SHARE / 'materials' / 'chassis_aruco'
    materials = (folder / 'chassis_aruco.material').read_text()
    for rack in range(1, 6):
        model = ET.fromstring('<model><link name="rack_base_link"/></model>')
        add_chassis_markers(model, rack, SHARE)
        labels = model.findall('link/visual')
        assert len(labels) == 4
        for slot, visual in enumerate(labels):
            tag = 200 + 4 * (rack - 1) + slot
            assert config['markers'][f'rack_{rack}_server_{slot + 1}'] == tag
            assert visual.get('name') == f'chassis_aruco_{tag}'
            pose = list(map(float, visual.findtext('pose').split()))
            assert pose == pytest.approx([
                -0.2546, -0.2482, 0.47852 + slot * 0.05, pi / 2, 0, 0])
            assert visual.findtext('geometry/plane/size') == '0.02 0.02'
            script = visual.find('material/script')
            assert script.findtext('uri') == folder.resolve().as_uri()
            name = script.findtext('name')
            assert name == f'Dell/ChassisArUco_{tag}'
            block = materials.split(f'material {name}\n')[1].split('material ')[0]
            assert f'texture chassis_aruco_{tag}.png' in block


def test_texture_dictionaries():
    aruco = pytest.importorskip('cv2.aruco')
    import cv2

    chassis = aruco.getPredefinedDictionary(aruco.DICT_6X6_250)
    hdd = aruco.getPredefinedDictionary(aruco.DICT_4X4_1000)

    def decode(image, dictionary):
        if hasattr(aruco, 'ArucoDetector'):
            return aruco.ArucoDetector(dictionary).detectMarkers(image)[1]
        return aruco.detectMarkers(image, dictionary)[1]

    for folder, prefix, tags, expected, other in (
        ('chassis_aruco', 'chassis', range(200, 220), chassis, hdd),
        ('aruco', 'hdd', range(120), hdd, chassis),
    ):
        for tag in tags:
            path = SHARE / 'materials' / folder / f'{prefix}_aruco_{tag}.png'
            image = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
            assert image is not None, path
            ids = decode(image, expected)
            assert ids is not None and ids.flatten().tolist() == [tag], path
            wrong = decode(image, other)
            assert wrong is None or wrong.size == 0, path


def test_maintenance_world():
    """Exercise the same single-rack selection as maintenance_scene.launch.py."""
    import shutil

    if not shutil.which('gz'):
        pytest.skip('Requires gz sdf')
    from Dell_description.server_row import build_world

    world = build_world(SHARE, rack_indices=[3])
    base = world.find("world/model[@name='dell_server_3']/link[@name='rack_base_link']")
    names = {v.get('name') for v in base.findall('visual')}
    assert {n for n in names if n.startswith('chassis_aruco_')} == {
        f'chassis_aruco_{tag}' for tag in range(208, 212)}
