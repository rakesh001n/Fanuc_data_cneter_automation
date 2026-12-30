"""Check the generated scene without starting Gazebo."""

from collections import Counter
from math import isclose, pi
from pathlib import Path
from xml.etree import ElementTree as ET

from Dell_description.server_row import build_world, configure_press_demo
from copy import deepcopy
import pytest


def test_server_row():
    """All five complete racks must have separate world poses."""
    world = build_world(Path(__file__).resolve().parents[1])
    models = {m.get('name'): m for m in world.findall('world/model')}
    tags = set()
    for i, x in enumerate((-1.7, -0.85, 0, 0.85, 1.7), start=1):
        model = models[f'dell_server_{i}']
        assert model.findtext('static', 'false') == 'false'
        assert model.findtext("joint[@name='ground_anchor']/parent") == 'world'
        sliders = model.findall("joint[@type='prismatic']")
        assert len({j.get('name') for j in sliders}) == 48
        for joint in sliders:
            if joint.findtext('parent') == 'rack_base_link':
                assert float(joint.findtext('pose').split()[3]) == pi / 2
        for joint in sliders:
            axis = tuple(map(float, joint.findtext('axis/xyz').split()))
            assert isclose(sum(value**2 for value in axis), 1.0)
            lower = float(joint.findtext('axis/limit/lower'))
            upper = float(joint.findtext('axis/limit/upper'))
            assert lower <= 0 <= upper and upper > lower
            child = joint.findtext('child')
            link = model.find(f"link[@name='{child}']")
            assert link.find('collision/geometry/mesh') is not None
            assert float(link.findtext('inertial/mass')) > 0
        assert list(map(float, model.findtext('pose').split())) == [x, 0, 0, 0, 0, 0]
        for kind in ('visual', 'collision'):
            parts = [part for part in model.findall(f'link/{kind}')
                     if part.find('geometry/mesh') is not None]
            assert len(parts) == len({part.get('name') for part in parts}) == 112
            for mesh in parts:
                uri = mesh.findtext('geometry/mesh/uri')
                assert Path(uri.removeprefix('file://')).is_file()

        check_hdd_markers(model, tags)
    assert tags == set(range(120))


def check_hdd_markers(model, tags):
    labels = [(link, visual) for link in model.findall('link')
              for visual in link.findall('visual')
              if visual.get('name', '').startswith('aruco_')]
    assert len(labels) == 24
    assert len({link.get('name') for link, _ in labels}) == 24
    for link, label in labels:
        assert '_Hdd_' in link.get('name')
        x, y, z, roll, pitch, yaw = map(float, label.findtext('pose').split())
        width, height = map(float, label.findtext('geometry/plane/size').split())
        assert width == height == 0.0096
        assert isclose(x - width / 2 - 0.0215, 0.010)
        assert y == roll == pitch == yaw == 0
        assert z == 0.0711
        tag_id = int(label.get('name').split('_')[1])
        assert tag_id not in tags
        tags.add(tag_id)
        script = label.find('material/script')
        assert script.findtext('name') == f'Dell/HDDArUco_{tag_id}'
        folder = Path(script.findtext('uri').removeprefix('file://'))
        assert (folder / f'hdd_aruco_{tag_id}.png').is_file()
        assert (folder / 'hdd_aruco.material').is_file()


def test_only_the_marker_selected_slider_pair_can_travel():
    world = build_world(Path(__file__).resolve().parents[1], rack_indices=[3])
    model = world.find("world/model[@name='dell_server_3']")
    for bay_id in range(24):
        rack = deepcopy(model)
        configure_press_demo(rack, bay_id)
        plugin, = rack.findall("plugin[@filename='libhdd_bay.so']")
        assert int(plugin.findtext('bay_id')) == bay_id
        press = float(plugin.findtext('press'))
        assert press == -0.002
        assert press < float(plugin.findtext('release')) < 0
        drive, = [link.get('name') for link in rack.findall('link')
                  if link.find(f"visual[@name='aruco_{bay_id}']") is not None]
        for joint in rack.findall("joint[@type='prismatic']"):
            lo, hi = (float(joint.findtext('axis/limit/'+k)) for k in ('lower', 'upper'))
            if joint.get('name') == plugin.findtext('carrier_joint'):
                assert joint.findtext('child') == drive and lo == 0 and hi >= 0.10
            elif joint.get('name') == plugin.findtext('button_joint'):
                assert joint.findtext('parent') == drive and lo <= press and hi == 0
            else:
                assert lo == hi == 0
    with pytest.raises(ValueError):
        configure_press_demo(model, 24)


def test_selected_rack_instances_keep_original_row_positions():
    world = build_world(Path(__file__).resolve().parents[1], rack_indices=(1, 5))
    models = {m.get('name'): m for m in world.findall('world/model')}
    assert list(name for name in models if name.startswith('dell_server_')) == [
        'dell_server_1', 'dell_server_5']
    assert models['dell_server_1'].findtext('pose') == '-1.70 0 0 0 0 0'
    assert models['dell_server_5'].findtext('pose') == '1.70 0 0 0 0 0'


def test_fault_indicator_groups_leave_racks_unchanged():
    """Two grouped IDs reuse existing visuals within each chassis."""
    share = Path(__file__).resolve().parents[1]
    original = build_world(share)
    configured = build_world(share, fault_indicators=True)
    scene = configured.find('world')
    plugin, = scene.findall("plugin[@filename='libfault_indicators.so']")
    targets = plugin.findall('target')
    assert Counter(target.findtext('server_id') for target in targets) == {
        f'rack_{rack}_server_{chassis}': 17
        for rack in range(1, 6) for chassis in range(1, 5)
    }
    for rack in range(1, 6):
        for chassis, prefix in enumerate(('rack', 'slot_01', 'slot_02', 'slot_03'), start=1):
            server = [t for t in targets if t.findtext('server_id') == f'rack_{rack}_server_{chassis}']
            assert {t.findtext('model') for t in server} == {f'dell_server_{rack}'}
            assert len({t.findtext('indicator_id') for t in server}) == 15
            assert len({(t.findtext('link'), t.findtext('visual')) for t in server}) == 15
            suffix_offset = 10 * (chassis - 1)
            for indicator, parts in (
                ('pcie', [('PCIE_board_1', 6), ('Pcie_pin_1', 7)]),
                ('power', [('power_1', 3), ('power_thunder_1', 4)]),
                ('pcie_pin', [('Pcie_pin_1', 7)]),
                ('power_thunder', [('power_thunder_1', 4)]),
                ('memory', [('mem_1', 5)]),
            ):
                selected = [t for t in server if t.findtext('indicator_id') == indicator]
                assert {t.findtext('link') for t in selected} == {'rack_base_link'}
                assert [t.findtext('visual') for t in selected] == [
                    f'rack_base_link_fixed_joint_lump__{prefix}_{part}_visual_{suffix_offset + number}'
                    for part, number in parts
                ]

    scene.remove(plugin)
    assert ET.tostring(configured.getroot()) == ET.tostring(original.getroot())




def test_panel_finishes():
    """Keep the UV maps, panel lights and original collision meshes in every rack."""
    share = Path(__file__).resolve().parents[1]
    world = build_world(share, closeup=True)
    assert world.findtext('world/gui/camera/pose').split()[1] == '-0.84'
    lights = {'indication_blue_light_1', 'On_light_1', 'power_1', 'power_thunder_1',
              'Data_1', 'Temp_1', 'mem_1', 'PCIE_board_1', 'Pcie_pin_1'}
    lights.update(f'hdd_health_{i}' for i in range(1, 7))
    textured = Counter(base_link=1, server_1u=3)
    textured.update({f'Hdd_{i}': 4 for i in range(1, 7)})
    checked = set()
    for i in range(1, 6):
        model = world.find(f"world/model[@name='dell_server_{i}']")
        lit = Counter()
        mapped = Counter()
        for visual in model.findall('link/visual'):
            uri = visual.findtext('geometry/mesh/uri')
            if uri is None:
                continue
            name = Path(uri).stem
            emission = visual.findtext('material/emissive')
            if 'pcie' in name.lower() and uri.lower().endswith('.stl'):
                assert tuple(map(float, emission.split())) == (0.03, 1, 0.19, 1)
                lights.add(name)
            if emission:
                assert max(map(float, emission.split()[:3])) > 0
                lit[name] += 1
            uri = visual.findtext('geometry/mesh/uri')
            if uri.endswith('.dae'):
                assert visual.find('material') is None
                mapped[name] += 1
                if uri not in checked:
                    path = Path(uri.removeprefix('file://'))
                    doc = ET.parse(path)
                    assert doc.find(".//{*}input[@semantic='TEXCOORD']") is not None
                    texture = doc.findtext('.//{*}image/{*}init_from')
                    assert (path.parent / texture).is_file()
                    checked.add(uri)
        assert lit == {name: 4 for name in lights}
        assert mapped == textured
        for mesh in model.findall('link/collision/geometry/mesh'):
            assert mesh.findtext('uri').endswith('.stl')


def test_internal_slots_and_reproducible_export():
    from Dell_description.populated_rack import build_rack

    share = Path(__file__).resolve().parents[1]
    urdf = ET.parse(share / 'urdf/populated_rack.urdf')
    assert ET.tostring(urdf.getroot()) == ET.tostring(build_rack().getroot())
    previous_top = .4572 + .0428  # original chassis
    for slot in range(1, 4):
        mount = urdf.find(f"joint[@name='slot_{slot:02}_mount']")
        assert mount.find('parent').get('link') == 'rack_server_link'
        x, y, z = map(float, mount.find('origin').get('xyz').split())
        bottom = .4572 + y  # rack CAD Y maps to world Z
        assert x == z == 0 and previous_top < bottom < bottom + .0428 < 2.000
        previous_top = bottom + .0428


def test_slot_finishes():
    """Each 1U slot shares the original panel materials and has its own chassis."""
    rack = ET.parse(Path(__file__).resolve().parents[1] / 'urdf/populated_rack.urdf')
    for slot in range(1, 4):
        prefix = f'slot_{slot:02d}_'
        chassis = rack.find(f"link[@name='{prefix}base_link']/visual/geometry/mesh")
        assert chassis.get('filename') == 'package://Dell_description/meshes/server_1u.dae'
        for link in rack.findall('link'):
            name = link.get('name')
            if not name.startswith(prefix) or name == prefix + 'base_link':
                continue
            ref = 'rack_' + name.removeprefix(prefix)
            if ref.startswith('rack_Hdd_'):
                mesh = link.find('visual/geometry/mesh')
                original = rack.find(f"link[@name='{ref}']/visual/geometry/mesh")
                assert mesh.attrib == original.attrib
            else:
                assert (link.find('visual/material').attrib ==
                        rack.find(f"link[@name='{ref}']/visual/material").attrib)
                for tag in ('ambient', 'diffuse', 'emissive'):
                    path = f'visual/material/{tag}'
                    assert (rack.findtext(f"gazebo[@reference='{name}']/{path}") ==
                            rack.findtext(f"gazebo[@reference='{ref}']/{path}"))
    for link in rack.findall('link'):
        name = link.get('name')
        if name.endswith('hdd_btn_1'):
            assert rack.findtext(f"gazebo[@reference='{name}']/self_collide") == 'false'
        elif name.endswith('Hdd_1'):
            assert rack.findtext(f"gazebo[@reference='{name}']/self_collide") == 'true'
