"""Check the generated scene without starting Gazebo."""

from pathlib import Path
from xml.etree import ElementTree as ET

from Dell_description.server_row import build_world


def test_server_row():
    """All five complete racks must have separate world poses."""
    world = build_world(Path(__file__).resolve().parents[1])
    models = {m.get('name'): m for m in world.findall('world/model')}
    for i, x in enumerate((-1.7, -0.85, 0, 0.85, 1.7), start=1):
        model = models[f'dell_server_{i}']
        assert model.findtext('static') == 'true'
        assert list(map(float, model.findtext('pose').split())) == [x, 0, 0, 0, 0, 0]
        for kind in ('visual', 'collision'):
            parts = model.findall(f'link/{kind}')
            assert len(parts) == len({part.get('name') for part in parts}) == 26
            for mesh in parts:
                uri = mesh.findtext('geometry/mesh/uri')
                assert Path(uri.removeprefix('file://')).is_file()


def test_panel_finishes():
    """Keep the UV maps, panel lights and original collision meshes in every rack."""
    share = Path(__file__).resolve().parents[1]
    world = build_world(share, closeup=True)
    assert world.findtext('world/gui/camera/pose').split()[1] == '-0.84'
    lights = {'indication_blue_light_1', 'On_light_1', 'power_1', 'Data_1'}
    lights.update(f'hdd_health_{i}' for i in range(1, 7))
    textured = {'server_link'} | {f'Hdd_{i}' for i in range(1, 7)}
    checked = set()
    for i in range(1, 6):
        link = world.find(f"world/model[@name='dell_server_{i}']/link")
        lit = set()
        mapped = set()
        for visual in link.findall('visual'):
            name = visual.get('name').removesuffix('_visual_0')
            emission = visual.findtext('material/emissive')
            if emission:
                assert max(map(float, emission.split()[:3])) > 0
                lit.add(name)
            uri = visual.findtext('geometry/mesh/uri')
            if uri.endswith('.dae'):
                assert visual.find('material') is None
                mapped.add(name)
                if uri not in checked:
                    path = Path(uri.removeprefix('file://'))
                    doc = ET.parse(path)
                    assert doc.find(".//{*}input[@semantic='TEXCOORD']") is not None
                    texture = doc.findtext('.//{*}image/{*}init_from')
                    assert (path.parent / texture).is_file()
                    checked.add(uri)
        assert lit == lights
        assert mapped == textured
        for mesh in link.findall('collision/geometry/mesh'):
            assert mesh.findtext('uri').endswith('.stl')
