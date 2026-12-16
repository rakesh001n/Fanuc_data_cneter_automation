"""Check the generated scene without starting Gazebo."""

from pathlib import Path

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
