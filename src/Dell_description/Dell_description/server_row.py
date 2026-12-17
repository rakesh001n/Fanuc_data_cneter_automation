"""Place five articulated instances of the populated rack in Gazebo Classic."""

from copy import deepcopy
from pathlib import Path
import subprocess
from xml.etree import ElementTree as ET

from ament_index_python.packages import get_package_share_directory


def build_world(dell_share, *, closeup=False):
    world = ET.parse(dell_share / 'worlds' / 'server_row.world')
    if closeup:
        world.find('world/gui/camera/pose').text = '0 -0.84 0.645 0 0.15 1.57079632679'

    # Use libsdformat to preserve link/joint frames, axes and inertias. Only
    # the rack base is anchored; setting the model static would freeze the drives.
    sdf = ET.fromstring(subprocess.check_output([
        'gz', 'sdf', '-p', str(dell_share / 'urdf' / 'populated_rack.urdf')]))
    world.getroot().set('version', sdf.get('version'))
    rack = sdf.find('model')
    anchor = ET.SubElement(rack, 'joint', name='ground_anchor', type='fixed')
    ET.SubElement(anchor, 'parent').text = 'world'
    ET.SubElement(anchor, 'child').text = 'rack_base_link'
    for uri in rack.findall('.//mesh/uri'):
        package, path = uri.text.removeprefix('model://').split('/', 1)
        uri.text = (Path(get_package_share_directory(package)) / path).as_uri()
    for visual in rack.findall('link/visual'):
        if visual.findtext('geometry/mesh/uri', '').endswith('.dae'):
            material = visual.find('material')
            if material is not None:
                visual.remove(material)

    for i in range(5):
        instance = deepcopy(rack)
        instance.set('name', f'dell_server_{i + 1}')
        ET.SubElement(instance, 'pose').text = f'{(i - 2) * .85:.2f} 0 0 0 0 0'
        world.find('world').append(instance)
    return world
