"""Fixed front labels for the four R260 chassis in each rack."""

import json
from math import pi
from xml.etree import ElementTree as ET


def add_chassis_markers(rack, rack_index, dell_share):
    """Add labels bottom to top after gz sdf merges fixed links into rack_base_link."""
    config = json.loads((dell_share / 'config' / 'chassis_markers.json').read_text())
    folder = dell_share / 'materials' / 'chassis_aruco'
    material = folder / 'chassis_aruco.material'
    if not material.is_file():
        raise FileNotFoundError(material)

    base = rack.find("link[@name='rack_base_link']")
    side = config['side_m']
    # The URDF mount rotates CAD +Y up and +Z toward the aisle (rack -Y).
    x = config['x_m']
    y = -(config['face_depth_m'] + config['outward_offset_m'])
    bottom = config['first_mount_height_m'] + config['panel_center_height_m']
    for slot in range(4):
        server = f'rack_{rack_index}_server_{slot + 1}'
        tag = config['markers'][server]
        texture = folder / f'chassis_aruco_{tag}.png'
        if not texture.is_file():
            raise FileNotFoundError(texture)
        z = bottom + slot * config['slot_pitch_m']
        name = f'chassis_aruco_{tag}'
        visual = ET.SubElement(base, 'visual', name=name)
        ET.SubElement(visual, 'pose').text = f'{x} {y} {z:.6f} {pi / 2} 0 0'
        ET.SubElement(visual, 'cast_shadows').text = 'false'
        plane = ET.SubElement(ET.SubElement(visual, 'geometry'), 'plane')
        ET.SubElement(plane, 'normal').text = '0 0 1'
        ET.SubElement(plane, 'size').text = f'{side} {side}'
        script = ET.SubElement(ET.SubElement(visual, 'material'), 'script')
        ET.SubElement(script, 'uri').text = folder.resolve().as_uri()
        ET.SubElement(script, 'name').text = f'Dell/ChassisArUco_{tag}'
