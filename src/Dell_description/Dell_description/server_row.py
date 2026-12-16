"""Build the static Gazebo Classic server row."""

from copy import deepcopy
from xml.etree import ElementTree as ET

import xacro


def build_world(dell_share, *, closeup=False):
    """Bake the static row into the world before Gazebo loads the scene."""
    world = ET.parse(dell_share / 'worlds' / 'server_row.world')
    if closeup:
        # Look down slightly at the center server's front panel (y=-0.25, z=0.48).
        world.find('world/gui/camera/pose').text = '0 -0.84 0.57 0 0.15 1.57079632679'

    robot = ET.fromstring(xacro.process_file(str(dell_share / 'urdf' / 'Dell.xacro')).toxml())
    model = ET.Element('model')
    ET.SubElement(model, 'static').text = 'true'
    pose = ET.SubElement(model, 'pose')
    rack = ET.SubElement(model, 'link', name='server_link')
    mount = robot.find("joint[@name='server_mount']/origin")
    ET.SubElement(rack, 'pose').text = mount.get('xyz') + ' ' + mount.get('rpy')

    # At zero slider travel all CAD frames below the mount are translations.
    parents = {j.find('child').get('link'): j for j in robot.findall('joint')}

    def offset(element):
        origin = element.find('origin')
        if any(map(float, origin.get('rpy', '0 0 0').split())):
            raise ValueError('Unexpected rotation below the server mount')
        return tuple(map(float, origin.get('xyz').split()))

    def position(name):
        if name == 'server_link':
            return (0, 0, 0)
        joint = parents[name]
        parent = position(joint.find('parent').get('link'))
        return tuple(a + b for a, b in zip(parent, offset(joint)))

    for link in robot.findall('link'):
        name = link.get('name')
        for kind in ('visual', 'collision'):
            for index, part in enumerate(link.findall(kind)):
                item = ET.SubElement(rack, kind, name=f'{name}_{kind}_{index}')
                xyz = [a + b for a, b in zip(position(name), offset(part))]
                ET.SubElement(item, 'pose').text = ' '.join(map(str, xyz)) + ' 0 0 0'
                source = part.find('geometry/mesh')
                mesh = ET.SubElement(ET.SubElement(item, 'geometry'), 'mesh')
                ET.SubElement(mesh, 'uri').text = source.attrib['filename']
                ET.SubElement(mesh, 'scale').text = source.attrib['scale']
                if kind == 'visual':
                    # Reuse the panel lights from the single-server Gazebo model.
                    # Leave textured COLLADA visuals free of SDF color overrides.
                    finish = robot.find(f"gazebo[@reference='{name}']/visual/material")
                    if finish is not None:
                        item.append(deepcopy(finish))

    for i in range(5):
        model.set('name', f'dell_server_{i + 1}')
        pose.text = f'{(i - 2) * 0.85:.2f} 0 0 0 0 0'
        world.find('world').append(deepcopy(model))
    return world
