"""Export one portable, articulated URDF from the two original CAD exports."""

from argparse import ArgumentParser
from copy import deepcopy
from pathlib import Path
from xml.etree import ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import xacro


def add_export(assembly, package, filename, prefix):
    share = Path(get_package_share_directory(package))
    source = ET.fromstring(xacro.process_file(str(share / 'urdf' / filename)).toxml())
    for element in source:
        tag = element.tag
        if tag == 'gazebo':
            # The Fusion exporter includes an obsolete ROS 1 control plugin.
            if 'reference' not in element.attrib:
                continue
            reference = element.get('reference')
            element.set('reference', prefix + reference)
            if reference.startswith('hdd_btn_'):
                # The exported button mesh is embedded in its carrier. Ignore
                # button-to-server self contacts so it can complete its CAD
                # travel, while retaining its collision geometry for external
                # gripper contact and other server self-collisions.
                self_collision = element.find('self_collide')
                if self_collision is None:
                    self_collision = ET.SubElement(element, 'self_collide')
                self_collision.text = 'false'
        elif tag in ('material', 'link', 'joint'):
            element.set('name', prefix + element.get('name').replace(' ', '_'))
        else:
            continue
        for material in element.findall('visual/material') if tag == 'link' else ():
            material.set('name', prefix + material.get('name'))
        for mesh in element.findall('.//mesh'):
            mesh.set('filename', mesh.get('filename').replace(share.as_uri(), 'package://' + package))
        if tag == 'joint':
            for endpoint in ('parent', 'child'):
                node = element.find(endpoint)
                node.set('link', prefix + node.get('link'))
            if element.get('type') == 'prismatic':
                # Light slide resistance prevents unpowered parts from creeping
                # under small residual forces in Gazebo's constraint solver.
                ET.SubElement(element, 'dynamics', damping='1.0', friction='0.001')
        if tag == 'link':
            inertia = element.find('inertial/inertia')
            if inertia is not None and min(float(inertia.get(k)) for k in ('ixx', 'iyy', 'izz')) <= 0:
                # Tiny parts in the CAD export have inertia rounded to zero.
                # Use a 10 mm cube approximation about the exported COM.
                moment = float(element.find('inertial/mass').get('value')) * .010**2 / 6
                inertia.attrib.update(ixx=str(moment), iyy=str(moment), izz=str(moment),
                                      ixy='0', ixz='0', iyz='0')
        assembly.append(element)


def apply_slot_finishes(rack, prefix):
    """Share the original panel finishes without duplicating the rack frame."""
    for link in rack.findall('link'):
        name = link.get('name')
        if not name.startswith(prefix):
            continue
        part = name.removeprefix(prefix)
        visual = link.find('visual')
        visual.remove(visual.find('material'))
        gazebo = rack.find(f"gazebo[@reference='{name}']")
        finish = gazebo.find('visual')
        if finish is not None:
            gazebo.remove(finish)
        else:
            gazebo.remove(gazebo.find('material'))

        if part == 'base_link':
            # This mesh contains just the 1U case, unlike rack_server_link.
            visual.find('geometry/mesh').set(
                'filename', 'package://Dell_description/meshes/server_1u.dae')
            continue

        # Both CAD exports use the same carrier, button and indicator geometry.
        original = rack.find(f"link[@name='rack_{part}']/visual")
        if part.startswith('Hdd_'):
            mesh = original.find('geometry/mesh')
            visual.find('geometry/mesh').set('filename', mesh.get('filename'))
        else:
            visual.append(deepcopy(original.find('material')))
            finish = rack.find(f"gazebo[@reference='rack_{part}']/visual")
            gazebo.insert(0, deepcopy(finish))

    rack.remove(rack.find(f"material[@name='{prefix}silver']"))


def build_rack():
    rack = ET.Element('robot', name='populated_r260_rack')
    add_export(rack, 'Dell_description', 'Dell.xacro', 'rack_')
    # The original chassis starts at local CAD Y=0. CAD +Y is world +Z.
    # Keep its original server, then add three units immediately above it.
    for slot in range(1, 4):
        prefix = f'slot_{slot:02d}_'
        add_export(rack, 'server_R260_1U_description', 'server_R260_1U.xacro', prefix)
        apply_slot_finishes(rack, prefix)
        joint = ET.SubElement(rack, 'joint', name=prefix + 'mount', type='fixed')
        ET.SubElement(joint, 'parent', link='rack_server_link')
        ET.SubElement(joint, 'child', link=prefix + 'base_link')
        ET.SubElement(joint, 'origin', xyz=f'0 {slot * 0.050:.3f} 0', rpy='0 0 0')
    ET.indent(rack)
    return ET.ElementTree(rack)


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    build_rack().write(parser.parse_args().output, encoding='utf-8', xml_declaration=True)
