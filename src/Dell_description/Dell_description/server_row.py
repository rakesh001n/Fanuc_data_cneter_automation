"""Place five articulated instances of the populated rack in Gazebo Classic."""

from copy import deepcopy
from math import pi
from pathlib import Path
import subprocess
from xml.etree import ElementTree as ET

from ament_index_python.packages import get_package_share_directory

from Dell_description.button_markers import add_button_markers
from Dell_description.chassis_markers import add_chassis_markers
from Dell_description.fault_indicators import add_fault_indicator_plugin


def configure_press_demo(rack, bay_id, *, selectable=False):
    """Enable one labeled carrier in the generated SDF, leaving the CAD unchanged."""
    carriers = [link for link in rack.findall('link') if '_Hdd_' in link.get('name')]
    matches = [link for link in carriers
               if link.find(f"visual[@name='aruco_{bay_id}']") is not None]
    if len(carriers) != 24 or len(matches) != 1:
        raise ValueError(f'Expected exactly one ArUco {bay_id} on this 24-bay rack')
    for link in carriers:
        name = link.get('name')
        button_name = name.replace('_Hdd_', '_hdd_btn_')
        sliders = rack.findall("joint[@type='prismatic']")
        rail, = [j for j in sliders if j.findtext('child') == name]
        button, = [j for j in sliders if j.findtext('parent') == name
                   and j.findtext('child') == button_name]
        if not selectable and link is not matches[0]:
            for joint in (rail, button):
                for limit in ('lower', 'upper'):
                    joint.find(f'axis/limit/{limit}').text = '0'
            continue
        # The CAD gives some outward-pointing button axes positive-only travel.
        # Permit an inward press of the same magnitude for the selected instance.
        travel = max(abs(float(button.findtext(f'axis/limit/{key}')))
                     for key in ('lower', 'upper'))
        button.find('axis/limit/lower').text = str(-travel)
        button.find('axis/limit/upper').text = '0'
        marker = int(next(v.get('name')[6:] for v in link.findall('visual')
                          if v.get('name').startswith('aruco_')))
        plugin = ET.SubElement(rack, 'plugin', name=f'removable_bay_{marker}', filename='libhdd_bay.so')
        if selectable:
            ET.SubElement(plugin, 'dashboard_selection').text = 'true'
        for key, value in dict(bay_id=marker, button_joint=button.get('name'),
                               carrier_joint=rail.get('name'), press=-0.002, release=-0.0005,
                               stroke=0.100, tolerance=0.003, retract_force=0.8,
                               max_press_force=5.0).items():
            ET.SubElement(plugin, key).text = str(value)


def build_world(dell_share, *, closeup=False, rack_indices=range(1, 6),
                fault_indicators=False):
    world = ET.parse(dell_share / 'worlds' / 'server_row.world')
    if closeup:
        world.find('world/gui/camera/pose').text = '0 -0.84 0.645 0 0.15 1.57079632679'

    # Use libsdformat to preserve link/joint frames, axes and inertias. Only
    # the rack base is anchored; setting the model static would freeze the drives.
    sdf = ET.fromstring(subprocess.check_output([
        'gz', 'sdf', '-p', str(dell_share / 'urdf' / 'populated_rack.urdf')]))
    world.getroot().set('version', sdf.get('version'))
    rack = sdf.find('model')
    # gz sdf -p rounds the CAD mount's exact quarter turn to 1.5708.
    # The resulting downhill component of gravity makes unpowered drives creep.
    for pose in rack.iter('pose'):
        values = pose.text.split()
        if len(values) == 6 and values[3] == '1.5708':
            values[3] = repr(pi / 2)
            pose.text = ' '.join(values)
    anchor = ET.SubElement(rack, 'joint', name='ground_anchor', type='fixed')
    ET.SubElement(anchor, 'parent').text = 'world'
    ET.SubElement(anchor, 'child').text = 'rack_base_link'
    for uri in rack.findall('.//mesh/uri'):
        package, path = uri.text.removeprefix('model://').split('/', 1)
        uri.text = (Path(get_package_share_directory(package)) / path).as_uri()
    for visual in rack.findall('link/visual'):
        mesh = Path(visual.findtext('geometry/mesh/uri', ''))
        if mesh.suffix.lower() == '.stl' and 'pcie' in mesh.stem.lower():
            material = visual.find('material')
            if material is None:
                material = ET.SubElement(visual, 'material')
            emission = material.find('emissive')
            if emission is None:
                emission = ET.SubElement(material, 'emissive')
            emission.text = '0.03 1 0.19 1'
        elif mesh.suffix == '.dae':
            material = visual.find('material')
            if material is not None:
                visual.remove(material)

    for i in rack_indices:
        if i not in range(1, 6):
            raise ValueError(f'Rack index must be between 1 and 5, got {i}')
        instance = deepcopy(rack)
        add_button_markers(instance, i, dell_share)
        add_chassis_markers(instance, i, dell_share)
        instance.set('name', f'dell_server_{i}')
        ET.SubElement(instance, 'pose').text = f'{(i - 3) * .85:.2f} 0 0 0 0 0'
        world.find('world').append(instance)
    if fault_indicators:
        add_fault_indicator_plugin(
            world.find('world'), dell_share / 'config' / 'fault_indicators.yaml'
        )
    return world
