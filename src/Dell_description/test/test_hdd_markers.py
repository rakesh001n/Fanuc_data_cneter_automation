"""Exercise the actual four-unit rack without requiring a running simulation."""

from pathlib import Path
from xml.etree import ElementTree as ET

from Dell_description.button_markers import add_button_markers


def test_replace_stacked_button_patches(monkeypatch):
    share = Path(__file__).resolve().parents[1]
    monkeypatch.setenv('HDD_ARUCO_DIR', str(share / 'materials' / 'aruco'))
    rack = ET.parse(share / 'urdf' / 'populated_rack.urdf').getroot()
    original = ET.tostring(rack)
    for link in rack.findall('link'):
        if '_hdd_btn_' in link.get('name'):
            for suffix in ('paper', 'border', 'cell_0_1'):
                ET.SubElement(link, 'visual', name=f'aruco_23_{suffix}')

    for _ in range(2):
        add_button_markers(rack, 3, share / 'stale_install')

    for unit, prefix in enumerate(('rack', 'slot_01', 'slot_02', 'slot_03')):
        for bay in range(1, 7):
            drive = rack.find(f"link[@name='{prefix}_Hdd_{bay}']")
            expected = 23 - 6 * unit - (bay - 1)
            tag = drive.find(f"visual[@name='aruco_{expected}']")
            assert tag.findtext('material/script/name') == f'Dell/HDDArUco_{expected}'
            x, y, *_ = map(float, tag.findtext('pose').split())
            width = float(tag.findtext('geometry/plane/size').split()[0])
            assert round(x - width / 2 - 0.0215, 6) == 0.010
            assert y == 0
            drive.remove(tag)
    # No stacked labels, modified button visuals, or changes to other parts.
    assert ET.tostring(rack) == original
