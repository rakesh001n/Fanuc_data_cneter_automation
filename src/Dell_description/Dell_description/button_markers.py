"""Place individual ArUco textures on the moving R260 HDD carriers."""

from xml.etree import ElementTree as ET


# Each 240 px texture has six 32 px cells and a 24 px white margin per side.
LABEL_WIDTH = 0.0096
CELL = LABEL_WIDTH * 32 / 240
# In every Hdd_N frame the button spans X = 10.5–21.5 mm, centered at Y = 0.
# Leave 10 mm of clear panel, then lift the label just above the 71 mm grille.
LABEL_X = 0.0215 + 0.010 + LABEL_WIDTH / 2
LABEL_Z = 0.0711


def marker_id(rack_index, unit, button):
    """Number the original unit first, then slots 1–3, buttons 1–6."""
    index = unit * 6 + button - 1
    if rack_index == 3:
        return 23 - index
    block = (1, 2, 4, 5).index(rack_index)
    return 24 + block * 24 + index


def add_button_markers(rack, rack_index, dell_share):
    """Attach one textured plane to each drive, leaving its button unchanged."""
    materials = (dell_share / 'materials' / 'aruco').resolve().as_uri()
    for unit in range(4):
        prefix = 'rack' if unit == 0 else f'slot_{unit:02d}'
        for button in range(1, 7):
            link = rack.find(f"link[@name='{prefix}_Hdd_{button}']")
            tag_id = marker_id(rack_index, unit, button)
            visual = ET.SubElement(link, 'visual', name=f'aruco_{tag_id}')
            ET.SubElement(visual, 'pose').text = f'{LABEL_X:.4f} 0 {LABEL_Z} 0 0 0'
            ET.SubElement(visual, 'cast_shadows').text = 'false'
            plane = ET.SubElement(ET.SubElement(visual, 'geometry'), 'plane')
            ET.SubElement(plane, 'normal').text = '0 0 1'
            ET.SubElement(plane, 'size').text = f'{LABEL_WIDTH} {LABEL_WIDTH}'
            script = ET.SubElement(ET.SubElement(visual, 'material'), 'script')
            ET.SubElement(script, 'uri').text = materials
            ET.SubElement(script, 'name').text = f'Dell/HDDArUco_{tag_id}'
