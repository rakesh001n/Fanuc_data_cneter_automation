"""Add visual ArUco labels to the moving R260 release buttons."""

from itertools import groupby
from xml.etree import ElementTree as ET


# OpenCV DICT_4X4_1000 IDs 0–119, packed row by row, most significant bit first.
# A set bit is a white cell. Store the patterns to avoid importing OpenCV in Gazebo.
MARKER_BITS = (
    0xb532, 0x0f9a, 0x332d, 0x9946, 0x549e, 0x79cd, 0x9e2e, 0xc4f2,
    0xfeda, 0xcf56, 0xf991, 0x11a7, 0x0eb7, 0x2a0f, 0x24b1, 0x263e,
    0x4665, 0x6600, 0x6c5e, 0x76af, 0x868b, 0xb02b, 0xccd5, 0xdd82,
    0xfe47, 0x9471, 0xace4, 0xa554, 0x2123, 0x346f, 0x4415, 0x57b2,
    0x9ecf, 0xf0cb, 0x08ae, 0x0929, 0x1875, 0x04ff, 0x0df6, 0x1c5a,
    0x1718, 0x2a28, 0x328c, 0x38b2, 0x24e8, 0x2eeb, 0x2d3f, 0x4b64,
    0x502e, 0x5013, 0x5194, 0x5568, 0x5d41, 0x5f97, 0x6801, 0x6867,
    0x6124, 0x61e9, 0x6b12, 0x6fe5, 0x67df, 0x7e1b, 0x80a0, 0x8344,
    0x8ba2, 0x937a, 0x846c, 0x852a, 0x859c, 0x9c89, 0x9fa1, 0xbb7c,
    0xbc04, 0xb65b, 0xbfc8, 0xb7ab, 0xca1f, 0xc962, 0xd958, 0xd3d5,
    0xcc98, 0xc7a0, 0xc537, 0xe95d, 0xf925, 0xfbbb, 0xee2a, 0xf74d,
    0x3575, 0x8aad, 0x7617, 0x0acf, 0x064b, 0x2dc1, 0x49d8, 0x43f4,
    0x4f36, 0x4fd3, 0x69e4, 0x70c7, 0x7a6e, 0xb4ea, 0xed4f, 0xfce7,
    0xfea6, 0x0025, 0x0043, 0x0a88, 0x0a86, 0x026f, 0x001c, 0x0097,
    0x0837, 0x0a31, 0x09c6, 0x0b01, 0x09fb, 0x0b58, 0x1082, 0x182d,
)

# 9.6 mm square artwork including a white quiet zone around the black border.
CELL = 0.00128
LABEL_WIDTH = 0.0096
THICKNESS = 0.0001
FACE_X = (0.0065, -0.081, -0.1685) * 2
FACE_Y = (0.0, 0.0, 0.0, 0.020, 0.020, 0.020)
FACE_Z = (0.00975, 0.01075, 0.01075, 0.01175, 0.01175, 0.01175)


def marker_id(rack_index, unit, button):
    """Number the original unit first, then slots 1–3, buttons 1–6."""
    index = unit * 6 + button - 1
    if rack_index == 3:
        return 23 - index
    block = (1, 2, 4, 5).index(rack_index)
    return 24 + block * 24 + index


def add_patch(link, name, xyz, width, height, white):
    visual = ET.SubElement(link, 'visual', name=name)
    ET.SubElement(visual, 'pose').text = ' '.join(f'{v:.7f}' for v in xyz) + ' 0 0 0'
    ET.SubElement(visual, 'cast_shadows').text = 'false'
    box = ET.SubElement(ET.SubElement(visual, 'geometry'), 'box')
    ET.SubElement(box, 'size').text = f'{width:.7f} {height:.7f} {THICKNESS:.7f}'
    material = ET.SubElement(visual, 'material')
    rgba = '1 1 1 1' if white else '0 0 0 1'
    for channel in ('ambient', 'diffuse', 'emissive'):
        ET.SubElement(material, channel).text = rgba


def add_button_markers(rack, rack_index):
    """Add flush visual patches in each button's CAD frame."""
    for unit in range(4):
        prefix = 'rack' if unit == 0 else f'slot_{unit:02d}'
        for button, (x, y, z) in enumerate(zip(FACE_X, FACE_Y, FACE_Z), 1):
            link = rack.find(f"link[@name='{prefix}_hdd_btn_{button}']")
            tag_id = marker_id(rack_index, unit, button)
            name = f'aruco_{tag_id}'

            # Thin layers avoid depth fighting. The black border is 6 cells wide.
            add_patch(link, name + '_paper', (x, y, z + 0.00010),
                      LABEL_WIDTH, LABEL_WIDTH, True)
            add_patch(link, name + '_border', (x, y, z + 0.00025),
                      6 * CELL, 6 * CELL, False)
            pattern = f'{MARKER_BITS[tag_id]:016b}'
            for row in range(4):
                column = 0
                for white, run in groupby(pattern[row * 4:row * 4 + 4]):
                    width = len(list(run))
                    if white == '1':
                        center = column + (width - 1) / 2
                        add_patch(link, f'{name}_cell_{row}_{column}',
                                  (x + (center - 1.5) * CELL,
                                   y + (1.5 - row) * CELL,
                                   z + 0.00040), width * CELL, CELL, True)
                    column += width
