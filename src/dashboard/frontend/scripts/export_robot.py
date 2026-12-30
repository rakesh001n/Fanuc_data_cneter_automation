"""Export the visual model from the same Xacro and installed meshes as Gazebo."""
from pathlib import Path
import shutil
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import xacro


def main():
    output = Path(__file__).resolve().parents[1] / "public" / "robot"
    output.mkdir(parents=True, exist_ok=True)
    model = Path(get_package_share_directory("datacenter_amr_description")) / "urdf/amr_crx.urdf.xacro"
    robot = ET.fromstring(xacro.process_file(str(model), mappings={"control_mode": "gazebo"}).toxml())
    for child in list(robot):
        if child.tag not in {"link", "joint", "material"}:
            robot.remove(child)
    for link in robot.findall("link"):
        for child in list(link):
            if child.tag != "visual":
                link.remove(child)
    export_visual_urdf(robot, output / "amr.urdf", output)

    # Keep the complete populated Dell rack as a static visual model for the
    # browser preview. The dashboard loads it beside the AMR in base_footprint.
    rack_path = Path(get_package_share_directory("Dell_description")) / "urdf/populated_rack.urdf"
    rack = ET.parse(rack_path).getroot()
    for child in list(rack):
        if child.tag not in {"link", "joint", "material"}:
            rack.remove(child)
    for link in rack.findall("link"):
        for child in list(link):
            if child.tag != "visual":
                link.remove(child)
    export_visual_urdf(rack, output / "rack.urdf", output)


def export_visual_urdf(robot, destination, output):
    for mesh in robot.findall(".//mesh"):
        uri = mesh.attrib["filename"]
        if not uri.startswith("package://"):
            raise ValueError(f"Expected a package mesh URI: {uri}")
        package, path = uri.removeprefix("package://").split("/", 1)
        source = Path(get_package_share_directory(package)) / path
        dest = output / package / path
        dest.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(source, dest)
        if source.suffix.lower() == ".dae":
            copy_collada_images(source, dest)
        mesh.set("filename", f"{package}/{path}")
    ET.ElementTree(robot).write(destination, encoding="utf-8", xml_declaration=True)


def copy_collada_images(source, destination):
    """Copy relative image files referenced by a COLLADA visual mesh."""
    root = ET.parse(source).getroot()
    for library in root.iter():
        if library.tag.rsplit("}", 1)[-1] != "library_images":
            continue
        for element in library.iter():
            if element.tag.rsplit("}", 1)[-1] != "init_from" or not element.text:
                continue
            relative = Path(element.text.strip())
            if relative.is_absolute() or ".." in relative.parts:
                raise ValueError(f"Unsupported COLLADA image path in {source}: {relative}")
            image = source.parent / relative
            if not image.is_file():
                raise FileNotFoundError(f"COLLADA texture not found: {image}")
            output_image = destination.parent / relative
            output_image.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(image, output_image)


if __name__ == "__main__":
    main()
