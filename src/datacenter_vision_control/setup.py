from setuptools import setup

package_name = 'datacenter_vision_control'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    package_data={package_name: ['models/weights_status_lights.pt']},
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/detection_view.launch.py']),
    ],
    install_requires=['setuptools', 'inference-sdk'],
    entry_points={'console_scripts': [
        'bay_yolo_detector = datacenter_vision_control.yolo_detector:main',
        'status_light_detector = datacenter_vision_control.status_light_detector:main',
        'vision_coord = datacenter_vision_control.vision_coord_runner:main',
    ]},
    zip_safe=True,
)
