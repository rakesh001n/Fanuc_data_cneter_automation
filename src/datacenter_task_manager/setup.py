from glob import glob
from setuptools import setup

name = 'datacenter_task_manager'
setup(name=name, version='0.1.0', packages=[name], tests_require=['pytest'], data_files=[
    ('share/ament_index/resource_index/packages', ['resource/'+name]),
    ('share/'+name, ['package.xml']),
    ('share/'+name+'/launch', glob('launch/*.py')),
    ('share/'+name+'/config', glob('config/*.yaml'))],
    entry_points={'console_scripts': ['vision = datacenter_task_manager.vision:main',
                                        'perception_pose = datacenter_task_manager.maintenance_coordinator:main',
                                        'status_inspection = datacenter_task_manager.status_inspection:main',
                                        'hdd_prepress = datacenter_task_manager.prepress:main',
                                         'hdd_grasp = datacenter_task_manager.grasp:main',
                                         'hdd_dashboard_coordinator = datacenter_task_manager.hdd_dashboard_coordinator:main',
                                         'service_hdd = datacenter_task_manager.task:main',
                                        'target_monitor = datacenter_task_manager.target_monitor:main',
                                        'moveit_dashboard_gateway = datacenter_task_manager.moveit_dashboard_gateway:main']})
