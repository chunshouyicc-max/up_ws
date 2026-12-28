from setuptools import setup, find_packages 
import os
from glob import glob

package_name = 'multi_robot_navigation'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share/' + package_name,'launch'), glob('launch/*.launch.py')),
         (os.path.join('share/' + package_name,'config/'), glob('./config/*')),
        (os.path.join('share/' + package_name,'json/'), glob('./json/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='FatimahAlahmed',
    maintainer_email='falahmed@psu.edu.sa',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'topology_graph = multi_robot_navigation.topology.topology_graph:main',
            'nav_scheduler = multi_robot_navigation.scripts.nav_scheduler:main',
            'nav_controller = multi_robot_navigation.controllers.nav_controller:main',
            'br_perception = multi_robot_navigation.scripts.perception:main',
            'lidar_2d = multi_robot_navigation.core.lidar_2d:main',
        ],
    },
)