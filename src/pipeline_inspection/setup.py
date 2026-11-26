from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'pipeline_inspection'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
         glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'rviz'),
         glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Pipeline Rover Project',
    maintainer_email='rover@project.local',
    description='LiDAR-based pipe geometry inspection.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'lidar_inspection_node = pipeline_inspection.lidar_inspection_node:main',
        ],
    },
)
