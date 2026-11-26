from setuptools import find_packages, setup
from glob import glob
import os

package_name = 'pipeline_tcri'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    py_modules=['catdiser_engine'],
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
         glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    package_dir={'': '.'},
    zip_safe=True,
    maintainer='Pipeline Rover Project',
    maintainer_email='rover@project.local',
    description='CaT-DISeR TCRI decision layer.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'tcri_segment_aggregator = pipeline_tcri.tcri_segment_aggregator:main',
            'tcri = pipeline_tcri.tcri_node:main',
        ],
    },
)
