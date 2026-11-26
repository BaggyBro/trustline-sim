from setuptools import find_packages, setup
from glob import glob
import os

package_name = 'pipeline_nav'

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
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Pipeline Rover Project',
    maintainer_email='rover@project.local',
    description='Autonomous LiDAR pipe-centering navigation.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'pipe_follower = pipeline_nav.pipe_follower_node:main',
            'ground_truth_publisher = pipeline_nav.ground_truth_publisher:main',
        ],
    },
)
