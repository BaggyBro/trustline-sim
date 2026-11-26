from setuptools import find_packages, setup
from glob import glob
import os

package_name = 'pipeline_yolo'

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
    description='Camera YOLO inference and evidence adapter.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'yolo_inference = pipeline_yolo.yolo_inference_node:main',
            'yolo_evidence_adapter = pipeline_yolo.yolo_evidence_adapter:main',
        ],
    },
)
