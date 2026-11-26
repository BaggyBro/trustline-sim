from setuptools import find_packages, setup

package_name = 'pipeline_oracle'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Pipeline Rover Project',
    maintainer_email='rover@project.local',
    description='Ground-truth oracle vision source.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'oracle_vision = pipeline_oracle.oracle_vision_node:main',
        ],
    },
)
