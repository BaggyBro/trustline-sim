from setuptools import find_packages, setup

package_name = 'pipeline_lidar'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='baggybro',
    maintainer_email='baggybro@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'lidar_geometry = pipeline_lidar.lidar_geometry_node:main',
            'scan_diagnostic = pipeline_lidar.scan_diagnostic:main',
            'lidar_evidence_adapter = pipeline_lidar.lidar_evidence_adapter:main',
        ],
    },
)
