from setuptools import find_packages, setup

package_name = 'vtol_mission_interface'
setup(
    name=package_name, version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'], zip_safe=True,
    maintainer='lab', maintainer_email='lab@example.com',
    description='VTOL mission command relay and telemetry gateway.',
    license='Apache-2.0', tests_require=['pytest'],
    entry_points={'console_scripts': [
        'telemetry_gateway_node = vtol_mission_interface.telemetry_gateway_node:main',
        'mission_command_interface_node = vtol_mission_interface.command_interface_node:main',
    ]},
)
