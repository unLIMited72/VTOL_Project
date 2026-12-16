from setuptools import find_packages, setup

package_name = 'vtol_gimbal_control'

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
    maintainer='lab',
    maintainer_email='LimCraft7260@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'gimbal_udp_joint_monitor = vtol_gimbal_control.gimbal_udp_joint_monitor:main',
            'send_to_board_no_gimbal = vtol_gimbal_control.send_to_board_no_gimbal:main',
            'gimbal_tracking_controller = vtol_gimbal_control.gimbal_tracking_controller:main',
        ],
    },
)
