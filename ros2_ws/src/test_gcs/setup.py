from setuptools import find_packages, setup

package_name = 'test_gcs'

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
    description='Test ground control station with 2D map',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
             'gcs_2d_map_node = test_gcs.gcs_2d_map_node:main',
        ],
    },
)
