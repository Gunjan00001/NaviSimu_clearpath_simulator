from setuptools import find_packages, setup

package_name = 'navsimu_explorer'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    tests_require=['pytest'],
    maintainer='Gunjan',
    maintainer_email='gunjanp520@gmail.com',
    description='cuVSLAM adapter, occupancy mapper, frontier planner, and mission node.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'cuvslam_adapter = navsimu_explorer.cuvslam_adapter:main',
            'occupancy_mapper = navsimu_explorer.occupancy_mapper:main',
            'mission_node = navsimu_explorer.mission_node:main',
        ],
    },
)
