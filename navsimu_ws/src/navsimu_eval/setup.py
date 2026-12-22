from setuptools import find_packages, setup

package_name = 'navsimu_eval'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/reference', [
            'reference/warehouse.yaml',
            'reference/warehouse.pgm',
            'reference/README.md',
        ]),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    tests_require=['pytest'],
    maintainer='Gunjan',
    maintainer_email='gunjanp520@gmail.com',
    description='Evaluation-only ground-truth recorder and offline run evaluator.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'evaluate = navsimu_eval.evaluate:main',
            'ground_truth_recorder = navsimu_eval.ground_truth_recorder:main',
            'pose_info_relay = navsimu_eval.pose_info_relay:main',
            'contacts_filter = navsimu_eval.contacts_filter:main',
        ],
    },
)
