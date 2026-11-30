from setuptools import find_packages, setup

setup(
    name='tests_pkg',
    version='0.1.0',
    packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/tests_pkg']),
        ('share/tests_pkg', ['package.xml']),
    ],
    entry_points={'console_scripts': [
        'approach_test_node = tests_pkg.nodes.approach_test_node:main',
        'camera_test_node = tests_pkg.nodes.camera_test_node:main',
        'data_collector = tests_pkg.nodes.data_collector:main',
        'getobj_test_node = tests_pkg.nodes.getobj_test_node:main',
        'serial_test_node = tests_pkg.nodes.serial_test_node:main',
    ]},
)
