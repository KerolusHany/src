from setuptools import setup

package_name = 'auto_control'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    entry_points={
        'console_scripts': [
            'task1_control = auto_control.task1_control_node:main',
            'task2_control = auto_control.task2_control_node:main',
            'task1_vision  = auto_control.task1_vision_node:main',
            'task2_vision  = auto_control.task2_vision_node:main',
            'scan_to_range = auto_control.scan_to_range:main',
        ],
    },
)