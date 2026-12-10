from setuptools import setup

PACKAGE = 'unitree_drummer'

setup(
    name=PACKAGE,
    version='0.1.0',
    packages=[
        PACKAGE,
        f'{PACKAGE}.sequencing',
        f'{PACKAGE}.primary_task',
        f'{PACKAGE}.secondary_task',
        f'{PACKAGE}.utils_ros',
    ],
    data_files=[
        ('share/ament_index/resource_index/packages', [f'resource/{PACKAGE}']),
        (f'share/{PACKAGE}', ['package.xml']),
        (f'share/{PACKAGE}/launch', ['launch/drummer.launch.py']),
        (f'share/{PACKAGE}/config', ['config/test_groove.json']),
    ],
    entry_points={
        'console_scripts': [
            'drummer = unitree_drummer.utils_ros.trajectory_node:main',
            'drum_keys = unitree_drummer.utils_ros.drum_keys_node:main',
            'drum_sounds = unitree_drummer.utils_ros.drum_sounds_node:main',
        ],
    },
)
