from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'terrain_nav_bringup'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob(os.path.join('config', '*.yaml'))),
        (os.path.join('share', package_name, 'launch'), glob(os.path.join('launch', '*.launch.py'))),
        (os.path.join('share', package_name, 'scenarios'), glob(os.path.join('scenarios', '*.json'))),
        (os.path.join('share', package_name, 'rviz'), glob(os.path.join('rviz', '*.rviz'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ken',
    maintainer_email='thanhquan.kent@gmail.com',
    description='Single-robot pathfinding: scenarios, Python simulator, Nav2 launch',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'adaptive = terrain_nav_bringup.adaptive:main',
            'auto_goal = terrain_nav_bringup.auto_goal:main',
        ],
    },
)
