from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'terrain_navigation'

setup(
    name=package_name,
    version='0.2.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob(os.path.join('config', '*.yaml'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ken',
    maintainer_email='thanhquan.kent@gmail.com',
    description='Nav2 parameters for the plant-yard robots',
    license='Apache-2.0',
)
