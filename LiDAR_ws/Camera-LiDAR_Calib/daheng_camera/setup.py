import os
from glob import glob

from setuptools import setup

package_name = 'daheng_camera'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name, package_name + '.gxipy'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        (os.path.join('share', package_name), ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='acelab',
    maintainer_email='2170004487ii@gmail.com',
    description='ROS 2 driver for Daheng Galaxy USB3 cameras.',
    license='BSD',
    entry_points={
        'console_scripts': [
            'camera_node = daheng_camera.camera_node:main',
        ],
    },
)
