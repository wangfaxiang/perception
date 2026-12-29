import os
from glob import glob

from setuptools import setup

package_name = 'bag_cloud_dumper'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='user',
    maintainer_email='user@example.com',
    description='Dump leveled point clouds (front/rear) to PCD files while a rosbag is being played',
    license='BSD',
    entry_points={
        'console_scripts': [
            'bag_cloud_dumper_node = bag_cloud_dumper.bag_cloud_dumper_node:main',
        ],
    },
)
