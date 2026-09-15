import os
from glob import glob
from setuptools import setup

package_name = 'turtlebot3_navigation2'

setup(
    name=package_name,
    version='2.3.6',
    packages=[],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'param'), glob('param/*.yaml')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='krish',
    description='Custom turtlebot3_navigation2 override',
    license='Apache-2.0',
    tests_require=['pytest'],
)
