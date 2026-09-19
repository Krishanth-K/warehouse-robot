import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'startover'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'description'), glob('description/*.xacro')),
        (os.path.join('share', package_name, 'description'), glob('description/*.urdf')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml') + glob('config/*.rviz')),
        (os.path.join('share', package_name, 'maps'), glob('maps/*')),
        (os.path.join('share', package_name, 'models', 'turtlebot3_burger'), glob('models/turtlebot3_burger/*')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*.sdf') + glob('worlds/*.world')),
        (os.path.join('share', package_name, 'worlds', 'warehouse'), glob('worlds/warehouse/model.*')),
        (os.path.join('share', package_name, 'worlds', 'warehouse', 'meshes'), glob('worlds/warehouse/meshes/*')),
        (os.path.join('share', package_name, 'ontology'), glob('ontology/*.owl')),
        (os.path.join('share', package_name, 'web_ui'), [
            os.path.join('startover', 'web_ui', 'index.html'),
            os.path.join('startover', 'web_ui', 'style.css'),
            os.path.join('startover', 'web_ui', 'app.js')
        ]),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='krish',
    maintainer_email='krishanth.k2006@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'twist_stamper = startover.twist_stamper:main',
            'send_goal = startover.send_goal:main',
            'ontology_node = startover.ontology_node:main',
            'situation_node = startover.situation_node:main',
            'cmd_vel_filter_node = startover.cmd_vel_filter_node:main',
            'ontology_logging_node = startover.ontology_logging_node:main',
            'ontology_ui_server = startover.ontology_ui_server:main',
            'human_detector_node = startover.human_detector_node:main',
            'autopilot = startover.autopilot_node:main',
        ],
    },
)
