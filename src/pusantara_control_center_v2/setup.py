from setuptools import setup, find_packages
from glob import glob
import os

package_name = 'pusantara_control_center_v2'
setup(
    name=package_name,
    version='2.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='PUSANTARA',
    maintainer_email='anaqikair@gmail.com',
    description='Compact PUSANTARA ROS 2 control center v2',
    license='MIT',
    entry_points={
        'console_scripts': [
            'control_center_v2 = pusantara_control_center_v2.main:main',
        ],
    },
)
