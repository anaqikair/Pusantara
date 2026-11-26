from setuptools import setup
from glob import glob
import os

package_name = 'pusantara_navigation_interface'
setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Pusantara Team',
    maintainer_email='maintainer@example.com',
    description='Desktop control interface for Pusantara ROS 2 navigation.',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'navigation_interface = pusantara_navigation_interface.main_window:main',
    ]},
)
