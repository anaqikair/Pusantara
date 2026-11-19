from setuptools import setup
from glob import glob
import os

package_name = 'pusantara_exploration'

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
    maintainer='PUSANTARA',
    maintainer_email='robot@example.com',
    description='Frontier-based autonomous exploration for PUSANTARA',
    license='MIT',
    entry_points={
        'console_scripts': [
            'frontier_explorer = pusantara_exploration.frontier_explorer:main',
        ],
    },
)
