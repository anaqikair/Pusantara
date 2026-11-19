from glob import glob
from setuptools import setup

package_name = 'pusantara_knowledge'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/data', glob('data/*.json')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Pusantara Project',
    maintainer_email='orin_nano@todo.todo',
    description='Offline Malaysian knowledge store and retrieval engine for Pusantara.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'pusantara-knowledge = pusantara_knowledge.cli:main',
        ],
    },
)
