from setuptools import setup, find_packages
from glob import glob
import os
package_name = "pusantara_control_center"
setup(
    name=package_name, version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "rviz"), glob("rviz/*.rviz")),
    ],
    install_requires=["setuptools"], zip_safe=True,
    maintainer="PUSANTARA", maintainer_email="robot@example.com",
    description="Standalone PUSANTARA Robot Control Center", license="MIT",
    entry_points={"console_scripts": [
        "control_center = pusantara_control_center.main:main",
    ]},
)
