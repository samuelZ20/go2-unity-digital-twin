import os
from glob import glob

from setuptools import setup

package_name = "go2_bridge"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    entry_points={"console_scripts": ["experiment_runner = go2_bridge.experiment_runner:main"]},
    zip_safe=True,
    maintainer="samuelZ20",
    maintainer_email="samuelZ20@users.noreply.github.com",
    description="Ponte ROS 2 do gemeo digital do Go2 (ROS-TCP-Endpoint para a Unity) e executor dos experimentos.",
    license="MIT",
)
