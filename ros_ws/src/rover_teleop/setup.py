import os
from glob import glob

from setuptools import setup

package_name = "rover_teleop"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Moksh Siruvani",
    maintainer_email="moksh.siruvani@gmail.com",
    description="Scripted teleop driver, e-stop heartbeat and receivers/loggers.",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "driver_node = rover_teleop.driver_node:main",
            "heartbeat_node = rover_teleop.heartbeat_node:main",
            "teleop_receiver_node = rover_teleop.teleop_receiver_node:main",
            "base_logger_node = rover_teleop.base_logger_node:main",
            "resume_node = rover_teleop.resume_node:main",
        ],
    },
)
