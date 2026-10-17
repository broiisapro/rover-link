import os
from glob import glob

from setuptools import setup

package_name = "rover_video"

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
    description="H.264/H.265 encoder on the rover and receiver on base.",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "encoder_node = rover_video.encoder_node:main",
            "video_receiver_node = rover_video.video_receiver_node:main",
        ],
    },
)
