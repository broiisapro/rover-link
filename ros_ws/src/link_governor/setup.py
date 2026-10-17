import os
from glob import glob

from setuptools import setup

package_name = "link_governor"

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
    description="Bandwidth governor and adaptive bitrate controller.",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "governor_node = link_governor.governor_node:main",
        ],
    },
)
