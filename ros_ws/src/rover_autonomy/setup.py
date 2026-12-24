from setuptools import setup

package_name = "rover_autonomy"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", ["config/params.yaml"]),
        ("share/" + package_name + "/launch", ["launch/autonomy.launch.py"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Moksh Siruvani",
    maintainer_email="moksh.siruvani@gmail.com",
    description="Link-state machine and breadcrumbs: drives the rover back when the link is lost.",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "mode_manager_node = rover_autonomy.mode_manager_node:main",
        ],
    },
)
