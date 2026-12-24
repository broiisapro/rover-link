from setuptools import setup

package_name = "rover_autonomy"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Moksh Siruvani",
    maintainer_email="moksh.siruvani@gmail.com",
    description="Breadcrumbs of good link spots, for driving back when the link is lost.",
    license="Apache-2.0",
    tests_require=["pytest"],
)
