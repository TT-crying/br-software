from glob import glob
from setuptools import find_packages, setup

package_name = "br_common"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="BR software team",
    maintainer_email="you@example.com",
    description="Shared robot parameters, terrain/physics model and mecanum kinematics",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [

        ],
    },
)
