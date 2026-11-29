from glob import glob
from setuptools import find_packages, setup

package_name = "br_sim"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),

    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="BR software team",
    maintainer_email="you@example.com",
    description="Kinematic/static simulator that stands in for the STM32, motor drivers and sensors",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "br_sim = br_sim.sim_node:main",
        ],
    },
)
