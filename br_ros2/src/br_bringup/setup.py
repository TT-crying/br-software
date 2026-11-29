from glob import glob
from setuptools import find_packages, setup

package_name = "br_bringup"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="BR software team",
    maintainer_email="you@example.com",
    description="Launch files for the BR simulation and (later) hardware",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "autostart = br_bringup.autostart:main",
        ],
    },
)
