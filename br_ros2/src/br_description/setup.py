from glob import glob
from setuptools import find_packages, setup

package_name = "br_description"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/rviz", glob("rviz/*.rviz")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="BR software team",
    maintainer_email="you@example.com",
    description="URDF generator, RViz config for the BR",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "print_urdf = br_description.urdf_gen:main",
        ],
    },
)
