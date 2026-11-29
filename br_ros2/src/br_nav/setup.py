from glob import glob
from setuptools import find_packages, setup

package_name = "br_nav"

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
    description="Autonomous navigation: field model, synthetic lidar/IMU, particle-filter localiser, A* planner, holonomic follower",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "field_sensors = br_nav.field_sensors:main",
            "localizer = br_nav.localizer:main",
            "navigator = br_nav.navigator:main",
            "mission = br_nav.mission:main",
        ],
    },
)
