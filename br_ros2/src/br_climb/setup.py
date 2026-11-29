from glob import glob
from setuptools import find_packages, setup

package_name = "br_climb"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/plans", glob("plans/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="BR software team",
    maintainer_email="you@example.com",
    description="Leg manager (latch sequencing) and stair/step climb sequencer",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "leg_manager = br_climb.leg_manager:main",
            "climb_manager = br_climb.climb_manager:main",
        ],
    },
)
